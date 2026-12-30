// ============================================================================
//  i2c_top.v — ZedBoard (XC7Z020) : I2C 掃描 + HUSKYLENS 2 骨架讀取 + OLED 顯示
//  [MODULES] this file = top control/parser/main FSM | i2c_bit.v = I2C byte engine | oled_disp.v = SSD1306 renderer
// ----------------------------------------------------------------------------
//  階段一：JC[0..7] 任兩腳當 SCL/SDA（56 組），掃 0x08..0x77；
//          100 kHz 找不到 → 20 kHz 再掃 → 每 100 ms 重試。找到 ACK 記下位址。
//  階段二：送 GET_RESULT(ALGO=8) → 等 READ_DELAY_MS → 讀 15×32 bytes（480 B）串流，
//          串流解析 55 AA CMD ALGO SIZE content CK：
//            0x1B RETURN_INFO  → n_blocks
//            0x1C RETURN_BLOCK → 最多 4 隻手（依 X 由左到右排序），各自置中縮放進動態分區
//  顯示：Pmod JD 的 SSD1306 128x64（1/2/3/4 隻手動態分區 + 1-px 分隔線；完整手部 1A+2A+2C）
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

// ----------------------------------------------------------------------------
//  i2c_top — 掃描（階段一）＋ HUSKYLENS 2 讀取（階段二）
// ----------------------------------------------------------------------------
module i2c_top #(
    parameter integer CLK_FREQ_HZ      = 100_000_000,
    parameter integer SCAN_SCL_FREQ_HZ = 100_000,
    parameter integer DATA_SCL_FREQ_HZ = 150_000,     // 不穩可再降
    parameter integer OLED_SCL_FREQ_HZ = 150_000,
    parameter integer SETTLE_MS        = 20,
    parameter integer RETRY_MS         = 100,
    parameter integer SHOW_MS          = 1000,
    parameter integer READ_DELAY_MS    = 20,          // 送命令後等相機回應
    parameter integer POLL_MS          = 10,
    parameter integer CLEAR_MS         = 5000,
    parameter integer OLED_BOOT_MS     = 100,
    parameter integer OLED_GAP_US      = 100
)(
    input  wire       clk,
    inout  wire [7:0] jc,
    inout  wire       jd_scl,
    inout  wire       jd_sda,
    output wire [7:0] led
);
    localparam integer CYC_MS = CLK_FREQ_HZ / 1000;
    localparam integer CYC_US = CLK_FREQ_HZ / 1000000;
    localparam [31:0] SETTLE_CYC = SETTLE_MS * CYC_MS;
    localparam [31:0] RETRY_CYC  = RETRY_MS * CYC_MS;
    localparam [31:0] SHOW_CYC   = SHOW_MS * CYC_MS;
    localparam [31:0] DELAY_CYC  = READ_DELAY_MS * CYC_MS;
    localparam [31:0] POLL_CYC   = POLL_MS * CYC_MS;
    localparam [31:0] CHGAP_CYC  = 32'd50 * CYC_US;
    localparam [31:0] CLEAR_CYC  = CLEAR_MS * CYC_MS;
    localparam integer Q_SCAN = CLK_FREQ_HZ / (SCAN_SCL_FREQ_HZ * 4);
    localparam integer Q_SLOW = Q_SCAN * 5;
    localparam integer Q_DATA = CLK_FREQ_HZ / (DATA_SCL_FREQ_HZ * 4);
    localparam integer Q_DATA_SLOW = Q_DATA * 5;
    localparam [7:0] ALGO = 8'h08;                    // HUSKYLENS 2 姿態辨識
    localparam [2:0]
        OP_START = 3'd0, OP_RSTART = 3'd1, OP_WR = 3'd2,
        OP_RD = 3'd3, OP_STOP = 3'd4, OP_RECOVER = 3'd5;

    // ---------------- 開機復位 ----------------
    reg [12:0] por_cnt = 13'd0;
    always @(posedge clk) if (!por_cnt[12]) por_cnt <= por_cnt + 13'd1;
    wire rst_n = por_cnt[12];

    // ---------------- 宣告 ----------------
    localparam [4:0]
        T_SETTLE = 0, T_CHECK = 1, T_RECOVER = 2, T_RECHECK = 3, T_PROBE = 4, T_NEXT = 5,
        T_PAUSE = 6, T_SHOW = 7, T_CMD = 8, T_RSPWAIT = 9, T_RD = 10, T_CHGAP = 11,
        T_SCAN = 12, T_FIN = 13, T_ABORT = 14, T_INTERVAL = 15;

    reg  [5:0]  pair = 0;
    reg         slow = 0, found = 0;
    reg  [6:0]  found_addr = 0;
    reg  [4:0]  st = T_SETTLE;
    reg  [31:0] tcnt = 0, no_hand_timer = 0;
    reg  [6:0]  scan_addr = 7'h08;
    reg  [7:0]  err_code = 8'h80;
    reg  [1:0]  pstep = 0;
    reg         p_ack = 0;
    reg  [3:0]  cstep = 0;
    reg  [5:0]  chstep = 0;
    reg  [3:0]  chunk = 4'd0;
    reg         issuing = 0, data_ok = 0, cleared = 0, pose_seen = 0;
    wire        oled_ok, oled_tx;
    reg         pose_stb = 0;
    reg  [2:0]  pose_cnt = 3'd0;
    reg  [167:0] kx0 = 0, ky0 = 0, kx1 = 0, ky1 = 0, kx2 = 0, ky2 = 0, kx3 = 0, ky3 = 0;
    reg  [20:0]  dkv0 = 0, dkv1 = 0, dkv2 = 0, dkv3 = 0;

    // 480-byte 接收緩衝（512-byte 單埠同步 BRAM）＋ 最多 4 隻手回溯掃描與分區縮放
    localparam [4:0]
        SC_CHK_CAND   = 5'd0,  SC_H1         = 5'd1,  SC_H2         = 5'd2,  SC_CMD        = 5'd3,
        SC_SIZE       = 5'd4,  SC_SUM        = 5'd5,  SC_CK         = 5'd6,  SC_1B_LO      = 5'd7,
        SC_1B_HI      = 5'd8,
        SC_KP_BYTE    = 5'd9,  SC_KP_BBOX    = 5'd10, SC_KP_FIN     = 5'd11,
        SC_SORT       = 5'd12, SC_ZONE_SETUP = 5'd13, SC_ZONE_SCALE = 5'd14,
        SC_SCALE_RD   = 5'd15, SC_SCALE_SUB  = 5'd16, SC_SCALE_MUL  = 5'd17, SC_SCALE_OUT  = 5'd18;

    reg  [7:0]  rxbuf [0:511];
    reg  [8:0]  rx_raddr = 9'd0;
    reg  [7:0]  rx_rdata = 8'd0;
    reg         rx_we    = 1'b0;
    reg  [8:0]  rx_waddr = 9'd0;
    reg  [7:0]  rx_wdata = 8'd0;
    always @(posedge clk) begin
        if (rx_we) rxbuf[rx_waddr] <= rx_wdata;
        rx_rdata <= rxbuf[rx_raddr];
    end

    // 最多 4 隻手原始關鍵點緩衝（128×16 單埠同步 RAM：{slot[1:0], kp_j[4:0]}）
    reg  [15:0] h_xr [0:127];
    reg  [15:0] h_yr [0:127];
    reg         hr_we    = 1'b0;
    reg  [6:0]  hr_waddr = 7'd0, hr_raddr = 7'd0;
    reg  [15:0] hr_wx    = 16'd0, hr_wy   = 16'd0;
    reg  [15:0] hr_rx    = 16'd0, hr_ry   = 16'd0;
    always @(posedge clk) begin
        if (hr_we) begin
            h_xr[hr_waddr] <= hr_wx;
            h_yr[hr_waddr] <= hr_wy;
        end
        hr_rx <= h_xr[hr_raddr];
        hr_ry <= h_yr[hr_raddr];
    end

    reg  [4:0]  pst = SC_CHK_CAND;
    reg         ram_wait = 1'b0;
    reg  [8:0]  cand = 9'd0, kpoff = 9'd0;
    reg  [7:0]  cmd_r = 0, size_r = 0, sidx = 0, acc = 0, b6_r = 0;
    reg  [7:0]  xlo = 0, xhi = 0, ylo = 0, yhi = 0;
    reg  [1:0]  kp_b = 0;
    reg  [15:0] n_blocks = 16'd0;
    reg         has_info = 0, parsed_ok = 0, got_1c = 0;
    reg         dbg_g1 = 0, dbg_g2 = 0, dbg_g3 = 0, dbg_g4 = 0;
    reg  [7:0]  dbg_sz = 8'd0;
    reg  [20:0] h_kv    [0:3];
    reg  [15:0] h_cx    [0:3];
    reg  [15:0] h_cy    [0:3];
    reg  [15:0] h_spanx [0:3];
    reg  [15:0] h_spany [0:3];
    reg  [2:0]  h_cnt = 3'd0;
    reg  [1:0]  ord [0:3];
    reg  [2:0]  sort_i = 3'd0;
    reg  [1:0]  z_idx = 2'd0, cur_slot = 2'd0;
    reg  [2:0]  scale_mode = 3'd0;
    reg  [7:0]  zcx = 8'd64, zcy = 8'd32, zxmin = 8'd0, zxmax = 8'd127, zymin = 8'd0, zymax = 8'd63;
    reg  [15:0] cur_cx = 16'd0, cur_cy = 16'd0, cur_sx = 16'd0, cur_sy = 16'd0;
    reg  [20:0] kv = 0;
    reg  [4:0]  kp_j = 0;
    reg  [4:0]  valid_cnt = 5'd0;
    reg  [15:0] s_vx = 16'd0, s_vy = 16'd0;
    reg signed [19:0] s_dx = 20'sd0, s_dy = 20'sd0, s_sx = 20'sd0, s_sy = 20'sd0;
    reg         have_bbox = 0;
    reg  [15:0] minx = 0, maxx = 0, miny = 0, maxy = 0;
    reg  [167:0] tx0 = 0, ty0 = 0, tx1 = 0, ty1 = 0, tx2 = 0, ty2 = 0, tx3 = 0, ty3 = 0;
    reg  [20:0]  tkv0 = 0, tkv1 = 0, tkv2 = 0, tkv3 = 0;

    // 匯流排引擎
    reg         op_start = 0;
    reg  [2:0]  op_code = 3'd4;
    reg  [7:0]  op_wdata = 0;
    reg         op_mack = 0;
    wire        b_busy, op_done, op_err, op_ack;
    wire [7:0]  op_rdata;
    wire        scl_oe, sda_oe;
    wire [15:0] bus_qdiv = found ? (slow ? Q_DATA_SLOW : Q_DATA) : (slow ? Q_SLOW : Q_SCAN);
    wire        b_idle = !b_busy && !issuing;

    // 腳位配對與開汲極
    wire [5:0] p_div = pair / 6'd7;
    wire [2:0] p_rem = pair % 6'd7;
    wire [2:0] scl_idx = p_div[2:0];
    wire [2:0] sda_idx = (p_rem >= scl_idx) ? (p_rem + 3'd1) : p_rem;
    wire [7:0] scl_oh = 8'd1 << scl_idx;
    wire [7:0] sda_oh = 8'd1 << sda_idx;
    wire [7:0] pull_low = (scl_oe ? scl_oh : 8'd0) | (sda_oe ? sda_oh : 8'd0);
    reg  [7:0] jc_s1 = 8'hFF, jc_s2 = 8'hFF;
    always @(posedge clk) begin
        if (!rst_n) begin jc_s1 <= 8'hFF; jc_s2 <= 8'hFF; end
        else begin jc_s1 <= jc; jc_s2 <= jc_s1; end
    end
    wire       scl_line = jc_s2[scl_idx];
    wire       sda_line = jc_s2[sda_idx];

    genvar gi;
    generate for (gi = 0; gi < 8; gi = gi + 1) begin : g_jc
        assign jc[gi] = pull_low[gi] ? 1'b0 : 1'bz;
    end endgenerate

    // 解析器組合邏輯（皆來自暫存器 / 同步 RAM 輸出）
    wire [5:0]  ch_off   = chstep - 6'd5;
    wire [8:0]  kp_start = cand + 9'd5 + {1'b0, (size_r - 8'd84)};
    wire [15:0] kpx_r    = {xhi, xlo};
    wire [15:0] kpy_r    = {yhi, ylo};

    // 4 手由左到右排序網路（5 步比較）
    wire [1:0] sa_w = (sort_i == 3'd0) ? 2'd0 : (sort_i == 3'd1) ? 2'd2 :
                      (sort_i == 3'd2) ? 2'd0 : 2'd1;
    wire [1:0] sb_w = (sort_i == 3'd0) ? 2'd1 : (sort_i == 3'd1) ? 2'd3 :
                      (sort_i == 3'd2) ? 2'd2 : (sort_i == 3'd3) ? 2'd3 : 2'd2;

    // 依分區寬高比正規化的有效跨度（17-bit 防溢位）
    wire [16:0] sx_half  = {2'b0, cur_sx[15:1]};
    wire [16:0] sx_1p5   = {1'b0, cur_sx} + sx_half;
    wire [16:0] sy_x2    = {cur_sy, 1'b0};
    wire [16:0] z_span   = (h_cnt == 3'd1) ? (({1'b0, cur_sy} > sx_half) ? {1'b0, cur_sy} : sx_half) :
                           (h_cnt == 3'd2) ? ((cur_sy > cur_sx) ? {1'b0, cur_sy} : {1'b0, cur_sx}) :
                           (h_cnt == 3'd3) ? (({1'b0, cur_sy} > sx_1p5) ? {1'b0, cur_sy} : sx_1p5) :
                                             ((sy_x2 > {1'b0, cur_sx}) ? sy_x2 : {1'b0, cur_sx});

    function pt_bad(input [15:0] x, input [15:0] y);
        pt_bad = ((x == 0) && (y == 0)) || (x >= 16'd2000) || (y >= 16'd2000);
    endfunction

    function [7:0] clamp_rng(input signed [19:0] s, input [7:0] off, input [7:0] mn, input [7:0] mx);
        reg signed [19:0] p;
        begin
            p = s + $signed({12'd0, off});
            if (p < $signed({12'd0, mn})) clamp_rng = mn;
            else if (p > $signed({12'd0, mx})) clamp_rng = mx;
            else clamp_rng = p[7:0];
        end
    endfunction

    function [7:0] cmd_byte(input [3:0] i);
        case (i)
            4'd0: cmd_byte = 8'h00;  4'd1: cmd_byte = 8'h55;  4'd2: cmd_byte = 8'hAA;
            4'd3: cmd_byte = 8'h01;  4'd4: cmd_byte = ALGO;   4'd5: cmd_byte = 8'h00;
            default: cmd_byte = ALGO;
        endcase
    endfunction

    // ---------------- 匯流排引擎 ----------------
    i2c_bit u_bus (
        .clk(clk), .rst_n(rst_n), .start(op_start), .op(op_code), .wdata(op_wdata),
        .mack(op_mack), .qdiv(bus_qdiv), .busy(b_busy), .done(op_done), .err(op_err),
        .ack(op_ack), .rdata(op_rdata), .scl_oe(scl_oe), .sda_oe(sda_oe),
        .scl_i(scl_line), .sda_i(sda_line)
    );

    // ---------------- OLED ----------------
    oled_disp #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ), .SCL_FREQ_HZ(OLED_SCL_FREQ_HZ),
        .BOOT_MS(OLED_BOOT_MS), .GAP_US(OLED_GAP_US)
    ) u_oled (
        .clk(clk), .rst_n(rst_n), .pose_stb(pose_stb), .pose_cnt(pose_cnt),
        .kp_x0(kx0), .kp_y0(ky0), .kp_v0(dkv0),
        .kp_x1(kx1), .kp_y1(ky1), .kp_v1(dkv1),
        .kp_x2(kx2), .kp_y2(ky2), .kp_v2(dkv2),
        .kp_x3(kx3), .kp_y3(ky3), .kp_v3(dkv3),
        .scl(jd_scl), .sda(jd_sda),
        .oled_ok(oled_ok), .oled_tx(oled_tx)
    );

    // ---------------- LED ----------------
    reg [24:0] blink_cnt = 0;
    always @(posedge clk) blink_cnt <= blink_cnt + 25'd1;
    wire blink = blink_cnt[24];
    wire [2:0] n_show = (n_blocks > 16'd7) ? 3'd7 : n_blocks[2:0];
    assign led = !found                 ? (blink ? err_code : 8'h00)
               : !data_ok               ? ((st == T_SHOW || !blink) ? {1'b1, found_addr} : 8'h00)
               : (got_1c && !pose_seen) ? {1'b1, dbg_g1, dbg_g2, dbg_g3, dbg_g4, dbg_sz[7:5]}
               :                          {1'b1, oled_ok, oled_tx, pose_seen, got_1c, n_show};

    // ---------------- 主流程 ----------------
    task op_issue(input [2:0] code, input [7:0] wd, input mk);
        begin
            op_code  <= code;
            op_wdata <= wd;
            op_mack  <= mk;
            op_start <= 1'b1;
            issuing  <= 1'b1;
        end
    endtask

    task rx_rd(input [8:0] addr, input [4:0] next_st);
        begin
            rx_raddr <= addr;
            ram_wait <= 1'b1;
            pst      <= next_st;
        end
    endtask

    always @(posedge clk) begin
        op_start <= 1'b0;
        rx_we    <= 1'b0;
        hr_we    <= 1'b0;
        pose_stb <= 1'b0;

        if (!rst_n) begin
            st <= T_SETTLE; tcnt <= 0; found <= 0; err_code <= 8'h80;
            pair <= 0; slow <= 0; data_ok <= 0; issuing <= 0; pstep <= 0; p_ack <= 0;
            cstep <= 0; chstep <= 0; chunk <= 4'd0; no_hand_timer <= 0; cleared <= 0; pose_seen <= 0;
            pose_cnt <= 3'd0;
            kx0 <= 0; ky0 <= 0; kx1 <= 0; ky1 <= 0; kx2 <= 0; ky2 <= 0; kx3 <= 0; ky3 <= 0;
            dkv0 <= 0; dkv1 <= 0; dkv2 <= 0; dkv3 <= 0;
            tx0 <= 0; ty0 <= 0; tx1 <= 0; ty1 <= 0; tx2 <= 0; ty2 <= 0; tx3 <= 0; ty3 <= 0;
            tkv0 <= 0; tkv1 <= 0; tkv2 <= 0; tkv3 <= 0;
            pst <= SC_CHK_CAND; ram_wait <= 1'b0; cand <= 9'd0; kpoff <= 9'd0;
            cmd_r <= 0; size_r <= 0; sidx <= 0; acc <= 0; b6_r <= 0;
            xlo <= 0; xhi <= 0; ylo <= 0; yhi <= 0;
            kp_b <= 0; n_blocks <= 16'd0; has_info <= 0; parsed_ok <= 0; got_1c <= 0;
            dbg_g1 <= 0; dbg_g2 <= 0; dbg_g3 <= 0; dbg_g4 <= 0; dbg_sz <= 8'd0;
            h_cnt <= 3'd0; sort_i <= 3'd0; z_idx <= 2'd0; cur_slot <= 2'd0;
            ord[0] <= 2'd0; ord[1] <= 2'd1; ord[2] <= 2'd2; ord[3] <= 2'd3;
            h_kv[0] <= 0; h_kv[1] <= 0; h_kv[2] <= 0; h_kv[3] <= 0;
            h_cx[0] <= 0; h_cx[1] <= 0; h_cx[2] <= 0; h_cx[3] <= 0;
            h_cy[0] <= 0; h_cy[1] <= 0; h_cy[2] <= 0; h_cy[3] <= 0;
            h_spanx[0] <= 0; h_spanx[1] <= 0; h_spanx[2] <= 0; h_spanx[3] <= 0;
            h_spany[0] <= 0; h_spany[1] <= 0; h_spany[2] <= 0; h_spany[3] <= 0;
            zcx <= 8'd64; zcy <= 8'd32; zxmin <= 8'd0; zxmax <= 8'd127; zymin <= 8'd0; zymax <= 8'd63;
            cur_cx <= 16'd0; cur_cy <= 16'd0; cur_sx <= 16'd0; cur_sy <= 16'd0;
            kv <= 0; kp_j <= 0; valid_cnt <= 5'd0; scale_mode <= 3'd0;
            s_vx <= 16'd0; s_vy <= 16'd0; s_dx <= 20'sd0; s_dy <= 20'sd0;
            s_sx <= 20'sd0; s_sy <= 20'sd0; have_bbox <= 0; rx_raddr <= 9'd0; hr_raddr <= 7'd0;
        end else begin
            if (op_done) issuing <= 1'b0;
            if (found && no_hand_timer < CLEAR_CYC) no_hand_timer <= no_hand_timer + 32'd1;

            case (st)
            T_SETTLE: if (tcnt >= SETTLE_CYC - 1) begin tcnt <= 0; st <= T_CHECK; end
                      else tcnt <= tcnt + 32'd1;

            T_CHECK: begin
                if (scl_line && sda_line) begin
                    scan_addr <= 7'h08; pstep <= 0; st <= T_PROBE;
                end else if (scl_line && !sda_line) begin
                    if (b_idle) begin op_issue(OP_RECOVER, 0, 0); st <= T_RECOVER; end
                end else begin
                    err_code <= {6'd0, ~scl_line, ~sda_line}; st <= T_NEXT;
                end
            end

            T_RECOVER: if (op_done) st <= T_RECHECK;

            T_RECHECK: begin
                if (scl_line && sda_line) begin
                    scan_addr <= 7'h08; pstep <= 0; st <= T_PROBE;
                end else begin
                    err_code <= {6'd0, ~scl_line, ~sda_line}; st <= T_NEXT;
                end
            end

            T_PROBE: begin  // 0:START 1:WR addr 2:STOP
                if (op_done) begin
                    if (pstep == 2'd1) p_ack <= op_ack;
                    if (pstep == 2'd2) begin
                        if (p_ack) begin
                            found <= 1'b1; found_addr <= scan_addr; tcnt <= 0; st <= T_SHOW;
                        end else if (scan_addr == 7'h77) st <= T_NEXT;
                        else begin scan_addr <= scan_addr + 7'd1; pstep <= 0; end
                    end else pstep <= pstep + 2'd1;
                end else if (b_idle) begin
                    case (pstep)
                        2'd0: op_issue(OP_START, 0, 0);
                        2'd1: op_issue(OP_WR, {scan_addr, 1'b0}, 0);
                        default: op_issue(OP_STOP, 0, 0);
                    endcase
                end
            end

            T_NEXT: begin
                if (pair == 6'd55) begin
                    pair <= 0; tcnt <= 0;
                    if (!slow) begin slow <= 1'b1; st <= T_CHECK; end
                    else begin slow <= 1'b0; err_code <= 8'h80; st <= T_PAUSE; end
                end else begin
                    pair <= pair + 6'd1; st <= T_CHECK;
                end
            end

            T_PAUSE: if (tcnt >= RETRY_CYC - 1) begin tcnt <= 0; st <= T_CHECK; end
                     else tcnt <= tcnt + 32'd1;

            T_SHOW: if (tcnt >= SHOW_CYC - 1) begin tcnt <= 0; cstep <= 0; st <= T_CMD; end
                    else tcnt <= tcnt + 32'd1;

            // 0:START 1:addrW 2..8:7 bytes 命令 9:STOP
            T_CMD: begin
                if (op_done) begin
                    if (op_err) st <= T_ABORT;
                    else if (cstep == 4'd9) begin tcnt <= 0; st <= T_RSPWAIT; end
                    else cstep <= cstep + 4'd1;
                end else if (b_idle) begin
                    case (cstep)
                        4'd0: op_issue(OP_START, 0, 0);
                        4'd1: op_issue(OP_WR, {found_addr, 1'b0}, 0);
                        4'd9: op_issue(OP_STOP, 0, 0);
                        default: op_issue(OP_WR, cmd_byte(cstep - 4'd2), 0);
                    endcase
                end
            end

            T_RSPWAIT: if (tcnt >= DELAY_CYC - 1) begin
                           tcnt <= 0; chunk <= 4'd0; chstep <= 0; st <= T_RD;
                       end else tcnt <= tcnt + 32'd1;

            // 每 chunk：0:START 1:addrW 2:00 3:RSTART 4:addrR 5..36:RD 37:STOP（15×32=480 bytes）
            T_RD: begin
                if (op_done) begin
                    if (op_err) st <= T_ABORT;
                    else if (chstep >= 6'd5 && chstep <= 6'd36) begin
                        rx_we <= 1'b1; rx_waddr <= {chunk, ch_off[4:0]}; rx_wdata <= op_rdata;
                        chstep <= chstep + 6'd1;
                    end else if (chstep == 6'd37) begin
                        if (chunk == 4'd14) begin
                            cand <= 9'd0; has_info <= 1'b0; parsed_ok <= 1'b0; h_cnt <= 3'd0;
                            ram_wait <= 1'b0; pst <= SC_CHK_CAND;
                            st <= T_SCAN;
                        end else begin
                            chunk <= chunk + 4'd1; chstep <= 6'd0; tcnt <= 0;
                            st <= T_CHGAP;
                        end
                    end else chstep <= chstep + 6'd1;
                end else if (b_idle) begin
                    case (chstep)
                        6'd0: op_issue(OP_START, 0, 0);
                        6'd1: op_issue(OP_WR, {found_addr, 1'b0}, 0);
                        6'd2: op_issue(OP_WR, 8'h00, 0);
                        6'd3: op_issue(OP_RSTART, 0, 0);
                        6'd4: op_issue(OP_WR, {found_addr, 1'b1}, 0);
                        6'd37: op_issue(OP_STOP, 0, 0);
                        default: op_issue(OP_RD, 0, chstep != 6'd36);
                    endcase
                end
            end

            T_CHGAP: if (tcnt >= CHGAP_CYC - 1) begin tcnt <= 0; st <= T_RD; end
                     else tcnt <= tcnt + 32'd1;

            T_SCAN: begin
                if (ram_wait) begin
                    ram_wait <= 1'b0;
                end else case (pst)
                SC_CHK_CAND: begin
                    if (cand > 9'd474 || (h_cnt == 3'd4 && has_info)) begin
                        if (h_cnt == 3'd0) st <= T_FIN;
                        else begin
                            ord[0] <= 2'd0; ord[1] <= 2'd1; ord[2] <= 2'd2; ord[3] <= 2'd3;
                            sort_i <= 3'd0;
                            pst    <= SC_SORT;
                        end
                    end else rx_rd(cand, SC_H1);
                end
                SC_H1: begin
                    if (rx_rdata == 8'h55) rx_rd(cand + 9'd1, SC_H2);
                    else begin cand <= cand + 9'd1; pst <= SC_CHK_CAND; end
                end
                SC_H2: begin
                    if (rx_rdata == 8'hAA) rx_rd(cand + 9'd2, SC_CMD);
                    else begin cand <= cand + 9'd1; pst <= SC_CHK_CAND; end
                end
                SC_CMD: begin
                    cmd_r <= rx_rdata;
                    rx_rd(cand + 9'd4, SC_SIZE);
                end
                SC_SIZE: begin
                    size_r <= rx_rdata;
                    if (({1'b0, cand} + 10'd5 + {2'd0, rx_rdata}) > 10'd479) begin
                        cand <= cand + 9'd1; pst <= SC_CHK_CAND;
                    end else begin
                        acc  <= 8'd0;
                        sidx <= 8'd0;
                        rx_rd(cand, SC_SUM);
                    end
                end
                SC_SUM: begin
                    acc <= acc + rx_rdata;
                    if (sidx == (8'd4 + size_r)) begin
                        rx_rd(cand + 9'd5 + {1'b0, size_r}, SC_CK);
                    end else begin
                        sidx <= sidx + 8'd1;
                        rx_rd(cand + {1'b0, sidx} + 9'd1, SC_SUM);
                    end
                end
                SC_CK: begin
                    if (rx_rdata != acc) begin
                        cand <= cand + 9'd1; pst <= SC_CHK_CAND;
                    end else if (cmd_r == 8'h1B && size_r >= 8'd8) begin
                        rx_rd(cand + 9'd11, SC_1B_LO);
                    end else if (cmd_r == 8'h1C) begin
                        got_1c <= 1'b1;
                        dbg_sz <= size_r;
                        if ((h_cnt < 3'd4) && (size_r >= 8'd96)) begin
                            dbg_g1    <= 1'b1;
                            dbg_g2    <= 1'b1;
                            dbg_g3    <= 1'b1;
                            kpoff     <= kp_start;
                            kp_j      <= 5'd0;
                            kp_b      <= 2'd0;
                            kv        <= 21'd0;
                            valid_cnt <= 5'd0;
                            have_bbox <= 1'b0;
                            rx_rd(kp_start, SC_KP_BYTE);
                        end else begin
                            cand <= cand + 9'd6 + {1'b0, size_r}; pst <= SC_CHK_CAND;
                        end
                    end else begin
                        cand <= cand + 9'd6 + {1'b0, size_r}; pst <= SC_CHK_CAND;
                    end
                end
                SC_1B_LO: begin
                    b6_r <= rx_rdata;
                    rx_rd(cand + 9'd12, SC_1B_HI);
                end
                SC_1B_HI: begin
                    n_blocks <= {rx_rdata, b6_r};
                    has_info <= 1'b1;
                    cand <= cand + 9'd6 + {1'b0, size_r};
                    pst  <= SC_CHK_CAND;
                end
                SC_KP_BYTE: begin
                    case (kp_b)
                    2'd0: begin xlo <= rx_rdata; kp_b <= 2'd1; rx_rd(kpoff + 9'd1, SC_KP_BYTE); end
                    2'd1: begin xhi <= rx_rdata; kp_b <= 2'd2; rx_rd(kpoff + 9'd2, SC_KP_BYTE); end
                    2'd2: begin ylo <= rx_rdata; kp_b <= 2'd3; rx_rd(kpoff + 9'd3, SC_KP_BYTE); end
                    default: begin yhi <= rx_rdata; pst <= SC_KP_BBOX; end
                    endcase
                end
                SC_KP_BBOX: begin
                    hr_we    <= 1'b1;
                    hr_waddr <= {h_cnt[1:0], kp_j};
                    hr_wx    <= kpx_r;
                    hr_wy    <= kpy_r;
                    if (!pt_bad(kpx_r, kpy_r)) begin
                        kv[kp_j]  <= 1'b1;
                        valid_cnt <= valid_cnt + 5'd1;
                        if (!have_bbox) begin
                            minx <= kpx_r; maxx <= kpx_r; miny <= kpy_r; maxy <= kpy_r; have_bbox <= 1'b1;
                        end else begin
                            if (kpx_r < minx) minx <= kpx_r;
                            if (kpx_r > maxx) maxx <= kpx_r;
                            if (kpy_r < miny) miny <= kpy_r;
                            if (kpy_r > maxy) maxy <= kpy_r;
                        end
                    end else kv[kp_j] <= 1'b0;
                    if (kp_j == 5'd20) pst <= SC_KP_FIN;
                    else begin
                        kp_j  <= kp_j + 5'd1;
                        kpoff <= kpoff + 9'd4;
                        kp_b  <= 2'd0;
                        rx_rd(kpoff + 9'd4, SC_KP_BYTE);
                    end
                end
                SC_KP_FIN: begin
                    if (have_bbox && (valid_cnt >= 5'd15) && (maxx > minx) && (maxy > miny)) begin
                        dbg_g4               <= 1'b1;
                        h_kv[h_cnt[1:0]]     <= kv;
                        h_cx[h_cnt[1:0]]     <= ({1'b0, minx} + {1'b0, maxx}) >> 1;
                        h_cy[h_cnt[1:0]]     <= ({1'b0, miny} + {1'b0, maxy}) >> 1;
                        h_spanx[h_cnt[1:0]]  <= maxx - minx;
                        h_spany[h_cnt[1:0]]  <= maxy - miny;
                        h_cnt                <= h_cnt + 3'd1;
                    end
                    cand <= cand + 9'd6 + {1'b0, size_r};
                    pst  <= SC_CHK_CAND;
                end
                SC_SORT: begin
                    if (({1'b0, sb_w} < h_cnt) && (h_cx[ord[sa_w]] > h_cx[ord[sb_w]])) begin
                        ord[sa_w] <= ord[sb_w];
                        ord[sb_w] <= ord[sa_w];
                    end
                    if (sort_i == 3'd4) begin
                        z_idx <= 2'd0;
                        pst   <= SC_ZONE_SETUP;
                    end else sort_i <= sort_i + 3'd1;
                end
                SC_ZONE_SETUP: begin
                    cur_slot <= ord[z_idx];
                    cur_cx   <= h_cx[ord[z_idx]];
                    cur_cy   <= h_cy[ord[z_idx]];
                    cur_sx   <= h_spanx[ord[z_idx]];
                    cur_sy   <= h_spany[ord[z_idx]];
                    case (z_idx)
                        2'd0: tkv0 <= h_kv[ord[0]];
                        2'd1: tkv1 <= h_kv[ord[1]];
                        2'd2: tkv2 <= h_kv[ord[2]];
                        default: tkv3 <= h_kv[ord[3]];
                    endcase
                    case (h_cnt)
                        3'd1: begin
                            zcx <= 8'd64; zcy <= 8'd32;
                            zxmin <= 8'd0; zxmax <= 8'd127; zymin <= 8'd0; zymax <= 8'd63;
                        end
                        3'd2: if (z_idx == 2'd0) begin
                            zcx <= 8'd31; zcy <= 8'd32;
                            zxmin <= 8'd0; zxmax <= 8'd61; zymin <= 8'd0; zymax <= 8'd63;
                        end else begin
                            zcx <= 8'd96; zcy <= 8'd32;
                            zxmin <= 8'd65; zxmax <= 8'd127; zymin <= 8'd0; zymax <= 8'd63;
                        end
                        3'd3: case (z_idx)
                            2'd0: begin zcx <= 8'd20;  zcy <= 8'd32; zxmin <= 8'd0;  zxmax <= 8'd40;  zymin <= 8'd0; zymax <= 8'd63; end
                            2'd1: begin zcx <= 8'd63;  zcy <= 8'd32; zxmin <= 8'd44; zxmax <= 8'd83;  zymin <= 8'd0; zymax <= 8'd63; end
                            default: begin zcx <= 8'd107; zcy <= 8'd32; zxmin <= 8'd87; zxmax <= 8'd127; zymin <= 8'd0; zymax <= 8'd63; end
                        endcase
                        default: case (z_idx)
                            2'd0: begin zcx <= 8'd31; zcy <= 8'd14; zxmin <= 8'd0;  zxmax <= 8'd61;  zymin <= 8'd0;  zymax <= 8'd29; end
                            2'd1: begin zcx <= 8'd96; zcy <= 8'd14; zxmin <= 8'd65; zxmax <= 8'd127; zymin <= 8'd0;  zymax <= 8'd29; end
                            2'd2: begin zcx <= 8'd31; zcy <= 8'd47; zxmin <= 8'd0;  zxmax <= 8'd61;  zymin <= 8'd33; zymax <= 8'd63; end
                            default: begin zcx <= 8'd96; zcy <= 8'd47; zxmin <= 8'd65; zxmax <= 8'd127; zymin <= 8'd33; zymax <= 8'd63; end
                        endcase
                    endcase
                    pst <= SC_ZONE_SCALE;
                end
                SC_ZONE_SCALE: begin
                    if (z_span <= 17'd128)      scale_mode <= 3'd0; // 3/8
                    else if (z_span <= 17'd192) scale_mode <= 3'd1; // 1/4
                    else if (z_span <= 17'd256) scale_mode <= 3'd2; // 3/16
                    else if (z_span <= 17'd384) scale_mode <= 3'd3; // 1/8
                    else if (z_span <= 17'd512) scale_mode <= 3'd4; // 3/32
                    else                        scale_mode <= 3'd5; // 1/16
                    kp_j     <= 5'd0;
                    hr_raddr <= {cur_slot, 5'd0};
                    ram_wait <= 1'b1;
                    pst      <= SC_SCALE_RD;
                end
                SC_SCALE_RD: begin
                    s_vx <= hr_rx;
                    s_vy <= hr_ry;
                    pst  <= SC_SCALE_SUB;
                end
                SC_SCALE_SUB: begin
                    s_dx <= $signed({4'b0, s_vx}) - $signed({4'b0, cur_cx});
                    s_dy <= $signed({4'b0, s_vy}) - $signed({4'b0, cur_cy});
                    pst  <= SC_SCALE_MUL;
                end
                SC_SCALE_MUL: begin
                    case (scale_mode)
                        3'd0: begin
                            s_sx <= (s_dx + (s_dx <<< 1)) >>> 3;
                            s_sy <= (s_dy + (s_dy <<< 1)) >>> 3;
                        end
                        3'd1: begin
                            s_sx <= s_dx >>> 2;
                            s_sy <= s_dy >>> 2;
                        end
                        3'd2: begin
                            s_sx <= (s_dx + (s_dx <<< 1)) >>> 4;
                            s_sy <= (s_dy + (s_dy <<< 1)) >>> 4;
                        end
                        3'd3: begin
                            s_sx <= s_dx >>> 3;
                            s_sy <= s_dy >>> 3;
                        end
                        3'd4: begin
                            s_sx <= (s_dx + (s_dx <<< 1)) >>> 5;
                            s_sy <= (s_dy + (s_dy <<< 1)) >>> 5;
                        end
                        default: begin
                            s_sx <= s_dx >>> 4;
                            s_sy <= s_dy >>> 4;
                        end
                    endcase
                    pst <= SC_SCALE_OUT;
                end
                SC_SCALE_OUT: begin
                    case (z_idx)
                        2'd0: begin
                            tx0[kp_j*8 +: 8] <= clamp_rng(s_sx, zcx, zxmin, zxmax);
                            ty0[kp_j*8 +: 8] <= clamp_rng(s_sy, zcy, zymin, zymax);
                        end
                        2'd1: begin
                            tx1[kp_j*8 +: 8] <= clamp_rng(s_sx, zcx, zxmin, zxmax);
                            ty1[kp_j*8 +: 8] <= clamp_rng(s_sy, zcy, zymin, zymax);
                        end
                        2'd2: begin
                            tx2[kp_j*8 +: 8] <= clamp_rng(s_sx, zcx, zxmin, zxmax);
                            ty2[kp_j*8 +: 8] <= clamp_rng(s_sy, zcy, zymin, zymax);
                        end
                        default: begin
                            tx3[kp_j*8 +: 8] <= clamp_rng(s_sx, zcx, zxmin, zxmax);
                            ty3[kp_j*8 +: 8] <= clamp_rng(s_sy, zcy, zymin, zymax);
                        end
                    endcase
                    if (kp_j == 5'd20) begin
                        if (({1'b0, z_idx} + 3'd1) < h_cnt) begin
                            z_idx <= z_idx + 2'd1;
                            pst   <= SC_ZONE_SETUP;
                        end else begin
                            parsed_ok <= 1'b1;
                            st        <= T_FIN;
                        end
                    end else begin
                        kp_j     <= kp_j + 5'd1;
                        hr_raddr <= {cur_slot, kp_j + 5'd1};
                        ram_wait <= 1'b1;
                        pst      <= SC_SCALE_RD;
                    end
                end
                default: st <= T_FIN;
                endcase
            end

            T_FIN: begin
                tcnt <= 0; st <= T_INTERVAL;
                if (parsed_ok) begin
                    pose_stb <= 1'b1; pose_cnt <= h_cnt;
                    kx0 <= tx0; ky0 <= ty0; dkv0 <= tkv0;
                    kx1 <= tx1; ky1 <= ty1; dkv1 <= tkv1;
                    kx2 <= tx2; ky2 <= ty2; dkv2 <= tkv2;
                    kx3 <= tx3; ky3 <= ty3; dkv3 <= tkv3;
                    data_ok <= 1'b1; pose_seen <= 1'b1; no_hand_timer <= 0; cleared <= 0;
                end else if (has_info && n_blocks == 16'd0) begin
                    data_ok <= 1'b1;
                    if (no_hand_timer >= CLEAR_CYC - 1 && !cleared) begin
                        pose_stb <= 1'b1; pose_cnt <= 3'd0;
                        kx0 <= 0; ky0 <= 0; dkv0 <= 0;
                        kx1 <= 0; ky1 <= 0; dkv1 <= 0;
                        kx2 <= 0; ky2 <= 0; dkv2 <= 0;
                        kx3 <= 0; ky3 <= 0; dkv3 <= 0;
                        cleared <= 1'b1;
                    end
                end
            end

            T_ABORT: begin
                if (op_done) begin tcnt <= 0; st <= T_INTERVAL; end
                else if (b_idle) op_issue(OP_STOP, 0, 0);
            end

            T_INTERVAL: if (tcnt >= POLL_CYC - 1) begin tcnt <= 0; cstep <= 0; st <= T_CMD; end
                        else tcnt <= tcnt + 32'd1;

            default: st <= T_SHOW;
            endcase
        end
    end
endmodule

`default_nettype wire
