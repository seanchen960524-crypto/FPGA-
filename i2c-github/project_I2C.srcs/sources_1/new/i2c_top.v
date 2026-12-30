// ============================================================================
//  i2c_top.v — ZedBoard (XC7Z020) : I2C 掃描 + HUSKYLENS 2 骨架讀取 + OLED 顯示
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
//  i2c_bit — byte 級 I2C 引擎（開汲極）
//    op：0 START / 1 RSTART / 2 WR / 3 RD / 4 STOP / 5 RECOVER（9 SCL + STOP）
//    qdiv = 每個 1/4 SCL 週期的 clk 數；等 SCL 真的變高（支援 clock stretching）
// ----------------------------------------------------------------------------
module i2c_bit #(
    parameter integer STRETCH_LIMIT = 4096
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [2:0]  op,
    input  wire [7:0]  wdata,
    input  wire        mack,
    input  wire [15:0] qdiv,
    output reg         busy,
    output reg         done,
    output reg         err,
    output reg         ack,
    output reg  [7:0]  rdata,
    output reg         scl_oe,
    output reg         sda_oe,
    input  wire        scl_i,
    input  wire        sda_i
);
    localparam [2:0]
        OP_START = 3'd0, OP_RSTART = 3'd1, OP_WR = 3'd2,
        OP_RD = 3'd3, OP_STOP = 3'd4, OP_RECOVER = 3'd5;

    localparam [4:0]
        S_IDLE = 0, S_START_H = 1, S_TXL = 2, S_TXH = 3, S_TXACK_L = 4, S_TXACK_H = 5,
        S_RXL = 6, S_RXH = 7, S_RACK_L = 8, S_RACK_H = 9,
        S_RS_L = 10, S_RS_SETUP = 11, S_RS_HOLD = 12,
        S_STOP_L = 13, S_STOP_H = 14, S_STOP_BUF = 15,
        S_REC_L = 16, S_REC_H = 17;

    reg [15:0] qcnt;
    wire qtick = (qcnt >= qdiv - 16'd1);
    always @(posedge clk or negedge rst_n)
        if (!rst_n)     qcnt <= 16'd0;
        else if (qtick) qcnt <= 16'd0;
        else            qcnt <= qcnt + 16'd1;

    reg [4:0]  st;
    reg [1:0]  cnt;
    reg [3:0]  bitn;
    reg [7:0]  sr, ris;
    reg        mack_r;
    reg [15:0] stretch;
    reg        scl_s1, scl_s2, sda_s1, sda_s2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scl_s1 <= 1'b1; scl_s2 <= 1'b1; sda_s1 <= 1'b1; sda_s2 <= 1'b1;
            st <= S_IDLE; cnt <= 0; bitn <= 0; sr <= 0; ris <= 0; mack_r <= 0; stretch <= 0;
            busy <= 0; done <= 0; err <= 0; ack <= 0; rdata <= 0; scl_oe <= 0; sda_oe <= 0;
        end else begin
            scl_s1 <= scl_i; scl_s2 <= scl_s1;
            sda_s1 <= sda_i; sda_s2 <= sda_s1;
            done <= 1'b0;

            if (st == S_IDLE) begin
                if (start) begin
                    busy <= 1'b1; err <= 1'b0; ack <= 1'b0; cnt <= 0; stretch <= 0;
                    case (op)
                    OP_START:   begin scl_oe <= 1'b0; sda_oe <= 1'b1; st <= S_START_H; end
                    OP_RSTART:  begin scl_oe <= 1'b1; sda_oe <= 1'b0; st <= S_RS_L; end
                    OP_WR:      begin scl_oe <= 1'b1; sr <= wdata; bitn <= 4'd8; st <= S_TXL; end
                    OP_RD:      begin scl_oe <= 1'b1; sda_oe <= 1'b0; mack_r <= mack; bitn <= 4'd8; ris <= 0; st <= S_RXL; end
                    OP_RECOVER: begin scl_oe <= 1'b1; sda_oe <= 1'b0; bitn <= 4'd9; st <= S_REC_L; end
                    default:    begin scl_oe <= 1'b1; sda_oe <= 1'b1; st <= S_STOP_L; end // OP_STOP
                    endcase
                end
            end else if (qtick) begin
                case (st)
                S_START_H: begin  // START 保持 2 tick 後拉低 SCL
                    if (cnt == 2'd1) begin scl_oe <= 1'b1; done <= 1'b1; busy <= 1'b0; st <= S_IDLE; end
                    else cnt <= cnt + 2'd1;
                end
                S_TXL: begin
                    if (cnt == 2'd0) begin sda_oe <= ~sr[7]; cnt <= 2'd1; end
                    else begin scl_oe <= 1'b0; cnt <= 2'd0; stretch <= 0; st <= S_TXH; end
                end
                S_TXH: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin
                            scl_oe <= 1'b1; sr <= {sr[6:0], 1'b0}; bitn <= bitn - 4'd1; cnt <= 0;
                            if (bitn == 4'd1) begin sda_oe <= 1'b0; st <= S_TXACK_L; end
                            else st <= S_TXL;
                        end else cnt <= cnt + 2'd1;
                    end
                end
                S_TXACK_L: begin
                    if (cnt == 2'd1) begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_TXACK_H; end
                    else cnt <= cnt + 2'd1;
                end
                S_TXACK_H: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin
                            ack <= ~sda_s2; err <= sda_s2; scl_oe <= 1'b1; done <= 1'b1; busy <= 1'b0; st <= S_IDLE;
                        end else cnt <= cnt + 2'd1;
                    end
                end
                S_RXL: begin
                    if (cnt == 2'd1) begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_RXH; end
                    else cnt <= cnt + 2'd1;
                end
                S_RXH: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin
                            ris <= {ris[6:0], sda_s2}; scl_oe <= 1'b1; bitn <= bitn - 4'd1; cnt <= 0;
                            if (bitn == 4'd1) st <= S_RACK_L;
                            else st <= S_RXL;
                        end else cnt <= cnt + 2'd1;
                    end
                end
                S_RACK_L: begin
                    if (cnt == 2'd0) begin sda_oe <= mack_r; cnt <= 2'd1; end
                    else begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_RACK_H; end
                end
                S_RACK_H: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin
                            scl_oe <= 1'b1; sda_oe <= 1'b0; rdata <= ris; done <= 1'b1; busy <= 1'b0; st <= S_IDLE;
                        end else cnt <= cnt + 2'd1;
                    end
                end
                S_RS_L: begin
                    if (cnt == 2'd1) begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_RS_SETUP; end
                    else cnt <= cnt + 2'd1;
                end
                S_RS_SETUP: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin sda_oe <= 1'b1; cnt <= 0; st <= S_RS_HOLD; end
                        else cnt <= cnt + 2'd1;
                    end
                end
                S_RS_HOLD: begin
                    if (cnt == 2'd1) begin scl_oe <= 1'b1; done <= 1'b1; busy <= 1'b0; st <= S_IDLE; end
                    else cnt <= cnt + 2'd1;
                end
                S_STOP_L: begin
                    if (cnt == 2'd1) begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_STOP_H; end
                    else cnt <= cnt + 2'd1;
                end
                S_STOP_H: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin sda_oe <= 1'b0; cnt <= 0; st <= S_STOP_BUF; end
                        else cnt <= cnt + 2'd1;
                    end
                end
                S_STOP_BUF: begin
                    if (cnt == 2'd1) begin scl_oe <= 0; done <= 1'b1; busy <= 1'b0; st <= S_IDLE; end
                    else cnt <= cnt + 2'd1;
                end
                S_REC_L: begin
                    if (cnt == 2'd0) cnt <= 2'd1;
                    else begin scl_oe <= 0; cnt <= 0; stretch <= 0; st <= S_REC_H; end
                end
                S_REC_H: begin
                    if (!scl_s2) begin
                        if (stretch >= STRETCH_LIMIT) begin
                            busy <= 0; done <= 1; err <= 1; scl_oe <= 0; sda_oe <= 0; st <= S_IDLE;
                        end else stretch <= stretch + 16'd1;
                    end else begin
                        stretch <= 0;
                        if (cnt == 2'd1) begin
                            scl_oe <= 1'b1; cnt <= 0;
                            if (bitn == 4'd1) begin sda_oe <= 1'b1; st <= S_STOP_L; end
                            else begin bitn <= bitn - 4'd1; st <= S_REC_L; end
                        end else cnt <= cnt + 2'd1;
                    end
                end
                default: st <= S_IDLE;
                endcase
            end
        end
    end
endmodule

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

// ----------------------------------------------------------------------------
//  oled_disp — SSD1306 128x64（I2C 0x3C）：1~4 隻手動態分區完整手部渲染（1A+2A+2C）
//    1 手全畫面 / 2 手左右分區 / 3 手三欄 / 4 手 2×2 格＋1-px 分隔線；完整寫回 OLED
// ----------------------------------------------------------------------------
module oled_disp #(
    parameter integer CLK_FREQ_HZ = 100_000_000,
    parameter integer SCL_FREQ_HZ = 400_000,
    parameter integer BOOT_MS     = 100,
    parameter integer GAP_US      = 100,
    parameter [6:0]   OLED_ADDR   = 7'h3C
)(
    input  wire         clk,
    input  wire         rst_n,
    input  wire         pose_stb,
    input  wire [2:0]   pose_cnt,
    input  wire [167:0] kp_x0, kp_y0,
    input  wire [20:0]  kp_v0,
    input  wire [167:0] kp_x1, kp_y1,
    input  wire [20:0]  kp_v1,
    input  wire [167:0] kp_x2, kp_y2,
    input  wire [20:0]  kp_v2,
    input  wire [167:0] kp_x3, kp_y3,
    input  wire [20:0]  kp_v3,
    inout  wire         scl,
    inout  wire         sda,
    output reg          oled_ok,
    output reg          oled_tx
);
    localparam [7:0]  ADDR_W   = {OLED_ADDR, 1'b0};
    localparam [15:0] QDIV     = CLK_FREQ_HZ / (SCL_FREQ_HZ * 4);
    localparam [31:0] BOOT_CYC = BOOT_MS * (CLK_FREQ_HZ / 1000);
    localparam [31:0] GAP_CYC  = GAP_US * (CLK_FREQ_HZ / 1000000);
    localparam [2:0]  OP_START = 3'd0, OP_WR = 3'd2, OP_STOP = 3'd4, OP_RECOVER = 3'd5;

    localparam [3:0]
        O_BOOT = 0, O_INIT = 1, O_IDLE = 2, O_CLR = 3, O_LOAD = 4, O_WRIST = 5,
        O_TRI  = 6, O_SEG  = 7, O_DIV  = 8, O_WIN = 9, O_DATA = 10, O_GAP = 11, O_ABORT = 12;

    reg  [3:0]   ost = O_BOOT;
    reg  [31:0]  tcnt = 0;
    reg          issuing = 0;
    reg  [4:0]   iseq = 0;
    reg  [9:0]   scnt = 0;
    reg          pend = 0;
    reg  [2:0]   pcnt = 3'd0, cur_cnt = 3'd0;
    reg  [1:0]   hand_i = 2'd0;
    reg  [167:0] pkx0 = 0, pky0 = 0, pkx1 = 0, pky1 = 0, pkx2 = 0, pky2 = 0, pkx3 = 0, pky3 = 0;
    reg  [20:0]  pkv0 = 0, pkv1 = 0, pkv2 = 0, pkv3 = 0;
    reg  [167:0] hx0 = 0, hy0 = 0, hx1 = 0, hy1 = 0, hx2 = 0, hy2 = 0, hx3 = 0, hy3 = 0;
    reg  [20:0]  hv0 = 0, hv1 = 0, hv2 = 0, hv3 = 0;
    reg  [167:0] kx = 0, ky = 0;
    reg  [20:0]  kv = 0;
    reg  [7:0]   z_xmin = 8'd0, z_xmax = 8'd127, z_ymin = 8'd0, z_ymax = 8'd63;
    reg  [1:0]   div_st = 2'd0;
    reg  [6:0]   div_i = 7'd0;

    // 手腕幾何計算（O_WRIST）
    reg  [2:0]   wp = 3'd0;
    reg  [7:0]   pmx = 8'd0, pmy = 8'd0;
    reg signed [9:0]  w_dx = 10'sd0, w_dy = 10'sd0, ax = 10'sd0, ay = 10'sd0;
    reg signed [19:0] w_dot = 20'sd0;
    reg signed [9:0]  hwx = 10'sd0, hwy = 10'sd0, extx = 10'sd0, exty = 10'sd0;
    reg  [7:0]   w0lx = 8'd0, w0ly = 8'd0, w0rx = 8'd0, w0ry = 8'd0;
    reg  [7:0]   w1lx = 8'd0, w1ly = 8'd0, w1rx = 8'd0, w1ry = 8'd0;
    wire         wrist_ok = kv[0] && kv[1] && kv[5] && kv[13] && kv[17];

    // 三角形網點填滿（O_TRI）
    reg  [3:0]   tri_i = 4'd0;
    reg  [2:0]   tp = 3'd0;
    reg  [4:0]   tv0 = 5'd0, tv1 = 5'd0, tv2 = 5'd0;
    reg  [7:0]   tx0 = 8'd0, ty0 = 8'd0, tx1 = 8'd0, ty1 = 8'd0, tx2 = 8'd0, ty2 = 8'd0;
    reg  [7:0]   bx0 = 8'd0, bx1 = 8'd0, by0 = 8'd0, by1 = 8'd0, tpx = 8'd0, tpy = 8'd0;
    reg signed [8:0]  tdx0 = 9'sd0, tdy0 = 9'sd0, tdx1 = 9'sd0, tdy1 = 9'sd0, tdx2 = 9'sd0, tdy2 = 9'sd0;
    reg signed [8:0]  px0 = 9'sd0, py0 = 9'sd0, px1 = 9'sd0, py1 = 9'sd0, px2 = 9'sd0, py2 = 9'sd0;
    reg signed [17:0] e0_row = 18'sd0, e1_row = 18'sd0, e2_row = 18'sd0;
    reg signed [17:0] e0 = 18'sd0, e1 = 18'sd0, e2 = 18'sd0;

    // 輪廓 / 黑邊 / 漸細實心手指（O_SEG）
    reg  [1:0]   draw_mode = 2'd0;
    reg  [1:0]   seg_tier = 2'd0;
    reg  [2:0]   b_lim = 3'd0;
    reg signed [3:0] bdx = 4'sd0, bdy = 4'sd0;
    reg  [4:0]   seg_i = 0, seg_ai = 5'd0, seg_bi = 5'd0;
    reg  [1:0]   rph = 0;
    reg  [2:0]   sp = 0;
    reg  [7:0]   lx = 0, ly = 0, lx1 = 0, ly1 = 0;
    reg signed [9:0]  ldx = 0, ldy = 0, lerr = 0;
    reg signed [10:0] le2 = 11'sd0;
    reg          lsx = 0, lsy = 0;
    reg  [7:0]   fb [0:1023];
    reg  [9:0]   fb_raddr = 10'd0;
    reg  [7:0]   fb_rdata = 8'd0;
    reg          fb_we    = 1'b0;
    reg  [9:0]   fb_waddr = 10'd0;
    reg  [7:0]   fb_wdata = 8'd0;
    always @(posedge clk) begin
        if (fb_we) fb[fb_waddr] <= fb_wdata;
        fb_rdata <= fb[fb_raddr];
    end

    reg          op_start = 0;
    reg  [2:0]   op_code = OP_STOP;
    reg  [7:0]   op_wdata = 0;
    wire         b_busy, b_done, b_err, b_ack;
    wire [7:0]   b_rdata;
    wire         scl_oe, sda_oe;

    i2c_bit u_oled_bus (
        .clk(clk), .rst_n(rst_n), .start(op_start), .op(op_code), .wdata(op_wdata),
        .mack(1'b0), .qdiv(QDIV), .busy(b_busy), .done(b_done), .err(b_err),
        .ack(b_ack), .rdata(b_rdata), .scl_oe(scl_oe), .sda_oe(sda_oe),
        .scl_i(scl), .sda_i(sda)
    );
    assign scl = scl_oe ? 1'b0 : 1'bz;
    assign sda = sda_oe ? 1'b0 : 1'bz;

    function [7:0] init_cmd(input [4:0] i);
        case (i)
            5'd0:  init_cmd = 8'hAE;  5'd1:  init_cmd = 8'hD5;  5'd2:  init_cmd = 8'h80;
            5'd3:  init_cmd = 8'hA8;  5'd4:  init_cmd = 8'h3F;  5'd5:  init_cmd = 8'hD3;
            5'd6:  init_cmd = 8'h00;  5'd7:  init_cmd = 8'h40;  5'd8:  init_cmd = 8'h8D;
            5'd9:  init_cmd = 8'h14;  5'd10: init_cmd = 8'h20;  5'd11: init_cmd = 8'h00;
            5'd12: init_cmd = 8'hA1;  5'd13: init_cmd = 8'hC8;  5'd14: init_cmd = 8'hDA;
            5'd15: init_cmd = 8'h12;  5'd16: init_cmd = 8'h81;  5'd17: init_cmd = 8'h8F;
            5'd18: init_cmd = 8'hD9;  5'd19: init_cmd = 8'hF1;  5'd20: init_cmd = 8'hDB;
            5'd21: init_cmd = 8'h40;  5'd22: init_cmd = 8'hA4;  5'd23: init_cmd = 8'hA6;
            5'd24: init_cmd = 8'h2E;  default: init_cmd = 8'hAF;
        endcase
    endfunction

    // 幾何輔助函式
    function [7:0] min3(input [7:0] a, input [7:0] b, input [7:0] c);
        reg [7:0] m;
        begin
            m = (a < b) ? a : b;
            min3 = (m < c) ? m : c;
        end
    endfunction

    function [7:0] max3(input [7:0] a, input [7:0] b, input [7:0] c);
        reg [7:0] m;
        begin
            m = (a > b) ? a : b;
            max3 = (m > c) ? m : c;
        end
    endfunction

    function [7:0] clamp_z(input signed [9:0] v, input [7:0] mn, input [7:0] mx);
        if (v < $signed({2'd0, mn})) clamp_z = mn;
        else if (v > $signed({2'd0, mx})) clamp_z = mx;
        else clamp_z = v[7:0];
    endfunction

    // 虛擬頂點：0..20 = 關鍵點, 21 = w0L, 22 = w0R, 23 = w1L, 24 = w1R
    function [7:0] get_vx(input [4:0] idx);
        case (idx)
            5'd21: get_vx = w0lx;
            5'd22: get_vx = w0rx;
            5'd23: get_vx = w1lx;
            5'd24: get_vx = w1rx;
            default: get_vx = (idx <= 5'd20) ? kx[idx*8 +: 8] : 8'd0;
        endcase
    endfunction

    function [7:0] get_vy(input [4:0] idx);
        case (idx)
            5'd21: get_vy = w0ly;
            5'd22: get_vy = w0ry;
            5'd23: get_vy = w1ly;
            5'd24: get_vy = w1ry;
            default: get_vy = (idx <= 5'd20) ? ky[idx*8 +: 8] : 8'd0;
        endcase
    endfunction

    function get_vv(input [4:0] idx);
        case (idx)
            5'd21, 5'd22, 5'd23, 5'd24: get_vv = wrist_ok;
            default: get_vv = (idx <= 5'd20) ? kv[idx] : 1'b0;
        endcase
    endfunction

    // 9 個手掌＋手腕三角形
    function [4:0] tri_v0(input [3:0] i);
        case (i)
            4'd0: tri_v0 = 5'd21; 4'd1: tri_v0 = 5'd21; 4'd2: tri_v0 = 5'd21;
            4'd3: tri_v0 = 5'd0;  4'd4: tri_v0 = 5'd0;  4'd5: tri_v0 = 5'd0;
            4'd6: tri_v0 = 5'd0;  4'd7: tri_v0 = 5'd0;  default: tri_v0 = 5'd0;
        endcase
    endfunction
    function [4:0] tri_v1(input [3:0] i);
        case (i)
            4'd0: tri_v1 = 5'd22; 4'd1: tri_v1 = 5'd24; 4'd2: tri_v1 = 5'd1;
            4'd3: tri_v1 = 5'd17; 4'd4: tri_v1 = 5'd1;  4'd5: tri_v1 = 5'd2;
            4'd6: tri_v1 = 5'd5;  4'd7: tri_v1 = 5'd9;  default: tri_v1 = 5'd13;
        endcase
    endfunction
    function [4:0] tri_v2(input [3:0] i);
        case (i)
            4'd0: tri_v2 = 5'd24; 4'd1: tri_v2 = 5'd23; 4'd2: tri_v2 = 5'd0;
            4'd3: tri_v2 = 5'd22; 4'd4: tri_v2 = 5'd2;  4'd5: tri_v2 = 5'd5;
            4'd6: tri_v2 = 5'd9;  4'd7: tri_v2 = 5'd13; default: tri_v2 = 5'd17;
        endcase
    endfunction

    // 10 段手掌＋手腕白色外框（draw_mode == 0）
    function [4:0] ol_a(input [4:0] i);
        case (i)
            5'd0: ol_a = 5'd23; 5'd1: ol_a = 5'd23; 5'd2: ol_a = 5'd24; 5'd3: ol_a = 5'd21; 5'd4: ol_a = 5'd1;
            5'd5: ol_a = 5'd2;  5'd6: ol_a = 5'd5;  5'd7: ol_a = 5'd9;  5'd8: ol_a = 5'd13; default: ol_a = 5'd17;
        endcase
    endfunction
    function [4:0] ol_b(input [4:0] i);
        case (i)
            5'd0: ol_b = 5'd24; 5'd1: ol_b = 5'd21; 5'd2: ol_b = 5'd22; 5'd3: ol_b = 5'd1;  5'd4: ol_b = 5'd2;
            5'd5: ol_b = 5'd5;  5'd6: ol_b = 5'd9;  5'd7: ol_b = 5'd13; 5'd8: ol_b = 5'd17; default: ol_b = 5'd22;
        endcase
    endfunction

    // 15 段手指節段與漸細等級（draw_mode == 1 黑邊 / 2 實心白；小指略細）
    function [4:0] fg_a(input [4:0] i);
        case (i)
            5'd0: fg_a = 5'd1;  5'd1: fg_a = 5'd2;  5'd2: fg_a = 5'd3;
            5'd3: fg_a = 5'd5;  5'd4: fg_a = 5'd6;  5'd5: fg_a = 5'd7;
            5'd6: fg_a = 5'd9;  5'd7: fg_a = 5'd10; 5'd8: fg_a = 5'd11;
            5'd9: fg_a = 5'd13; 5'd10: fg_a = 5'd14; 5'd11: fg_a = 5'd15;
            5'd12: fg_a = 5'd17; 5'd13: fg_a = 5'd18; default: fg_a = 5'd19;
        endcase
    endfunction
    function [4:0] fg_b(input [4:0] i);
        case (i)
            5'd0: fg_b = 5'd2;  5'd1: fg_b = 5'd3;  5'd2: fg_b = 5'd4;
            5'd3: fg_b = 5'd6;  5'd4: fg_b = 5'd7;  5'd5: fg_b = 5'd8;
            5'd6: fg_b = 5'd10; 5'd7: fg_b = 5'd11; 5'd8: fg_b = 5'd12;
            5'd9: fg_b = 5'd14; 5'd10: fg_b = 5'd15; 5'd11: fg_b = 5'd16;
            5'd12: fg_b = 5'd18; 5'd13: fg_b = 5'd19; default: fg_b = 5'd20;
        endcase
    endfunction
    function [1:0] fg_tier(input [4:0] i);
        case (i)
            5'd0, 5'd1, 5'd3, 5'd6, 5'd9:       fg_tier = 2'd0; // 指根粗
            5'd2, 5'd4, 5'd7, 5'd10, 5'd12, 5'd13: fg_tier = 2'd1; // 中節適中
            default:                            fg_tier = 2'd2; // 指尖細圓
        endcase
    endfunction

    // 依手數自動縮小筆刷粗細（0 最粗 ~ 3 最細 1-px）
    function [1:0] fg_tier_eff(input [4:0] i, input [2:0] cnt);
        reg [1:0] t;
        begin
            t = fg_tier(i);
            case (cnt)
                3'd1:    fg_tier_eff = t;
                3'd2:    fg_tier_eff = (t == 2'd0) ? 2'd1 : t;
                3'd3:    fg_tier_eff = (t == 2'd0) ? 2'd1 : ((t == 2'd1) ? 2'd2 : 2'd3);
                default: fg_tier_eff = (t == 2'd0) ? 2'd2 : 2'd3;
            endcase
        end
    endfunction

    // 三角形測試與網點位址
    wire tri_in = ((e0 >= 18'sd0) && (e1 >= 18'sd0) && (e2 >= 18'sd0)) ||
                  ((e0 <= 18'sd0) && (e1 <= 18'sd0) && (e2 <= 18'sd0));
    wire [9:0] taddr = {tpy[5:3], tpx[6:0]};
    wire [7:0] tmask = 8'd1 << tpy[2:0];

    // O_SEG 端點選擇與筆刷（4 級漸細：tier 0..3）
    wire [4:0] seg_a_w = (draw_mode == 2'd0) ? ol_a(seg_i) : fg_a(seg_i);
    wire [4:0] seg_b_w = (draw_mode == 2'd0) ? ol_b(seg_i) : fg_b(seg_i);
    wire [2:0] b_lim_w = (draw_mode == 2'd0) ? 3'd0 :
                         (draw_mode == 2'd1) ? ((seg_tier == 2'd0) ? 3'd3 :
                                                (seg_tier == 2'd3) ? 3'd1 : 3'd2) :
                                               ((seg_tier == 2'd0) ? 3'd2 :
                                                (seg_tier == 2'd3) ? 3'd0 : 3'd1);
    wire signed [3:0] b_neg_w = -$signed({1'b0, b_lim_w});
    wire signed [3:0] b_lim_s =  $signed({1'b0, b_lim});
    wire [3:0] abx    = bdx[3] ? (-bdx) : bdx;
    wire [3:0] aby    = bdy[3] ? (-bdy) : bdy;
    wire [4:0] ab_sum = {1'b0, abx} + {1'b0, aby};
    wire brush_hit = (draw_mode == 2'd0) ? 1'b1 :
                     (draw_mode == 2'd1) ? ((seg_tier == 2'd0) ? (ab_sum <= 5'd4) :
                                            (seg_tier == 2'd1) ? !(abx == 4'd2 && aby == 4'd2) :
                                            (seg_tier == 2'd2) ? (ab_sum <= 5'd2) :
                                                                 (ab_sum <= 5'd1)) :
                                           ((seg_tier == 2'd0) ? !(abx == 4'd2 && aby == 4'd2) :
                                            (seg_tier == 2'd2) ? (ab_sum <= 5'd1) :
                                                                 1'b1);
    wire signed [9:0] bx_s = $signed({2'b0, lx}) + $signed({{6{bdx[3]}}, bdx});
    wire signed [9:0] by_s = $signed({2'b0, ly}) + $signed({{6{bdy[3]}}, bdy});
    wire b_in  = (bx_s >= $signed({2'b0, z_xmin})) && (bx_s <= $signed({2'b0, z_xmax})) &&
                 (by_s >= $signed({2'b0, z_ymin})) && (by_s <= $signed({2'b0, z_ymax}));
    wire [9:0] baddr = {by_s[5:3], bx_s[6:0]};
    wire [7:0] bmask = 8'd1 << by_s[2:0];

    // 12-bit signed 垂直手腕向量縮放（寬度 5/16 垂直掌軸、長度 3/8 沿手腕往外）
    wire signed [11:0] ax12   = {{2{ax[9]}}, ax};
    wire signed [11:0] ay12   = {{2{ay[9]}}, ay};
    wire signed [11:0] px12   = -ay12;
    wire signed [11:0] py12   =  ax12;
    wire signed [11:0] hwx_w  = (px12 + (px12 <<< 2)) >>> 4;
    wire signed [11:0] hwy_w  = (py12 + (py12 <<< 2)) >>> 4;
    wire signed [11:0] extx_w = (ax12 + (ax12 <<< 1)) >>> 3;
    wire signed [11:0] exty_w = (ay12 + (ay12 <<< 1)) >>> 3;

    // Bresenham 連線
    wire [7:0] adx = (lx1 >= lx) ? (lx1 - lx) : (lx - lx1);
    wire [7:0] ady = (ly1 >= ly) ? (ly1 - ly) : (ly - ly1);
    wire signed [9:0] ldx_w =  $signed({2'b0, adx});
    wire signed [9:0] ldy_w = -$signed({2'b0, ady});

    task issue(input [2:0] c, input [7:0] d);
        begin
            op_code <= c;
            op_wdata <= d;
            op_start <= 1'b1;
            issuing  <= 1'b1;
        end
    endtask

    always @(posedge clk) begin
        op_start <= 1'b0;
        fb_we    <= 1'b0;

        if (!rst_n) begin
            ost <= O_BOOT; tcnt <= 0; issuing <= 0; iseq <= 0; scnt <= 0;
            pend <= 0; pcnt <= 3'd0; cur_cnt <= 3'd0; hand_i <= 2'd0;
            pkx0 <= 0; pky0 <= 0; pkx1 <= 0; pky1 <= 0; pkx2 <= 0; pky2 <= 0; pkx3 <= 0; pky3 <= 0;
            pkv0 <= 0; pkv1 <= 0; pkv2 <= 0; pkv3 <= 0;
            hx0 <= 0; hy0 <= 0; hx1 <= 0; hy1 <= 0; hx2 <= 0; hy2 <= 0; hx3 <= 0; hy3 <= 0;
            hv0 <= 0; hv1 <= 0; hv2 <= 0; hv3 <= 0;
            kx <= 0; ky <= 0; kv <= 0;
            z_xmin <= 8'd0; z_xmax <= 8'd127; z_ymin <= 8'd0; z_ymax <= 8'd63;
            div_st <= 2'd0; div_i <= 7'd0;
            wp <= 3'd0; pmx <= 8'd0; pmy <= 8'd0;
            w_dx <= 10'sd0; w_dy <= 10'sd0; ax <= 10'sd0; ay <= 10'sd0; w_dot <= 20'sd0;
            hwx <= 10'sd0; hwy <= 10'sd0; extx <= 10'sd0; exty <= 10'sd0;
            w0lx <= 8'd0; w0ly <= 8'd0; w0rx <= 8'd0; w0ry <= 8'd0;
            w1lx <= 8'd0; w1ly <= 8'd0; w1rx <= 8'd0; w1ry <= 8'd0;
            tri_i <= 4'd0; tp <= 3'd0; tv0 <= 5'd0; tv1 <= 5'd0; tv2 <= 5'd0;
            tx0 <= 8'd0; ty0 <= 8'd0; tx1 <= 8'd0; ty1 <= 8'd0; tx2 <= 8'd0; ty2 <= 8'd0;
            bx0 <= 8'd0; bx1 <= 8'd0; by0 <= 8'd0; by1 <= 8'd0; tpx <= 8'd0; tpy <= 8'd0;
            tdx0 <= 9'sd0; tdy0 <= 9'sd0; tdx1 <= 9'sd0; tdy1 <= 9'sd0; tdx2 <= 9'sd0; tdy2 <= 9'sd0;
            px0 <= 9'sd0; py0 <= 9'sd0; px1 <= 9'sd0; py1 <= 9'sd0; px2 <= 9'sd0; py2 <= 9'sd0;
            e0_row <= 18'sd0; e1_row <= 18'sd0; e2_row <= 18'sd0;
            e0 <= 18'sd0; e1 <= 18'sd0; e2 <= 18'sd0;
            draw_mode <= 2'd0; seg_tier <= 2'd0; b_lim <= 3'd0; bdx <= 4'sd0; bdy <= 4'sd0;
            seg_i <= 0; seg_ai <= 5'd0; seg_bi <= 5'd0; sp <= 0; rph <= 0;
            lx <= 8'd0; ly <= 8'd0; lx1 <= 8'd0; ly1 <= 8'd0;
            ldx <= 10'sd0; ldy <= 10'sd0; lerr <= 10'sd0; le2 <= 11'sd0;
            lsx <= 1'b0; lsy <= 1'b0;
            oled_ok <= 1'b0; oled_tx <= 1'b0;
        end else begin
            if (pose_stb) begin
                pcnt <= pose_cnt;
                pkx0 <= kp_x0; pky0 <= kp_y0; pkv0 <= kp_v0;
                pkx1 <= kp_x1; pky1 <= kp_y1; pkv1 <= kp_v1;
                pkx2 <= kp_x2; pky2 <= kp_y2; pkv2 <= kp_v2;
                pkx3 <= kp_x3; pky3 <= kp_y3; pkv3 <= kp_v3;
                pend <= 1'b1;
            end
            case (ost)
            O_BOOT: if (tcnt >= BOOT_CYC - 1) begin
                        tcnt <= 0; iseq <= 0; issuing <= 0; ost <= O_INIT;
                    end else tcnt <= tcnt + 32'd1;

            // INIT：START, 78, 00, 26 命令, STOP
            O_INIT: begin
                if (b_done) begin
                    issuing <= 0;
                    if (b_err) begin tcnt <= 0; ost <= O_ABORT; end
                    else if (iseq == 5'd29) begin iseq <= 0; oled_ok <= 1'b1; ost <= O_IDLE; end
                    else iseq <= iseq + 5'd1;
                end else if (!b_busy && !issuing) begin
                    if (iseq == 5'd0) issue(OP_START, 0);
                    else if (iseq == 5'd29) issue(OP_STOP, 0);
                    else issue(OP_WR, (iseq == 5'd1) ? ADDR_W : (iseq == 5'd2) ? 8'h00 : init_cmd(iseq - 5'd3));
                end
            end

            O_IDLE: if (pose_stb || pend) begin
                cur_cnt <= pose_stb ? pose_cnt : pcnt;
                hx0 <= pose_stb ? kp_x0 : pkx0; hy0 <= pose_stb ? kp_y0 : pky0; hv0 <= pose_stb ? kp_v0 : pkv0;
                hx1 <= pose_stb ? kp_x1 : pkx1; hy1 <= pose_stb ? kp_y1 : pky1; hv1 <= pose_stb ? kp_v1 : pkv1;
                hx2 <= pose_stb ? kp_x2 : pkx2; hy2 <= pose_stb ? kp_y2 : pky2; hv2 <= pose_stb ? kp_v2 : pkv2;
                hx3 <= pose_stb ? kp_x3 : pkx3; hy3 <= pose_stb ? kp_y3 : pky3; hv3 <= pose_stb ? kp_v3 : pkv3;
                pend <= 0; scnt <= 0; hand_i <= 2'd0;
                ost <= O_CLR;
            end

            O_CLR: begin
                fb_we <= 1'b1; fb_waddr <= scnt; fb_wdata <= 8'h00;
                if (scnt == 10'd1023) begin
                    iseq <= 0; issuing <= 0; hand_i <= 2'd0; rph <= 2'd0;
                    ost <= (cur_cnt == 3'd0) ? O_WIN : O_LOAD;
                end else scnt <= scnt + 10'd1;
            end

            // O_LOAD：載入第 hand_i 隻手座標與所屬分區裁切框
            O_LOAD: begin
                case (hand_i)
                    2'd0: begin kx <= hx0; ky <= hy0; kv <= hv0; end
                    2'd1: begin kx <= hx1; ky <= hy1; kv <= hv1; end
                    2'd2: begin kx <= hx2; ky <= hy2; kv <= hv2; end
                    default: begin kx <= hx3; ky <= hy3; kv <= hv3; end
                endcase
                case (cur_cnt)
                    3'd1: begin z_xmin <= 8'd0; z_xmax <= 8'd127; z_ymin <= 8'd0; z_ymax <= 8'd63; end
                    3'd2: if (hand_i == 2'd0) begin z_xmin <= 8'd0;  z_xmax <= 8'd61;  z_ymin <= 8'd0; z_ymax <= 8'd63; end
                          else                begin z_xmin <= 8'd65; z_xmax <= 8'd127; z_ymin <= 8'd0; z_ymax <= 8'd63; end
                    3'd3: case (hand_i)
                        2'd0: begin z_xmin <= 8'd0;  z_xmax <= 8'd40;  z_ymin <= 8'd0; z_ymax <= 8'd63; end
                        2'd1: begin z_xmin <= 8'd44; z_xmax <= 8'd83;  z_ymin <= 8'd0; z_ymax <= 8'd63; end
                        default: begin z_xmin <= 8'd87; z_xmax <= 8'd127; z_ymin <= 8'd0; z_ymax <= 8'd63; end
                    endcase
                    default: case (hand_i)
                        2'd0: begin z_xmin <= 8'd0;  z_xmax <= 8'd61;  z_ymin <= 8'd0;  z_ymax <= 8'd29; end
                        2'd1: begin z_xmin <= 8'd65; z_xmax <= 8'd127; z_ymin <= 8'd0;  z_ymax <= 8'd29; end
                        2'd2: begin z_xmin <= 8'd0;  z_xmax <= 8'd61;  z_ymin <= 8'd33; z_ymax <= 8'd63; end
                        default: begin z_xmin <= 8'd65; z_xmax <= 8'd127; z_ymin <= 8'd33; z_ymax <= 8'd63; end
                    endcase
                endcase
                wp <= 3'd0; tri_i <= 4'd0; tp <= 3'd0;
                draw_mode <= 2'd0; seg_i <= 5'd0; sp <= 3'd0;
                ost <= O_WRIST;
            end

            // O_WRIST：以掌軸垂直向量 (-ay, ax) 計算不隨旋轉/左右手翻轉的 90° 手腕四角（21=w0L, 22=w0R, 23=w1L, 24=w1R）
            O_WRIST: begin
                case (wp)
                3'd0: begin
                    pmx  <= ({1'b0, kx[5*8 +: 8]} + {1'b0, kx[13*8 +: 8]}) >> 1;
                    pmy  <= ({1'b0, ky[5*8 +: 8]} + {1'b0, ky[13*8 +: 8]}) >> 1;
                    w_dx <= $signed({2'b0, kx[1*8 +: 8]}) - $signed({2'b0, kx[0*8 +: 8]});
                    w_dy <= $signed({2'b0, ky[1*8 +: 8]}) - $signed({2'b0, ky[0*8 +: 8]});
                    wp   <= 3'd1;
                end
                3'd1: begin
                    ax <= $signed({2'b0, kx[0*8 +: 8]}) - $signed({2'b0, pmx});
                    ay <= $signed({2'b0, ky[0*8 +: 8]}) - $signed({2'b0, pmy});
                    wp <= 3'd2;
                end
                3'd2: begin
                    w_dot <= (-ay * w_dx) + (ax * w_dy);
                    extx  <= extx_w[9:0];
                    exty  <= exty_w[9:0];
                    wp    <= 3'd3;
                end
                3'd3: begin
                    hwx <= w_dot[19] ? (-hwx_w[9:0]) : hwx_w[9:0];
                    hwy <= w_dot[19] ? (-hwy_w[9:0]) : hwy_w[9:0];
                    wp  <= 3'd4;
                end
                3'd4: begin
                    w0lx <= clamp_z($signed({2'b0, kx[0*8 +: 8]}) + hwx, z_xmin, z_xmax);
                    w0ly <= clamp_z($signed({2'b0, ky[0*8 +: 8]}) + hwy, z_ymin, z_ymax);
                    w0rx <= clamp_z($signed({2'b0, kx[0*8 +: 8]}) - hwx, z_xmin, z_xmax);
                    w0ry <= clamp_z($signed({2'b0, ky[0*8 +: 8]}) - hwy, z_ymin, z_ymax);
                    wp   <= 3'd5;
                end
                default: begin
                    w1lx  <= clamp_z($signed({2'b0, w0lx}) + extx, z_xmin, z_xmax);
                    w1ly  <= clamp_z($signed({2'b0, w0ly}) + exty, z_ymin, z_ymax);
                    w1rx  <= clamp_z($signed({2'b0, w0rx}) + extx, z_xmin, z_xmax);
                    w1ry  <= clamp_z($signed({2'b0, w0ry}) + exty, z_ymin, z_ymax);
                    tri_i <= 4'd0;
                    tp    <= 3'd0;
                    ost   <= O_TRI;
                end
                endcase
            end

            // O_TRI：9 個三角形以 50% 棋盤網點填滿手掌與手腕
            O_TRI: begin
                case (tp)
                3'd0: begin
                    tv0 <= tri_v0(tri_i);
                    tv1 <= tri_v1(tri_i);
                    tv2 <= tri_v2(tri_i);
                    tp  <= 3'd1;
                end
                3'd1: begin
                    if (!get_vv(tv0) || !get_vv(tv1) || !get_vv(tv2)) begin
                        if (tri_i == 4'd8) begin
                            draw_mode <= 2'd0; seg_i <= 5'd0; sp <= 3'd0; ost <= O_SEG;
                        end else begin
                            tri_i <= tri_i + 4'd1; tp <= 3'd0;
                        end
                    end else begin
                        tx0 <= get_vx(tv0); ty0 <= get_vy(tv0);
                        tx1 <= get_vx(tv1); ty1 <= get_vy(tv1);
                        tx2 <= get_vx(tv2); ty2 <= get_vy(tv2);
                        tp  <= 3'd2;
                    end
                end
                3'd2: begin
                    bx0  <= min3(tx0, tx1, tx2);
                    bx1  <= max3(tx0, tx1, tx2);
                    by0  <= min3(ty0, ty1, ty2);
                    by1  <= max3(ty0, ty1, ty2);
                    tdx0 <= $signed({1'b0, tx1}) - $signed({1'b0, tx0});
                    tdy0 <= $signed({1'b0, ty1}) - $signed({1'b0, ty0});
                    tdx1 <= $signed({1'b0, tx2}) - $signed({1'b0, tx1});
                    tdy1 <= $signed({1'b0, ty2}) - $signed({1'b0, ty1});
                    tdx2 <= $signed({1'b0, tx0}) - $signed({1'b0, tx2});
                    tdy2 <= $signed({1'b0, ty0}) - $signed({1'b0, ty2});
                    tp   <= 3'd3;
                end
                3'd3: begin
                    px0 <= $signed({1'b0, bx0}) - $signed({1'b0, tx0});
                    py0 <= $signed({1'b0, by0}) - $signed({1'b0, ty0});
                    px1 <= $signed({1'b0, bx0}) - $signed({1'b0, tx1});
                    py1 <= $signed({1'b0, by0}) - $signed({1'b0, ty1});
                    px2 <= $signed({1'b0, bx0}) - $signed({1'b0, tx2});
                    py2 <= $signed({1'b0, by0}) - $signed({1'b0, ty2});
                    tpx <= bx0;
                    tpy <= by0;
                    tp  <= 3'd4;
                end
                3'd4: begin
                    e0_row <= (tdx0 * py0) - (tdy0 * px0);
                    e1_row <= (tdx1 * py1) - (tdy1 * px1);
                    e2_row <= (tdx2 * py2) - (tdy2 * px2);
                    e0     <= (tdx0 * py0) - (tdy0 * px0);
                    e1     <= (tdx1 * py1) - (tdy1 * px1);
                    e2     <= (tdx2 * py2) - (tdy2 * px2);
                    tp     <= 3'd5;
                end
                3'd5: begin
                    if (tri_in && ((tpx[0] ^ tpy[0]) == 1'b0)) begin
                        fb_raddr <= taddr;
                        tp       <= 3'd6;
                    end else if (tpx == bx1 && tpy == by1) begin
                        if (tri_i == 4'd8) begin
                            draw_mode <= 2'd0; seg_i <= 5'd0; sp <= 3'd0; ost <= O_SEG;
                        end else begin
                            tri_i <= tri_i + 4'd1; tp <= 3'd0;
                        end
                    end else if (tpx == bx1) begin
                        tpx    <= bx0;
                        tpy    <= tpy + 8'd1;
                        e0_row <= e0_row + tdx0;
                        e1_row <= e1_row + tdx1;
                        e2_row <= e2_row + tdx2;
                        e0     <= e0_row + tdx0;
                        e1     <= e1_row + tdx1;
                        e2     <= e2_row + tdx2;
                    end else begin
                        tpx <= tpx + 8'd1;
                        e0  <= e0 - tdy0;
                        e1  <= e1 - tdy1;
                        e2  <= e2 - tdy2;
                    end
                end
                3'd6: tp <= 3'd7;
                default: begin // 3'd7: BRAM 讀出完成 → 寫入網點白像素並前進
                    fb_we    <= 1'b1;
                    fb_waddr <= taddr;
                    fb_wdata <= fb_rdata | tmask;
                    if (tpx == bx1 && tpy == by1) begin
                        if (tri_i == 4'd8) begin
                            draw_mode <= 2'd0; seg_i <= 5'd0; sp <= 3'd0; ost <= O_SEG;
                        end else begin
                            tri_i <= tri_i + 4'd1; tp <= 3'd0;
                        end
                    end else if (tpx == bx1) begin
                        tpx    <= bx0;
                        tpy    <= tpy + 8'd1;
                        e0_row <= e0_row + tdx0;
                        e1_row <= e1_row + tdx1;
                        e2_row <= e2_row + tdx2;
                        e0     <= e0_row + tdx0;
                        e1     <= e1_row + tdx1;
                        e2     <= e2_row + tdx2;
                        tp     <= 3'd5;
                    end else begin
                        tpx <= tpx + 8'd1;
                        e0  <= e0 - tdy0;
                        e1  <= e1 - tdy1;
                        e2  <= e2 - tdy2;
                        tp  <= 3'd5;
                    end
                end
                endcase
            end

            // O_SEG：draw_mode 0 = 手掌/手腕 1px 白框，1 = 手指 1px 黑邊，2 = 漸細實心白手指
            O_SEG: begin
                case (sp)
                3'd0: begin
                    if (!get_vv(seg_a_w) || !get_vv(seg_b_w)) begin
                        if (draw_mode == 2'd0 && seg_i == 5'd9) begin
                            draw_mode <= 2'd1; seg_i <= 5'd0;
                        end else if (draw_mode == 2'd1 && seg_i == 5'd14) begin
                            draw_mode <= 2'd2; seg_i <= 5'd0;
                        end else if (draw_mode == 2'd2 && seg_i == 5'd14) begin
                            if (({1'b0, hand_i} + 3'd1) < cur_cnt) begin
                                hand_i <= hand_i + 2'd1; ost <= O_LOAD;
                            end else if (cur_cnt >= 3'd2) begin
                                div_st <= 2'd0; div_i <= 7'd0; ost <= O_DIV;
                            end else begin
                                iseq <= 5'd0; issuing <= 1'b0; rph <= 2'd0; ost <= O_WIN;
                            end
                        end else seg_i <= seg_i + 5'd1;
                    end else begin
                        seg_ai   <= seg_a_w;
                        seg_bi   <= seg_b_w;
                        seg_tier <= fg_tier_eff(seg_i, cur_cnt);
                        sp       <= 3'd1;
                    end
                end
                3'd1: begin
                    lx  <= get_vx(seg_ai); ly  <= get_vy(seg_ai);
                    lx1 <= get_vx(seg_bi); ly1 <= get_vy(seg_bi);
                    sp  <= 3'd2;
                end
                3'd2: begin
                    ldx  <= ldx_w; ldy <= ldy_w; lsx <= (lx1 >= lx); lsy <= (ly1 >= ly);
                    lerr <= ldx_w + ldy_w;
                    sp   <= 3'd3;
                end
                3'd3: begin
                    b_lim <= b_lim_w;
                    bdx   <= b_neg_w;
                    bdy   <= b_neg_w;
                    le2   <= $signed({lerr, 1'b0});
                    sp    <= 3'd4;
                end
                3'd4: begin
                    if (brush_hit && b_in) begin
                        fb_raddr <= baddr;
                        sp       <= 3'd5;
                    end else if (bdx == b_lim_s && bdy == b_lim_s) begin
                        sp <= 3'd7;
                    end else if (bdx == b_lim_s) begin
                        bdx <= -b_lim_s;
                        bdy <= bdy + 4'sd1;
                    end else begin
                        bdx <= bdx + 4'sd1;
                    end
                end
                3'd5: sp <= 3'd6;
                3'd6: begin
                    fb_we    <= 1'b1;
                    fb_waddr <= baddr;
                    fb_wdata <= (draw_mode == 2'd1) ? (fb_rdata & ~bmask) : (fb_rdata | bmask);
                    if (bdx == b_lim_s && bdy == b_lim_s) begin
                        sp <= 3'd7;
                    end else if (bdx == b_lim_s) begin
                        bdx <= -b_lim_s;
                        bdy <= bdy + 4'sd1;
                        sp  <= 3'd4;
                    end else begin
                        bdx <= bdx + 4'sd1;
                        sp  <= 3'd4;
                    end
                end
                default: begin // 3'd7: 目前點筆刷畫完 → 若到達終點就換下一段
                    if (lx == lx1 && ly == ly1) begin
                        sp <= 3'd0;
                        if (draw_mode == 2'd0 && seg_i == 5'd9) begin
                            draw_mode <= 2'd1; seg_i <= 5'd0;
                        end else if (draw_mode == 2'd1 && seg_i == 5'd14) begin
                            draw_mode <= 2'd2; seg_i <= 5'd0;
                        end else if (draw_mode == 2'd2 && seg_i == 5'd14) begin
                            if (({1'b0, hand_i} + 3'd1) < cur_cnt) begin
                                hand_i <= hand_i + 2'd1; ost <= O_LOAD;
                            end else if (cur_cnt >= 3'd2) begin
                                div_st <= 2'd0; div_i <= 7'd0; ost <= O_DIV;
                            end else begin
                                iseq <= 5'd0; issuing <= 1'b0; rph <= 2'd0; ost <= O_WIN;
                            end
                        end else seg_i <= seg_i + 5'd1;
                    end else begin
                        if (le2 >= ldy) lx <= lsx ? (lx + 8'd1) : (lx - 8'd1);
                        if (le2 <= ldx) ly <= lsy ? (ly + 8'd1) : (ly - 8'd1);
                        lerr <= lerr + ((le2 >= ldy) ? ldy : 10'sd0) + ((le2 <= ldx) ? ldx : 10'sd0);
                        sp   <= 3'd3;
                    end
                end
                endcase
            end

            // O_DIV：畫 1-px 白色分隔線（2 手 x=63；3 手 x=42,85；4 手 x=63 + y=31）
            O_DIV: begin
                case (cur_cnt)
                3'd2: begin
                    fb_we <= 1'b1; fb_waddr <= {div_i[2:0], 7'd63}; fb_wdata <= 8'hFF;
                    if (div_i == 7'd7) begin
                        iseq <= 5'd0; issuing <= 1'b0; rph <= 2'd0; ost <= O_WIN;
                    end else div_i <= div_i + 7'd1;
                end
                3'd3: begin
                    fb_we    <= 1'b1;
                    fb_waddr <= {div_i[2:0], div_i[3] ? 7'd85 : 7'd42};
                    fb_wdata <= 8'hFF;
                    if (div_i == 7'd15) begin
                        iseq <= 5'd0; issuing <= 1'b0; rph <= 2'd0; ost <= O_WIN;
                    end else div_i <= div_i + 7'd1;
                end
                default: begin // 4 手：先垂直 x=63，再水平 y=31（page 3 bit 7，read-modify-write）
                    case (div_st)
                    2'd0: begin
                        fb_we <= 1'b1; fb_waddr <= {div_i[2:0], 7'd63}; fb_wdata <= 8'hFF;
                        if (div_i == 7'd7) begin div_st <= 2'd1; div_i <= 7'd0; end
                        else div_i <= div_i + 7'd1;
                    end
                    2'd1: begin fb_raddr <= {3'd3, div_i}; div_st <= 2'd2; end
                    2'd2: div_st <= 2'd3;
                    default: begin
                        fb_we <= 1'b1; fb_waddr <= {3'd3, div_i}; fb_wdata <= fb_rdata | 8'h80;
                        if (div_i == 7'd127) begin
                            iseq <= 5'd0; issuing <= 1'b0; rph <= 2'd0; ost <= O_WIN;
                        end else begin
                            div_i <= div_i + 7'd1; div_st <= 2'd1;
                        end
                    end
                    endcase
                end
                endcase
            end

            // WIN：START, 78, 00, 21 00 7F, 22 00 07, STOP
            O_WIN: begin
                if (b_done) begin
                    issuing <= 0;
                    if (b_err) begin tcnt <= 0; ost <= O_ABORT; end
                    else if (iseq == 5'd9) begin iseq <= 0; scnt <= 10'd0; rph <= 2'd0; ost <= O_DATA; end
                    else iseq <= iseq + 5'd1;
                end else if (!b_busy && !issuing) begin
                    case (iseq)
                        5'd0: issue(OP_START, 0);
                        5'd1: issue(OP_WR, ADDR_W);
                        5'd2: issue(OP_WR, 8'h00);
                        5'd3: issue(OP_WR, 8'h21);
                        5'd4: issue(OP_WR, 8'h00);
                        5'd5: issue(OP_WR, 8'h7F);
                        5'd6: issue(OP_WR, 8'h22);
                        5'd7: issue(OP_WR, 8'h00);
                        5'd8: issue(OP_WR, 8'h07);
                        default: issue(OP_STOP, 0);
                    endcase
                end
            end

            // DATA：START, 78, 40, fb[0..1023], STOP
            O_DATA: begin
                if (b_done) begin
                    issuing <= 0;
                    if (b_err) begin tcnt <= 0; ost <= O_ABORT; end
                    else if (iseq == 5'd4) begin
                        oled_tx <= 1'b1;
                        tcnt <= 0; ost <= O_GAP;
                    end
                    else if (iseq == 5'd3) begin
                        if (scnt == 10'd1023) iseq <= 5'd4;
                        else begin scnt <= scnt + 10'd1; rph <= 2'd0; end
                    end else iseq <= iseq + 5'd1;
                end else if (!b_busy && !issuing) begin
                    case (iseq)
                        5'd0: issue(OP_START, 0);
                        5'd1: issue(OP_WR, ADDR_W);
                        5'd2: issue(OP_WR, 8'h40);
                        5'd3: case (rph)
                                  2'd0: begin fb_raddr <= scnt; rph <= 2'd1; end
                                  2'd1: rph <= 2'd2;
                                  default: issue(OP_WR, fb_rdata);
                              endcase
                        default: issue(OP_STOP, 0);
                    endcase
                end
            end

            O_GAP: if (tcnt >= GAP_CYC - 1) begin
                       tcnt <= 0; iseq <= 0; issuing <= 0; ost <= O_IDLE;
                   end else tcnt <= tcnt + 32'd1;

            O_ABORT: begin
                if (b_done) begin
                    issuing <= 0; oled_ok <= 1'b0; tcnt <= 0; ost <= O_BOOT;
                    if ((cur_cnt != 3'd0) && !pend && !pose_stb) begin
                        pcnt <= cur_cnt;
                        pkx0 <= hx0; pky0 <= hy0; pkv0 <= hv0;
                        pkx1 <= hx1; pky1 <= hy1; pkv1 <= hv1;
                        pkx2 <= hx2; pky2 <= hy2; pkv2 <= hv2;
                        pkx3 <= hx3; pky3 <= hy3; pkv3 <= hv3;
                        pend <= 1'b1;
                    end
                end else if (!b_busy && !issuing) issue(OP_RECOVER, 0);
            end

            default: ost <= O_BOOT;
            endcase
        end
    end
endmodule

`default_nettype wire
