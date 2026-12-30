`timescale 1ns/1ps
`default_nettype none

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
