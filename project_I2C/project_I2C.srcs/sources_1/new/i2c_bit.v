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

`default_nettype wire
