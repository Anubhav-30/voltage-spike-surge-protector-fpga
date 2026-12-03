// a7670_alert.v - sends SMS / places a call through the A7670C using AT commands (UART TX only).
// Runs on its own; the protection logic never waits for it.
//   enter YELLOW (or worse) -> SMS "voltage rising ... expected in XX s"
//   enter PRE-RED           -> voice call, rings ~20 s, then hangs up
//   enter RED (tripped)     -> SMS "tripped"
// Each alert fires once and re-arms only after the system is back to GREEN.
module a7670_alert #(
    parameter CLK_HZ = 27000000,
    parameter BAUD   = 115200,
    parameter [103:0] PHONE = "+918792789691",   // 13 characters: +91 and 10 digits
    parameter BOOT_S = 20                         // let the module register on the network
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [1:0]  state,
    input  wire [15:0] v_cv,
    input  wire [15:0] vmax_cv,
    input  wire [7:0]  tte_s,
    output wire        tx,
    output reg         sms_sent,
    output reg         call_placed
);
    localparam integer SEC = CLK_HZ;

    // ---------- UART ----------
    reg        tx_go;
    reg  [7:0] tx_byte;
    wire       tx_busy;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .rst(rst), .go(tx_go), .data(tx_byte), .busy(tx_busy), .tx(tx));

    // ---------- script ROM ----------
    reg  [8:0] pc;
    wire [7:0] rom;
    a7670_rom u_rom (.addr(pc), .data(rom));

    // ---------- numbers for the message ----------
    reg         bcd_go;
    reg  [15:0] c_v, c_lim, c_t;
    wire [19:0] bv, bl, bt;
    bin2bcd u_b0 (.clk(clk), .start(bcd_go), .bin(c_v),   .bcd(bv));
    bin2bcd u_b1 (.clk(clk), .start(bcd_go), .bin(c_lim), .bcd(bl));
    bin2bcd u_b2 (.clk(clk), .start(bcd_go), .bin(c_t),   .bcd(bt));

    // ---------- boot delay ----------
    reg [31:0] boot;
    wire ready = (boot >= BOOT_S * SEC);
    always @(posedge clk)
        if (rst) boot <= 32'd0; else if (!ready) boot <= boot + 32'd1;

    // ---------- events ----------
    reg arm_sms, arm_call, arm_trip, pend_sms, pend_call, pend_trip;

    // ---------- sequencer ----------
    localparam S_IDLE = 3'd0, S_PREP = 3'd1, S_FETCH = 3'd2, S_SEND = 3'd3,
               S_TXW = 3'd4, S_DELAY = 3'd5, S_SUB = 3'd6;
    localparam SC_SMS = 2'd0, SC_CALL = 2'd1, SC_TRIP = 2'd2;
    reg [2:0]  fsm;
    reg [1:0]  script;
    reg [31:0] dcnt;
    reg [2:0]  sub;
    reg [3:0]  k;
    reg        in_sub, txw_hi;

    function [7:0] dg; input [3:0] d; dg = 8'd48 + {4'd0, d}; endfunction

    reg [7:0] sub_ch; reg [3:0] sub_len;
    always @(*) begin
        sub_ch = " "; sub_len = 4'd0;
        case (sub)
            3'd4: begin sub_len = 4'd13; sub_ch = PHONE[(12 - k) * 8 +: 8]; end
            3'd5: begin sub_len = 4'd5;
                  case (k) 4'd0: sub_ch = dg(bv[15:12]); 4'd1: sub_ch = dg(bv[11:8]); 4'd2: sub_ch = ".";
                           4'd3: sub_ch = dg(bv[7:4]);   default: sub_ch = dg(bv[3:0]); endcase end
            3'd6: begin sub_len = 4'd5;
                  case (k) 4'd0: sub_ch = dg(bl[15:12]); 4'd1: sub_ch = dg(bl[11:8]); 4'd2: sub_ch = ".";
                           4'd3: sub_ch = dg(bl[7:4]);   default: sub_ch = dg(bl[3:0]); endcase end
            default: begin sub_len = 4'd2; sub_ch = (k == 4'd0) ? dg(bt[7:4]) : dg(bt[3:0]); end
        endcase
    end

    always @(posedge clk) begin
        tx_go <= 1'b0; bcd_go <= 1'b0;
        if (rst) begin
            fsm <= S_IDLE; sms_sent <= 1'b0; call_placed <= 1'b0;
            arm_sms <= 1'b1; arm_call <= 1'b1; arm_trip <= 1'b1;
            pend_sms <= 1'b0; pend_call <= 1'b0; pend_trip <= 1'b0;
        end else begin
            // ---- event detection ----
            if (state == 2'd0) begin
                arm_sms <= 1'b1; arm_call <= 1'b1; arm_trip <= 1'b1;
                pend_sms <= 1'b0; pend_call <= 1'b0;          // a pending TRIP SMS is always sent
                if (fsm == S_IDLE && !pend_trip) begin sms_sent <= 1'b0; call_placed <= 1'b0; end
            end else begin
                if (arm_sms)                     begin arm_sms  <= 1'b0; pend_sms  <= 1'b1; end
                if (arm_call && state >= 2'd2)   begin arm_call <= 1'b0; pend_call <= 1'b1; end
                if (arm_trip && state == 2'd3)   begin arm_trip <= 1'b0; pend_trip <= 1'b1; end
            end

            // ---- script runner ----
            case (fsm)
            S_IDLE: if (ready && (pend_trip || pend_call || pend_sms)) begin
                if (pend_trip)      begin script <= SC_TRIP; pc <= 9'd256; pend_trip <= 1'b0; pend_sms <= 1'b0; end
                else if (pend_call) begin script <= SC_CALL; pc <= 9'd128; pend_call <= 1'b0; end
                else                begin script <= SC_SMS;  pc <= 9'd0;   pend_sms  <= 1'b0; end
                c_v <= v_cv; c_lim <= vmax_cv; c_t <= {8'd0, tte_s};
                bcd_go <= 1'b1; dcnt <= 32'd0; fsm <= S_PREP;
            end
            S_PREP: begin                                   // let the BCD converters finish
                dcnt <= dcnt + 32'd1;
                if (dcnt == 32'd20) fsm <= S_FETCH;
            end
            S_FETCH: begin
                in_sub <= 1'b0;
                if (rom == 8'h00) begin
                    if (script != SC_CALL) sms_sent <= 1'b1;
                    fsm <= S_IDLE;
                end else if (rom >= 8'h01 && rom <= 8'h03) begin
                    dcnt <= (rom == 8'h01) ? SEC : (rom == 8'h02) ? 5 * SEC : 20 * SEC;
                    if (rom == 8'h03) call_placed <= 1'b1;
                    pc <= pc + 9'd1; fsm <= S_DELAY;
                end else if (rom >= 8'h04 && rom <= 8'h07) begin
                    sub <= rom[2:0]; k <= 4'd0; pc <= pc + 9'd1; fsm <= S_SUB;
                end else begin
                    tx_byte <= rom; pc <= pc + 9'd1; fsm <= S_SEND;
                end
            end
            S_SUB: begin
                in_sub <= 1'b1;
                if (k == sub_len) fsm <= S_FETCH;
                else begin tx_byte <= sub_ch; k <= k + 4'd1; fsm <= S_SEND; end
            end
            S_SEND: if (!tx_busy) begin tx_go <= 1'b1; txw_hi <= 1'b0; fsm <= S_TXW; end
            S_TXW: begin
                if (tx_busy) txw_hi <= 1'b1;
                else if (txw_hi) fsm <= in_sub ? S_SUB : S_FETCH;
            end
            S_DELAY: begin
                if (dcnt == 32'd0 || (script == SC_CALL && pend_trip && dcnt > SEC)) begin
                    if (dcnt == 32'd0) fsm <= S_FETCH;
                    else dcnt <= 32'd0;                   // tripped while ringing: hang up now
                end
                else dcnt <= dcnt - 32'd1;
            end
            default: fsm <= S_IDLE;
            endcase
        end
    end
endmodule
