// dash_snapshot.v  -  runs in YOUR system clock domain (27 MHz on Tang Nano 9K)
//
// SNAP_HZ times a second it samples your monitoring signals, computes
//   * time-to-limit  = (vmax - v) / rate   (seconds, 0..99)
//   * BCD digits for every number on screen
//   * graph heights (0..127 px) for voltage, current and the limit line
// and publishes them on a bus + toggles o_toggle. The bus is held constant
// between snapshots, so the HDMI side can safely copy it after syncing the toggle.
module dash_snapshot #(
    parameter SYS_CLK_HZ = 27000000,
    parameter SNAP_HZ    = 10,          // graph scroll speed (samples / s)
    parameter V_FS_CV    = 2500,        // voltage graph full scale, centivolts (2500 = 25.00 V)
    parameter I_FS_MA    = 5000         // current graph full scale, mA       (5000 = 5.000 A)
)(
    input  wire               clk,
    input  wire               rst_n,
    // ---------- from your monitoring design ----------
    input  wire [15:0]        v_cv,         // filtered voltage, centivolts (1234 = 12.34 V)
    input  wire [15:0]        i_ma,         // filtered current, milliamps
    input  wire signed [15:0] rate_cvps,    // dV/dt, centivolts per second (signed)
    input  wire [15:0]        vmax_cv,      // trip limit, centivolts
    input  wire [1:0]         state,        // 0 GREEN, 1 YELLOW, 2 PRE-RED, 3 RED
    input  wire               trip_latched,
    input  wire               ads_ok,
    input  wire               sms_sent,
    input  wire               call_placed,
    // ---------- snapshot bus to dash_render ----------
    output reg  [15:0]        o_v_bcd,      // 4 digits  dd.dd
    output reg  [15:0]        o_i_bcd,      // 4 digits  d.ddd
    output reg  [15:0]        o_lim_bcd,    // 4 digits  dd.dd
    output reg  [11:0]        o_r_bcd,      // 3 digits  d.dd
    output reg                o_r_neg,
    output reg  [7:0]         o_t_bcd,      // 2 digits  seconds
    output reg                o_t_valid,
    output reg  [6:0]         o_hv,
    output reg  [6:0]         o_hi,
    output reg  [6:0]         o_hlim,
    output reg  [1:0]         o_state,
    output reg                o_trip,
    output reg                o_ads,
    output reg                o_sms,
    output reg                o_call,
    output reg                o_toggle
);
    localparam integer DIVN = SYS_CLK_HZ / SNAP_HZ;
    localparam [17:0]  KV   = (127 * 65536) / V_FS_CV;   // height = v * KV >> 16
    localparam [17:0]  KI   = (127 * 65536) / I_FS_MA;

    // ---------- snapshot timer ----------
    reg [31:0] tcnt;
    wire tick = (tcnt == DIVN - 1);
    always @(posedge clk) begin
        if (!rst_n || tick) tcnt <= 32'd0;
        else                tcnt <= tcnt + 32'd1;
    end

    // ---------- latched copy ----------
    reg [15:0]        s_v, s_i, s_vmax;
    reg signed [15:0] s_r;
    reg [1:0]         s_state;
    reg               s_trip, s_ads, s_sms, s_call;

    // ---------- divider (vmax - v) / rate ----------
    reg [15:0] dv_num, dv_den, dv_quo;
    reg [16:0] dv_rem;
    wire [16:0] dv_try = {dv_rem[15:0], dv_num[15]};

    // ---------- BCD converters ----------
    reg         bcd_start;
    reg  [15:0] b_in_v, b_in_i, b_in_lim, b_in_r, b_in_t;
    wire [19:0] b_v, b_i, b_lim, b_r, b_t;
    bin2bcd u_bv (.clk(clk), .start(bcd_start), .bin(b_in_v),   .bcd(b_v));
    bin2bcd u_bi (.clk(clk), .start(bcd_start), .bin(b_in_i),   .bcd(b_i));
    bin2bcd u_bl (.clk(clk), .start(bcd_start), .bin(b_in_lim), .bcd(b_lim));
    bin2bcd u_br (.clk(clk), .start(bcd_start), .bin(b_in_r),   .bcd(b_r));
    bin2bcd u_bt (.clk(clk), .start(bcd_start), .bin(b_in_t),   .bcd(b_t));

    // ---------- graph heights ----------
    wire [33:0] pv = s_v    * KV;
    wire [33:0] pi = s_i    * KI;
    wire [33:0] pl = s_vmax * KV;
    function [6:0] sat127;
        input [33:0] p;
        sat127 = (p[33:16] > 18'd127) ? 7'd127 : p[22:16];
    endfunction

    // absolute rate, clamped to 9.99 V/s
    wire [15:0] r_abs  = s_r[15] ? (~s_r + 16'd1) : s_r;
    wire        r_pos  = (s_r > 16'sd0);
    wire        at_lim = (s_v >= s_vmax);

    // ---------- sequencer ----------
    localparam S_IDLE = 2'd0, S_DIV = 2'd1, S_BCD = 2'd2, S_PUB = 2'd3;
    reg [1:0] fsm;
    reg [4:0] step;
    reg       t_valid;

    always @(posedge clk) begin
        bcd_start <= 1'b0;
        if (!rst_n) begin
            fsm      <= S_IDLE;
            o_toggle <= 1'b0;
            o_state  <= 2'd0; o_trip <= 1'b0; o_ads <= 1'b0; o_sms <= 1'b0; o_call <= 1'b0;
            o_v_bcd  <= 16'd0; o_i_bcd <= 16'd0; o_lim_bcd <= 16'd0; o_r_bcd <= 12'd0;
            o_r_neg  <= 1'b0; o_t_bcd <= 8'd0; o_t_valid <= 1'b0;
            o_hv <= 7'd0; o_hi <= 7'd0; o_hlim <= 7'd0;
        end else begin
            case (fsm)
            S_IDLE: if (tick) begin
                s_v <= v_cv; s_i <= i_ma; s_r <= rate_cvps; s_vmax <= vmax_cv;
                s_state <= state; s_trip <= trip_latched; s_ads <= ads_ok;
                s_sms <= sms_sent; s_call <= call_placed;
                fsm  <= S_DIV;
                step <= 5'd0;
            end
            S_DIV: begin
                if (step == 5'd0) begin                 // set up the division
                    dv_num <= at_lim ? 16'd0 : (s_vmax - s_v);
                    dv_den <= r_pos  ? s_r   : 16'd1;
                    dv_rem <= 17'd0;
                    dv_quo <= 16'd0;
                    step   <= 5'd1;
                end else begin                          // 16 restoring steps
                    dv_num <= dv_num << 1;
                    if (dv_try >= {1'b0, dv_den}) begin
                        dv_rem <= dv_try - {1'b0, dv_den};
                        dv_quo <= {dv_quo[14:0], 1'b1};
                    end else begin
                        dv_rem <= dv_try;
                        dv_quo <= {dv_quo[14:0], 1'b0};
                    end
                    if (step == 5'd16) begin
                        fsm  <= S_BCD;
                        step <= 5'd0;
                    end else
                        step <= step + 5'd1;
                end
            end
            S_BCD: begin
                if (step == 5'd0) begin
                    b_in_v   <= (s_v    > 16'd9999) ? 16'd9999 : s_v;
                    b_in_i   <= (s_i    > 16'd9999) ? 16'd9999 : s_i;
                    b_in_lim <= (s_vmax > 16'd9999) ? 16'd9999 : s_vmax;
                    b_in_r   <= (r_abs  > 16'd999)  ? 16'd999  : r_abs;
                    b_in_t   <= at_lim ? 16'd0 : ((dv_quo > 16'd99) ? 16'd99 : dv_quo);
                    t_valid  <= r_pos | at_lim;
                    step     <= 5'd1;
                end else if (step == 5'd1) begin
                    bcd_start <= 1'b1;
                    step      <= 5'd2;
                end else if (step == 5'd20) begin
                    fsm <= S_PUB;
                end else
                    step <= step + 5'd1;
            end
            S_PUB: begin
                o_v_bcd   <= b_v[15:0];
                o_i_bcd   <= b_i[15:0];
                o_lim_bcd <= b_lim[15:0];
                o_r_bcd   <= b_r[11:0];
                o_r_neg   <= s_r[15];
                o_t_bcd   <= b_t[7:0];
                o_t_valid <= t_valid;
                o_hv      <= sat127(pv);
                o_hi      <= sat127(pi);
                o_hlim    <= sat127(pl);
                o_state   <= s_state;
                o_trip    <= s_trip;
                o_ads     <= s_ads;
                o_sms     <= s_sms;
                o_call    <= s_call;
                o_toggle  <= ~o_toggle;
                fsm       <= S_IDLE;
            end
            endcase
        end
    end
endmodule
