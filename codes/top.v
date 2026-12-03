// top.v - Transformer fault PREDICTION system on Tang Nano 9K (FPGA only, no MCU)
//
//  ADS1115 (I2C) <- V1725 (A0), ACS712-20A (A1)    both through 3.3k/4.7k dividers
//  Relay 1 : trip (NC = green "load" LED, NO = red LED)
//  Relay 2 : yellow LED (blinks in YELLOW, solid in PRE-RED)
//  Relay 3 : pre-emptive load-shedding output (on in PRE-RED and RED)
//  A7670C  : SMS + voice call via AT commands on UART TX
//  HDMI    : live dashboard with prediction (640x480)
//  Button S1 (pin 3): reset the trip after inspection
module top #(
    parameter CLK_HZ  = 27000000,
    parameter I2C_HZ  = 100000,
    parameter BAUD    = 115200,
    parameter [103:0] PHONE = "+91XXXXXXXXXX",    // <-- put your number here (13 chars)
    parameter [15:0] VMAX_CV = 16'd1100,           // trip limit 11.00 V
    parameter IMAX_MA = 2000,                      // over-current trip 2.000 A
    parameter BOOT_S  = 20,                        // A7670C network registration time
    parameter DEB_MS  = 20
)(
    input  wire       clk,          // 27 MHz, pin 52
    input  wire       btn_reset_n,  // S1, pin 3, active low
    inout  wire       i2c_scl,      // pin 25
    inout  wire       i2c_sda,      // pin 26
    output wire       sim_tx,       // pin 27 -> A7670C RXD
    output wire       relay_trip,   // pin 29 (open drain, low = relay ON)
    output wire       relay_yel,    // pin 30
    output wire       relay_aux,    // pin 33
    output wire [5:0] led_n,        // onboard LEDs, active low
    output wire       tmds_clk_p, tmds_clk_n,
    output wire [2:0] tmds_d_p,  tmds_d_n
);
    // ---------------- power-on reset ----------------
    reg [15:0] por = 16'd0;
    wire rst = ~por[15];
    always @(posedge clk) if (!por[15]) por <= por + 16'd1;

    // ---------------- reset button debounce ----------------
    reg [2:0]  bsync = 3'd0;
    reg [31:0] bcnt = 32'd0;
    reg        bstable = 1'b0, bprev = 1'b0;
    always @(posedge clk) begin
        bsync <= {bsync[1:0], ~btn_reset_n};
        if (bsync[2] != bstable) begin
            if (bcnt == CLK_HZ / 1000 * DEB_MS) begin bstable <= bsync[2]; bcnt <= 32'd0; end
            else bcnt <= bcnt + 32'd1;
        end else bcnt <= 32'd0;
        bprev <= bstable;
    end
    wire trip_reset = bstable & ~bprev;

    // ---------------- ADS1115 ----------------
    wire        scl_rel, sda_rel, ads_ok, new0, new1;
    wire [15:0] raw0, raw1;
    assign i2c_scl = scl_rel ? 1'bz : 1'b0;
    assign i2c_sda = sda_rel ? 1'bz : 1'b0;
    ads1115_reader #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) u_ads (
        .clk(clk), .rst(rst), .scl_rel(scl_rel), .sda_rel(sda_rel), .sda_in(i2c_sda),
        .raw0(raw0), .raw1(raw1), .new0(new0), .new1(new1), .ok(ads_ok));

    // ---------------- monitoring + prediction ----------------
    wire [15:0]        v_cv, i_ma;
    wire signed [15:0] rate_cvps;
    wire [1:0]         state;
    wire               trip_latched, tte_valid;
    wire [7:0]         tte_s;
    monitor #(.CLK_HZ(CLK_HZ), .VMAX_CV(VMAX_CV), .IMAX_MA(IMAX_MA)) u_mon (
        .clk(clk), .rst(rst), .raw_v(raw0), .new_v(new0), .raw_i(raw1), .new_i(new1),
        .trip_reset(trip_reset), .v_cv(v_cv), .i_ma(i_ma), .rate_cvps(rate_cvps),
        .state(state), .trip_latched(trip_latched), .tte_s(tte_s), .tte_valid(tte_valid));

    // ---------------- relays (open drain: 0 = ON, Z = OFF) ----------------
    reg [24:0] blink = 25'd0;
    always @(posedge clk) blink <= (blink == CLK_HZ / 2 - 1) ? 25'd0 : blink + 25'd1;
    reg blink_on = 1'b0;
    always @(posedge clk) if (blink == 25'd0) blink_on <= ~blink_on;

    wire on_trip = trip_latched;
    wire on_yel  = (state == 2'd1 && blink_on) || (state == 2'd2);
    wire on_aux  = (state >= 2'd2);
    assign relay_trip = on_trip ? 1'b0 : 1'bz;
    assign relay_yel  = on_yel  ? 1'b0 : 1'bz;
    assign relay_aux  = on_aux  ? 1'b0 : 1'bz;

    // ---------------- A7670C alerts ----------------
    wire sms_sent, call_placed;
    a7670_alert #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .PHONE(PHONE), .BOOT_S(BOOT_S)) u_sim (
        .clk(clk), .rst(rst), .state(state), .v_cv(v_cv), .vmax_cv(VMAX_CV), .tte_s(tte_s),
        .tx(sim_tx), .sms_sent(sms_sent), .call_placed(call_placed));

    // ---------------- onboard LEDs (active low) ----------------
    assign led_n = ~{blink_on, ads_ok, sms_sent | call_placed, state == 2'd3, state == 2'd2 || state == 2'd1, state == 2'd0};

    // ---------------- HDMI dashboard ----------------
    hdmi_dashboard #(.SYS_CLK_HZ(CLK_HZ), .SNAP_HZ(10), .V_FS_CV(1200), .I_FS_MA(1000)) u_hdmi (
        .clk_27m(clk), .rst_n(~rst),
        .v_cv(v_cv), .i_ma(i_ma), .rate_cvps(rate_cvps), .vmax_cv(VMAX_CV),
        .state(state), .trip_latched(trip_latched), .ads_ok(ads_ok),
        .sms_sent(sms_sent), .call_placed(call_placed),
        .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));
endmodule
