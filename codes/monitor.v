// monitor.v - filtering, unit conversion, rise-rate, PREDICTION, state and trip latch
//
// Prediction ("Predict Anything"): every 100 ms the rise rate over the last 2 s is
// measured and the voltage is extrapolated forward:
//   YELLOW  : rising and  V + rate*YELLOW_S >= VMAX        (limit reached within 30 s)
//   PRE-RED : rising and  V + rate*PRERED_S >= VMAX  or V >= 95 % of VMAX
//   RED     : V >= VMAX or I >= IMAX  ->  trip relay latches, needs reset button
// time_to_limit = (VMAX - V) / rate  is also computed for the SMS and the screen.
module monitor #(
    parameter CLK_HZ     = 27000000,
    // ADC counts -> units (see INTEGRATION notes for the maths)
    parameter V_K        = 6972,     // centivolts = counts * V_K >> 16   (V1725 + 3.3k/4.7k divider)
    parameter I_K        = 545,      // mA = |counts - zero| * I_K >> 8   (ACS712-20A + divider)
    parameter VMAX_CV    = 1100,     // trip limit 11.00 V
    parameter IMAX_MA    = 2000,     // over-current trip 2.000 A
    parameter MIN_RATE   = 3,        // cV/s; slower than 0.03 V/s is "not rising"
    parameter YELLOW_S   = 30,
    parameter PRERED_S   = 10,
    parameter PRERED_PCT = 95,
    parameter UP_N       = 3,        // 100 ms samples a worse state must persist
    parameter DOWN_N     = 20        // 100 ms samples before stepping back down
)(
    input  wire               clk,
    input  wire               rst,
    input  wire [15:0]        raw_v,
    input  wire               new_v,
    input  wire [15:0]        raw_i,
    input  wire               new_i,
    input  wire               trip_reset,     // 1-clk pulse from debounced button
    output reg  [15:0]        v_cv,
    output reg  [15:0]        i_ma,
    output reg  signed [15:0] rate_cvps,
    output wire [1:0]         state,
    output reg                trip_latched,
    output reg  [7:0]         tte_s,
    output reg                tte_valid
);
    localparam integer TICK_DIV = CLK_HZ / 10;      // 10 Hz
    localparam integer WARM_T   = 30;               // 3 s warm-up (filters settle, ACS712 zero)

    // ---------------- filters ----------------
    reg [19:0] ev;                 // voltage EMA, counts << 4
    reg [23:0] ez;                 // current zero (slow EMA during warm-up), counts << 8
    reg [19:0] ea;                 // |current| EMA, counts << 4
    reg [15:0] izero;
    reg [5:0]  warm;
    wire       warmed = (warm == WARM_T);

    wire signed [20:0] dv  = $signed({1'b0, raw_v, 4'd0}) - $signed({1'b0, ev});
    wire signed [24:0] dz  = $signed({1'b0, raw_i, 8'd0}) - $signed({1'b0, ez});
    wire        [15:0] iab = (raw_i > izero) ? (raw_i - izero) : (izero - raw_i);
    wire signed [20:0] da  = $signed({1'b0, iab, 4'd0}) - $signed({1'b0, ea});

    reg seed_v, seed_i;            // first sample initialises each filter (no slow start-up ramp)
    always @(posedge clk) begin
        if (rst) begin
            ev <= 20'd0; ez <= 24'd0; ea <= 20'd0; seed_v <= 1'b1; seed_i <= 1'b1;
        end else begin
            if (new_v) begin
                ev <= seed_v ? {raw_v, 4'd0} : ev + {{3{dv[20]}}, dv[20:3]};    // alpha = 1/8
                seed_v <= 1'b0;
            end
            if (new_i && !warmed) begin                                       // ACS712 zero, alpha = 1/16
                ez <= seed_i ? {raw_i, 8'd0} : ez + {{4{dz[24]}}, dz[24:4]};
                seed_i <= 1'b0;
            end
            if (new_i && warmed) ea <= ea + {{4{da[20]}}, da[20:4]};          // alpha = 1/16
        end
    end

    // ---------------- unit conversion ----------------
    wire [32:0] vprod = ev[19:4] * V_K;
    wire [31:0] iprod = ea[19:4] * I_K;
    always @(posedge clk) begin
        v_cv <= (vprod[32:16] > 17'd65535) ? 16'hFFFF : vprod[31:16];
        i_ma <= warmed ? ((iprod[31:8] > 24'd65535) ? 16'hFFFF : iprod[23:8]) : 16'd0;
    end

    // ---------------- 10 Hz tick, warm-up, rate over 2 s ----------------
    reg [31:0] tcnt;
    reg        tick = 1'b0, calc = 1'b0;
    reg [15:0] hist [0:20];
    reg [4:0]  hfill;
    integer    k;
    always @(posedge clk) begin
        tick <= 1'b0;
        calc <= tick;
        if (rst) begin
            tcnt <= 32'd0; warm <= 6'd0; hfill <= 5'd0; rate_cvps <= 16'sd0; izero <= 16'd0;
        end else begin
            if (tcnt == TICK_DIV - 1) begin tcnt <= 32'd0; tick <= 1'b1; end
            else tcnt <= tcnt + 32'd1;
            if (tick) begin
                if (!warmed) begin
                    warm <= warm + 6'd1;
                    if (warm == WARM_T - 1) izero <= ez[23:8];          // ACS712 zero point
                end else begin
                    for (k = 20; k > 0; k = k - 1) hist[k] <= hist[k-1];
                    hist[0] <= v_cv;
                    if (hfill != 5'd21) hfill <= hfill + 5'd1;
                end
            end
            if (calc && hfill == 5'd21)
                rate_cvps <= ($signed({1'b0, hist[0]}) - $signed({1'b0, hist[20]})) >>> 1;   // cV per s
        end
    end

    // ---------------- prediction ----------------
    wire signed [31:0] v_s    = $signed({16'd0, v_cv});
    wire signed [31:0] r_s    = {{16{rate_cvps[15]}}, rate_cvps};
    wire               rising = (rate_cvps >= MIN_RATE);
    wire signed [31:0] p_yel  = v_s + r_s * YELLOW_S;
    wire signed [31:0] p_pre  = v_s + r_s * PRERED_S;
    wire               c_yel  = rising && (p_yel >= VMAX_CV);
    wire               c_pre  = (rising && (p_pre >= VMAX_CV)) || (v_cv * 100 >= VMAX_CV * PRERED_PCT);
    wire [1:0]         target = c_pre ? 2'd2 : (c_yel ? 2'd1 : 2'd0);

    reg [1:0] st;
    reg [5:0] up_cnt, dn_cnt;
    assign state = trip_latched ? 2'd3 : st;

    wire over = warmed && ((v_cv >= VMAX_CV) || (i_ma >= IMAX_MA));

    always @(posedge clk) begin
        if (rst) begin
            st <= 2'd0; up_cnt <= 6'd0; dn_cnt <= 6'd0; trip_latched <= 1'b0;
        end else begin
            // protection: checked every clock, no waiting for the 10 Hz prediction
            if (over) trip_latched <= 1'b1;
            else if (trip_reset) begin trip_latched <= 1'b0; st <= 2'd0; end

            if (calc && hfill == 5'd21) begin
                if (target > st) begin
                    dn_cnt <= 6'd0;
                    if (up_cnt >= UP_N - 1) begin st <= target; up_cnt <= 6'd0; end
                    else up_cnt <= up_cnt + 6'd1;
                end else if (target < st) begin
                    up_cnt <= 6'd0;
                    if (dn_cnt >= DOWN_N - 1) begin st <= st - 2'd1; dn_cnt <= 6'd0; end
                    else dn_cnt <= dn_cnt + 6'd1;
                end else begin
                    up_cnt <= 6'd0; dn_cnt <= 6'd0;
                end
            end
        end
    end

    // ---------------- time to limit (sequential divide, once per tick) ----------------
    reg [15:0] dnum, dquo;
    reg [16:0] drem;
    reg [4:0]  dstep;
    reg        dbusy, drising, datlim;
    wire [16:0] dtry = {drem[15:0], dnum[15]};
    reg [15:0] dden;
    always @(posedge clk) begin
        if (rst) begin
            dbusy <= 1'b0; tte_s <= 8'd0; tte_valid <= 1'b0;
        end else if (calc && !dbusy) begin
            datlim  <= (v_cv >= VMAX_CV);
            drising <= rising;
            dnum    <= (v_cv >= VMAX_CV) ? 16'd0 : (VMAX_CV - v_cv);
            dden    <= rising ? rate_cvps : 16'd1;
            drem    <= 17'd0; dquo <= 16'd0; dstep <= 5'd0; dbusy <= 1'b1;
        end else if (dbusy) begin
            dnum <= dnum << 1;
            if (dtry >= {1'b0, dden}) begin drem <= dtry - {1'b0, dden}; dquo <= {dquo[14:0], 1'b1}; end
            else begin drem <= dtry; dquo <= {dquo[14:0], 1'b0}; end
            if (dstep == 5'd15) begin
                dbusy     <= 1'b0;
                tte_valid <= drising | datlim;
            end
            dstep <= dstep + 5'd1;
        end else if (!dbusy && dstep == 5'd16) begin
            tte_s <= datlim ? 8'd0 : ((dquo > 16'd99) ? 8'd99 : dquo[7:0]);
            dstep <= 5'd0;
        end
    end
endmodule
