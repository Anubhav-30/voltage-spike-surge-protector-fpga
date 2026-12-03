// hdmi_dashboard.v  -  Tang Nano 9K (GW1NR-LV9QN88PC6/I5) HDMI dashboard, 640x480 @ 60 Hz
//
// Drop this into your project and instantiate it from your top module.
// Everything on the 27 MHz side is sampled SNAP_HZ times per second, so it never
// slows down or interferes with your protection / trip logic.
//
//   27 MHz --rPLL--> 126 MHz (TMDS bit clock, 5x DDR) --CLKDIV/5--> 25.2 MHz pixel clock
//
// Files: hdmi_dashboard.v dash_snapshot.v dash_render.v bin2bcd.v font_rom.v tmds_encoder.v
module hdmi_dashboard #(
    parameter SYS_CLK_HZ = 27000000,  // frequency of clk_27m
    parameter SNAP_HZ = 10,        // graph samples per second (256 samples on screen)
    parameter V_FS_CV = 2500,      // voltage graph full scale in centivolts (25.00 V)
    parameter I_FS_MA = 5000       // current graph full scale in mA (5.000 A)
)(
    input  wire               clk_27m,
    input  wire               rst_n,
    // ---- from your monitoring design (27 MHz domain) ----
    input  wire [15:0]        v_cv,          // voltage, centivolts   (1234 = 12.34 V)
    input  wire [15:0]        i_ma,          // current, milliamps     (1234 = 1.234 A)
    input  wire signed [15:0] rate_cvps,     // dV/dt, centivolts/second (40 = 0.40 V/s)
    input  wire [15:0]        vmax_cv,       // trip limit, centivolts
    input  wire [1:0]         state,         // 0 GREEN 1 YELLOW 2 PRE-RED 3 RED
    input  wire               trip_latched,
    input  wire               ads_ok,
    input  wire               sms_sent,
    input  wire               call_placed,
    // ---- HDMI connector ----
    output wire               tmds_clk_p,
    output wire               tmds_clk_n,
    output wire [2:0]         tmds_d_p,
    output wire [2:0]         tmds_d_n
);
    // ------------------------------------------------------------ clocks
    wire clk_ser, clk_pix, pll_lock;

    rPLL #(
        .FCLKIN("27"),
        .DYN_IDIV_SEL("false"), .IDIV_SEL(2),     // 27 / 3  = 9 MHz
        .DYN_FBDIV_SEL("false"), .FBDIV_SEL(13),  // 9 * 14  = 126 MHz
        .DYN_ODIV_SEL("false"), .ODIV_SEL(4),     // VCO = 504 MHz
        .PSDA_SEL("0000"), .DYN_DA_EN("true"), .DUTYDA_SEL("1000"),
        .CLKOUT_FT_DIR(1'b1), .CLKOUTP_FT_DIR(1'b1),
        .CLKOUT_DLY_STEP(0), .CLKOUTP_DLY_STEP(0),
        .CLKFB_SEL("internal"),
        .CLKOUT_BYPASS("false"), .CLKOUTP_BYPASS("false"), .CLKOUTD_BYPASS("false"),
        .DYN_SDIV_SEL(2), .CLKOUTD_SRC("CLKOUT"), .CLKOUTD3_SRC("CLKOUT"),
        .DEVICE("GW1NR-9C")
    ) u_pll (
        .CLKOUT(clk_ser), .LOCK(pll_lock), .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(),
        .RESET(1'b0), .RESET_P(1'b0), .CLKIN(clk_27m), .CLKFB(1'b0),
        .FBDSEL(6'b0), .IDSEL(6'b0), .ODSEL(6'b0),
        .PSDA(4'b0), .DUTYDA(4'b0), .FDLY(4'b0)
    );

    CLKDIV #(.DIV_MODE("5"), .GSREN("false")) u_clkdiv (
        .CLKOUT(clk_pix), .HCLKIN(clk_ser), .RESETN(pll_lock), .CALIB(1'b0)
    );

    // pixel-domain reset: held until PLL lock, released synchronously
    reg [3:0] prst_sr = 4'hF;
    always @(posedge clk_pix or negedge pll_lock)
        if (!pll_lock) prst_sr <= 4'hF;
        else           prst_sr <= {prst_sr[2:0], 1'b0};
    wire prst = prst_sr[3];

    // ------------------------------------------------------------ 27 MHz side
    wire [15:0] v_bcd, i_bcd, lim_bcd;
    wire [11:0] r_bcd;
    wire [7:0]  t_bcd;
    wire [6:0]  hv, hi, hlim;
    wire [1:0]  o_state;
    wire        r_neg, t_valid, o_trip, o_ads, o_sms, o_call, tgl;

    dash_snapshot #(.SYS_CLK_HZ(SYS_CLK_HZ), .SNAP_HZ(SNAP_HZ),
                    .V_FS_CV(V_FS_CV), .I_FS_MA(I_FS_MA)) u_snap (
        .clk(clk_27m), .rst_n(rst_n),
        .v_cv(v_cv), .i_ma(i_ma), .rate_cvps(rate_cvps), .vmax_cv(vmax_cv),
        .state(state), .trip_latched(trip_latched), .ads_ok(ads_ok),
        .sms_sent(sms_sent), .call_placed(call_placed),
        .o_v_bcd(v_bcd), .o_i_bcd(i_bcd), .o_lim_bcd(lim_bcd), .o_r_bcd(r_bcd), .o_r_neg(r_neg),
        .o_t_bcd(t_bcd), .o_t_valid(t_valid), .o_hv(hv), .o_hi(hi), .o_hlim(hlim),
        .o_state(o_state), .o_trip(o_trip), .o_ads(o_ads), .o_sms(o_sms), .o_call(o_call),
        .o_toggle(tgl)
    );

    // ------------------------------------------------------------ pixel side
    wire [7:0] R, G, B;
    wire       DE, HS, VS;
    dash_render #(.SNAP_HZ(SNAP_HZ), .V_FS_CV(V_FS_CV), .I_FS_MA(I_FS_MA)) u_render (
        .pclk(clk_pix), .rst(prst),
        .b_v_bcd(v_bcd), .b_i_bcd(i_bcd), .b_lim_bcd(lim_bcd), .b_r_bcd(r_bcd), .b_r_neg(r_neg),
        .b_t_bcd(t_bcd), .b_t_valid(t_valid), .b_hv(hv), .b_hi(hi), .b_hlim(hlim),
        .b_state(o_state), .b_trip(o_trip), .b_ads(o_ads), .b_sms(o_sms), .b_call(o_call),
        .b_toggle(tgl),
        .r(R), .g(G), .b(B), .de(DE), .hs(HS), .vs(VS)
    );

    // ------------------------------------------------------------ TMDS encode + serialise
    wire [29:0] tm;   // {red, green, blue} 10-bit TMDS words
    tmds_encoder u_enc_b (.clk(clk_pix), .rst(prst), .d(B), .c({VS, HS}), .de(DE), .q(tm[9:0]));
    tmds_encoder u_enc_g (.clk(clk_pix), .rst(prst), .d(G), .c(2'b00),    .de(DE), .q(tm[19:10]));
    tmds_encoder u_enc_r (.clk(clk_pix), .rst(prst), .d(R), .c(2'b00),    .de(DE), .q(tm[29:20]));

    wire [2:0] ser_d;
    wire       ser_clk;
    genvar ch;
    generate
        for (ch = 0; ch < 3; ch = ch + 1) begin : g_ser
            OSER10 #(.GSREN("false"), .LSREN("true")) u_oser (
                .Q(ser_d[ch]),
                .D0(tm[ch*10+0]), .D1(tm[ch*10+1]), .D2(tm[ch*10+2]), .D3(tm[ch*10+3]), .D4(tm[ch*10+4]),
                .D5(tm[ch*10+5]), .D6(tm[ch*10+6]), .D7(tm[ch*10+7]), .D8(tm[ch*10+8]), .D9(tm[ch*10+9]),
                .PCLK(clk_pix), .FCLK(clk_ser), .RESET(prst)
            );
            ELVDS_OBUF u_obuf (.I(ser_d[ch]), .O(tmds_d_p[ch]), .OB(tmds_d_n[ch]));
        end
    endgenerate

    // TMDS clock lane = pixel clock (5 ones, 5 zeros)
    OSER10 #(.GSREN("false"), .LSREN("true")) u_oser_clk (
        .Q(ser_clk),
        .D0(1'b1), .D1(1'b1), .D2(1'b1), .D3(1'b1), .D4(1'b1),
        .D5(1'b0), .D6(1'b0), .D7(1'b0), .D8(1'b0), .D9(1'b0),
        .PCLK(clk_pix), .FCLK(clk_ser), .RESET(prst)
    );
    ELVDS_OBUF u_obuf_clk (.I(ser_clk), .O(tmds_clk_p), .OB(tmds_clk_n));
endmodule
