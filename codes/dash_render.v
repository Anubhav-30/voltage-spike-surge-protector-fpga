// dash_render.v  -  640x480@60 dashboard pixel generator (pixel clock domain, ~25.2 MHz)
//
//  y   0- 63  status banner (colour = state, text 4x)      GREEN / YELLOW / PRE-RED / RED
//  y  72-159  4 text lines (2x): voltage+current, rise rate+limit, time-to-limit, alerts
//  y 168-312  voltage graph (last 256 snapshots) with dashed red limit line
//  y 320-464  current graph
//
// Output (r,g,b,de,hs,vs) has 3 clocks latency, all signals aligned.
module dash_render #(
    parameter SNAP_HZ = 10,
    parameter V_FS_CV = 2500,
    parameter I_FS_MA = 5000
)(
    input  wire        pclk,
    input  wire        rst,
    // snapshot bus (from dash_snapshot, other clock domain, stable between toggles)
    input  wire [15:0] b_v_bcd,
    input  wire [15:0] b_i_bcd,
    input  wire [15:0] b_lim_bcd,
    input  wire [11:0] b_r_bcd,
    input  wire        b_r_neg,
    input  wire [7:0]  b_t_bcd,
    input  wire        b_t_valid,
    input  wire [6:0]  b_hv,
    input  wire [6:0]  b_hi,
    input  wire [6:0]  b_hlim,
    input  wire [1:0]  b_state,
    input  wire        b_trip,
    input  wire        b_ads,
    input  wire        b_sms,
    input  wire        b_call,
    input  wire        b_toggle,
    // video out
    output reg  [7:0]  r,
    output reg  [7:0]  g,
    output reg  [7:0]  b,
    output reg         de,
    output reg         hs,
    output reg         vs
);
    // ------------------------------------------------------------------ colours
    localparam [23:0] C_BG     = 24'h0B0F14, C_LABEL  = 24'h8A949E, C_VALUE  = 24'hF2F5F8,
                      C_GREEN  = 24'h12A150, C_YELLOW = 24'hF4B400, C_ORANGE = 24'hFF6D00,
                      C_RED    = 24'hD32F2F, C_DKRED  = 24'h5A0E0E, C_DARK   = 24'h101010,
                      C_GRID   = 24'h1C252E, C_BORDER = 24'h3A4652, C_LIMIT  = 24'hFF5252,
                      C_VLINE  = 24'h29B6F6, C_VFILL  = 24'h0C3448, C_ILINE  = 24'hFFCA28,
                      C_IFILL  = 24'h3D3108, C_DIM    = 24'h4A535C;

    // ------------------------------------------------------------------ static label digits
    localparam integer WIN_D10 = 2560 / SNAP_HZ;          // graph window, tenths of a second
    localparam [7:0] VF3 = 8'd48 + (V_FS_CV / 1000) % 10, VF2 = 8'd48 + (V_FS_CV / 100) % 10,
                     VF1 = 8'd48 + (V_FS_CV / 10) % 10,   VF0 = 8'd48 + V_FS_CV % 10,
                     IF3 = 8'd48 + (I_FS_MA / 1000) % 10, IF2 = 8'd48 + (I_FS_MA / 100) % 10,
                     IF1 = 8'd48 + (I_FS_MA / 10) % 10,   IF0 = 8'd48 + I_FS_MA % 10,
                     W2  = 8'd48 + (WIN_D10 / 100) % 10,  W1  = 8'd48 + (WIN_D10 / 10) % 10,
                     W0  = 8'd48 + WIN_D10 % 10;

    //                     0         1         2         3
    //                     0123456789012345678901234567890123456789
    localparam [319:0] L0 = "VOLTAGE  00.00 V      CURRENT  0.000 A  ";
    localparam [319:0] L1 = "RISE    +0.00 V/S     LIMIT    00.00 V  ";
    localparam [319:0] L2 = "TIME TO LIMIT  00 S                     ";
    localparam [319:0] L2N= "TIME TO LIMIT  --   (NOT RISING)        ";
    localparam [319:0] L3 = "ADC OK    SMS ----  CALL ----  TRIP NO  ";
    //                     0         1         2         3         4         5         6
    //                     0123456789012345678901234567890123456789012345678901234567890123
    localparam [511:0] G1 = "VOLTAGE (V)   FULL SCALE 00.00 V   - - LIMIT     LAST 00.0 S    ";
    localparam [511:0] G2 = "CURRENT (A)   FULL SCALE 0.000 A                                ";

    function [7:0] dig;
        input [3:0] d;
        dig = 8'd48 + {4'd0, d};
    endfunction

    // ------------------------------------------------------------------ CDC: snapshot receive
    reg [2:0] tg;
    always @(posedge pclk) tg <= {tg[1:0], b_toggle};
    wire new_snap = tg[2] ^ tg[1];

    reg [15:0] v_bcd, i_bcd, lim_bcd;
    reg [11:0] r_bcd;
    reg        r_neg, t_valid, trip, ads, sms, call;
    reg [7:0]  t_bcd;
    reg [6:0]  hlim;
    reg [1:0]  st;
    reg [7:0]  wr_ptr;

    always @(posedge pclk) begin
        if (rst) begin
            wr_ptr <= 8'd0;
            v_bcd <= 16'd0; i_bcd <= 16'd0; lim_bcd <= 16'd0; r_bcd <= 12'd0; r_neg <= 1'b0;
            t_bcd <= 8'd0; t_valid <= 1'b0; hlim <= 7'd0; st <= 2'd0;
            trip <= 1'b0; ads <= 1'b0; sms <= 1'b0; call <= 1'b0;
        end else if (new_snap) begin
            v_bcd <= b_v_bcd; i_bcd <= b_i_bcd; lim_bcd <= b_lim_bcd; r_bcd <= b_r_bcd;
            r_neg <= b_r_neg; t_bcd <= b_t_bcd; t_valid <= b_t_valid; hlim <= b_hlim;
            st <= b_state; trip <= b_trip; ads <= b_ads; sms <= b_sms; call <= b_call;
            wr_ptr <= wr_ptr + 8'd1;
        end
    end

    // graph sample memories (inferred block RAM), written at wr_ptr, oldest sample = wr_ptr
    reg [6:0] ramv [0:255];
    reg [6:0] rami [0:255];
    integer n;
    initial for (n = 0; n < 256; n = n + 1) begin ramv[n] = 7'd0; rami[n] = 7'd0; end
    always @(posedge pclk)
        if (new_snap) begin
            ramv[wr_ptr] <= b_hv;
            rami[wr_ptr] <= b_hi;
        end

    // ------------------------------------------------------------------ video timing
    reg [9:0] hx, vy;
    reg [5:0] frame;
    always @(posedge pclk) begin
        if (rst) begin
            hx <= 10'd0; vy <= 10'd0; frame <= 6'd0;
        end else if (hx == 10'd799) begin
            hx <= 10'd0;
            if (vy == 10'd524) begin vy <= 10'd0; frame <= frame + 6'd1; end
            else vy <= vy + 10'd1;
        end else
            hx <= hx + 10'd1;
    end
    wire de0 = (hx < 10'd640) && (vy < 10'd480);
    wire hs0 = ~((hx >= 10'd656) && (hx < 10'd752));   // negative sync
    wire vs0 = ~((vy >= 10'd490) && (vy < 10'd492));

    // ------------------------------------------------------------------ stage 1: what is here?
    wire [1:0] dstate = trip ? 2'd3 : st;
    reg [23:0] state_col;
    always @(*) case (dstate)
        2'd0: state_col = C_GREEN;
        2'd1: state_col = C_YELLOW;
        2'd2: state_col = C_ORANGE;
        default: state_col = frame[5] ? C_DKRED : C_RED;    // blink when tripped
    endcase

    // banner text
    reg [143:0] bstr;  reg [4:0] blen;
    always @(*) case (dstate)
        2'd0: begin bstr = "NORMAL            "; blen = 5'd6;  end
        2'd1: begin bstr = "RISE PREDICTED    "; blen = 5'd14; end
        2'd2: begin bstr = "PRE-RED LIMIT NEAR"; blen = 5'd18; end
        default: begin bstr = "TRIPPED - RESET   "; blen = 5'd15; end
    endcase
    wire [9:0] bx0  = 10'd320 - {blen, 4'd0};       // centred: 320 - len*16
    wire [9:0] brel = hx - bx0;
    wire [4:0] bcol = brel[9:5];
    wire       b_on = (vy >= 10'd16) && (vy < 10'd48) && (hx >= bx0) && (bcol < blen);

    // 2x text lines at y = 72, 96, 120, 144 (16 px tall each)
    wire [1:0] tln  = (vy < 10'd96) ? 2'd0 : (vy < 10'd120) ? 2'd1 : (vy < 10'd144) ? 2'd2 : 2'd3;
    wire [9:0] tbase= (vy < 10'd96) ? 10'd72 : (vy < 10'd120) ? 10'd96 : (vy < 10'd144) ? 10'd120 : 10'd144;
    wire [9:0] tsub = vy - tbase;
    wire [9:0] tx   = hx - 10'd8;                       // 8 px left margin
    wire       t_on = (vy >= 10'd72) && (vy < 10'd160) && (tsub < 10'd16) && (hx >= 10'd8);
    wire [5:0] tcol = tx[9:4];                          // 0..39

    // 1x graph labels at y = 168 and y = 320, starting at x = 64
    wire       l1_on = (vy[9:3] == 7'd21) || (vy[9:3] == 7'd40);
    wire [6:0] lcol  = hx[9:3] - 7'd8;                  // 0..63
    wire       l_on  = l1_on && (hx >= 10'd64) && (hx < 10'd576);

    // character + colour for 2x lines
    reg [7:0]  tch;  reg [23:0] tc;
    always @(*) begin
        tch = " "; tc = C_LABEL;
        case (tln)
        2'd0: begin
            tch = L0[(39 - tcol) * 8 +: 8];
            case (tcol)
                6'd9 : begin tch = (v_bcd[15:12] == 4'd0) ? " " : dig(v_bcd[15:12]); tc = C_VALUE; end
                6'd10: begin tch = dig(v_bcd[11:8]); tc = C_VALUE; end
                6'd11: tc = C_VALUE;
                6'd12: begin tch = dig(v_bcd[7:4]);  tc = C_VALUE; end
                6'd13: begin tch = dig(v_bcd[3:0]);  tc = C_VALUE; end
                6'd31: begin tch = dig(i_bcd[15:12]); tc = C_VALUE; end
                6'd32: tc = C_VALUE;
                6'd33: begin tch = dig(i_bcd[11:8]); tc = C_VALUE; end
                6'd34: begin tch = dig(i_bcd[7:4]);  tc = C_VALUE; end
                6'd35: begin tch = dig(i_bcd[3:0]);  tc = C_VALUE; end
                default: ;
            endcase
        end
        2'd1: begin
            tch = L1[(39 - tcol) * 8 +: 8];
            case (tcol)
                6'd8 : begin tch = r_neg ? "-" : "+"; tc = C_VALUE; end
                6'd9 : begin tch = dig(r_bcd[11:8]); tc = C_VALUE; end
                6'd10: tc = C_VALUE;
                6'd11: begin tch = dig(r_bcd[7:4]);  tc = C_VALUE; end
                6'd12: begin tch = dig(r_bcd[3:0]);  tc = C_VALUE; end
                6'd31: begin tch = (lim_bcd[15:12] == 4'd0) ? " " : dig(lim_bcd[15:12]); tc = C_LIMIT; end
                6'd32: begin tch = dig(lim_bcd[11:8]); tc = C_LIMIT; end
                6'd33: tc = C_LIMIT;
                6'd34: begin tch = dig(lim_bcd[7:4]);  tc = C_LIMIT; end
                6'd35: begin tch = dig(lim_bcd[3:0]);  tc = C_LIMIT; end
                default: ;
            endcase
        end
        2'd2: begin
            if (t_valid) begin
                tch = L2[(39 - tcol) * 8 +: 8];
                if (tcol >= 6'd15 && tcol <= 6'd18) tc = state_col;
                if (tcol == 6'd15) tch = dig(t_bcd[7:4]);
                if (tcol == 6'd16) tch = dig(t_bcd[3:0]);
            end else begin
                tch = L2N[(39 - tcol) * 8 +: 8];
                if (tcol >= 6'd15) tc = C_DIM;
            end
        end
        default: begin
            tch = L3[(39 - tcol) * 8 +: 8];
            if (tcol >= 6'd4 && tcol <= 6'd7) begin             // ADC OK / FAIL
                tc = ads ? C_GREEN : C_RED;
                if (!ads) case (tcol)
                    6'd4: tch = "F"; 6'd5: tch = "A"; 6'd6: tch = "I"; default: tch = "L";
                endcase
            end
            if (tcol >= 6'd14 && tcol <= 6'd17) begin           // SMS SENT / ----
                tc = sms ? C_YELLOW : C_DIM;
                if (sms) case (tcol)
                    6'd14: tch = "S"; 6'd15: tch = "E"; 6'd16: tch = "N"; default: tch = "T";
                endcase
            end
            if (tcol >= 6'd25 && tcol <= 6'd28) begin           // CALL DONE / ----
                tc = call ? C_YELLOW : C_DIM;
                if (call) case (tcol)
                    6'd25: tch = "D"; 6'd26: tch = "O"; 6'd27: tch = "N"; default: tch = "E";
                endcase
            end
            if (tcol >= 6'd36 && tcol <= 6'd38) begin           // TRIP YES / NO
                tc = trip ? C_RED : C_GREEN;
                if (trip) case (tcol)
                    6'd36: tch = "Y"; 6'd37: tch = "E"; default: tch = "S";
                endcase
            end
        end
        endcase
    end

    // character for 1x labels
    reg [7:0] lch;
    always @(*) begin
        if (vy[9:3] == 7'd21) begin
            lch = G1[(63 - lcol) * 8 +: 8];
            case (lcol)
                7'd25: lch = (VF3 == 8'd48) ? " " : VF3;
                7'd26: lch = VF2; 7'd28: lch = VF1; 7'd29: lch = VF0;
                7'd54: lch = (W2 == 8'd48) ? " " : W2;
                7'd55: lch = W1; 7'd57: lch = W0;
                default: ;
            endcase
        end else begin
            lch = G2[(63 - lcol) * 8 +: 8];
            case (lcol)
                7'd25: lch = IF3; 7'd27: lch = IF2; 7'd28: lch = IF1; 7'd29: lch = IF0;
                default: ;
            endcase
        end
    end
    wire [23:0] lc = (vy[9:3] == 7'd21 && lcol >= 7'd35 && lcol <= 7'd43) ? C_LIMIT : C_LABEL;

    // graphs: plot area x 64..575, voltage y 184..311, current y 336..463, 1 px border
    wire gx_in  = (hx >= 10'd63) && (hx <= 10'd576);
    wire g1_in  = gx_in && (vy >= 10'd183) && (vy <= 10'd312);
    wire g2_in  = gx_in && (vy >= 10'd335) && (vy <= 10'd464);
    wire g_brd  = (hx == 10'd63) || (hx == 10'd576) || (vy == 10'd183) || (vy == 10'd312) ||
                  (vy == 10'd335) || (vy == 10'd464);
    wire [9:0] gx   = hx - 10'd64;
    wire [9:0] gh1  = 10'd311 - vy;
    wire [9:0] gh2  = 10'd463 - vy;
    wire [7:0] raddr = wr_ptr + gx[8:1];

    // graph RAM read (registered -> aligned with stage-1 registers)
    reg [6:0] qv, qi;
    always @(posedge pclk) begin
        qv <= ramv[raddr];
        qi <= rami[raddr];
    end

    // stage-1 registers
    reg        s1_de, s1_hs, s1_vs, s1_ton, s1_brd, s1_grid, s1_lim, s1_first;
    reg [1:0]  s1_gsel;
    reg [6:0]  s1_gh, s1_ch;
    reg [2:0]  s1_frow, s1_fcol;
    reg [23:0] s1_tc, s1_bg;
    always @(posedge pclk) begin
        s1_de <= de0; s1_hs <= hs0; s1_vs <= vs0;
        s1_ton <= 1'b0; s1_ch <= 7'd32; s1_frow <= 3'd0; s1_fcol <= 3'd0; s1_tc <= C_VALUE;
        s1_bg  <= (vy < 10'd64) ? state_col : C_BG;
        if (b_on) begin
            s1_ton  <= 1'b1;
            s1_ch   <= bstr[(17 - bcol) * 8 +: 7];
            s1_frow <= ty_banner_row(vy);
            s1_fcol <= brel[4:2];
            s1_tc   <= (dstate == 2'd3) ? C_VALUE : C_DARK;
        end else if (t_on) begin
            s1_ton  <= 1'b1;
            s1_ch   <= tch[6:0];
            s1_frow <= tsub[3:1];
            s1_fcol <= tx[3:1];
            s1_tc   <= tc;
        end else if (l_on) begin
            s1_ton  <= 1'b1;
            s1_ch   <= lch[6:0];
            s1_frow <= vy[2:0];
            s1_fcol <= hx[2:0];
            s1_tc   <= lc;
        end
        s1_gsel  <= g1_in ? 2'd1 : (g2_in ? 2'd2 : 2'd0);
        s1_brd   <= g_brd;
        s1_gh    <= g1_in ? gh1[6:0] : gh2[6:0];
        s1_grid  <= (g1_in ? (gh1[4:0] == 5'd0) : (gh2[4:0] == 5'd0)) || (gx[5:0] == 6'd0);
        s1_lim   <= g1_in && (gh1[6:0] == hlim) && (gx[3] == 1'b0);
        s1_first <= (gx[9:1] == 9'd0);
    end

    function [2:0] ty_banner_row;     // banner text rows 16..47, 4x scale
        input [9:0] y;
        reg   [9:0] t;
        begin
            t = y - 10'd16;
            ty_banner_row = t[4:2];
        end
    endfunction

    // ------------------------------------------------------------------ stage 2: font + samples
    wire [7:0] font_q;
    font_rom u_font (.clk(pclk), .ch(s1_ch), .row(s1_frow), .q(font_q));

    reg        s2_de, s2_hs, s2_vs, s2_ton, s2_brd, s2_grid, s2_lim, s2_first;
    reg [1:0]  s2_gsel;
    reg [6:0]  s2_gh, cv, ci, pv, pi;
    reg [2:0]  s2_fcol;
    reg [23:0] s2_tc, s2_bg;
    always @(posedge pclk) begin
        s2_de <= s1_de; s2_hs <= s1_hs; s2_vs <= s1_vs; s2_ton <= s1_ton; s2_brd <= s1_brd;
        s2_grid <= s1_grid; s2_lim <= s1_lim; s2_first <= s1_first; s2_gsel <= s1_gsel;
        s2_gh <= s1_gh; s2_fcol <= s1_fcol; s2_tc <= s1_tc; s2_bg <= s1_bg;
        cv <= qv;  pv <= cv;     // current sample and the previous one (for joining the line)
        ci <= qi;  pi <= ci;
    end

    // ------------------------------------------------------------------ stage 3: colour
    wire [6:0] cur  = (s2_gsel == 2'd1) ? cv : ci;
    wire [6:0] prv0 = (s2_gsel == 2'd1) ? pv : pi;
    wire [6:0] prv  = s2_first ? cur : prv0;
    wire [6:0] lo   = (cur < prv) ? cur : prv;
    wire [6:0] hi   = (cur < prv) ? prv : cur;
    wire on_line    = ({1'b0, s2_gh} + 8'd1 >= {1'b0, lo}) && ({1'b0, s2_gh} <= {1'b0, hi} + 8'd1);
    wire txt_px     = s2_ton && font_q[3'd7 - s2_fcol];

    reg [23:0] px;
    always @(*) begin
        if (txt_px)                 px = s2_tc;
        else if (s2_gsel != 2'd0) begin
            if (s2_brd)             px = C_BORDER;
            else if (on_line)       px = (s2_gsel == 2'd1) ? C_VLINE : C_ILINE;
            else if (s2_lim)        px = C_LIMIT;
            else if (s2_gh < cur)   px = (s2_gsel == 2'd1) ? C_VFILL : C_IFILL;
            else if (s2_grid)       px = C_GRID;
            else                    px = C_BG;
        end else                    px = s2_bg;
    end

    always @(posedge pclk) begin
        de <= s2_de; hs <= s2_hs; vs <= s2_vs;
        {r, g, b} <= s2_de ? px : 24'h000000;
    end
endmodule
