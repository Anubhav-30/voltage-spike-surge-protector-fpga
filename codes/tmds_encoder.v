// tmds_encoder.v - DVI/HDMI TMDS 8b/10b encoder (one channel)
// Registered output, 1 cycle latency. Output bit 0 is sent first.
module tmds_encoder (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] d,      // pixel byte
    input  wire [1:0] c,      // control bits {c1,c0} (sync on blue channel)
    input  wire       de,     // 1 = active video
    output reg  [9:0] q
);
    // ---- stage A: transition minimisation ----
    wire [3:0] n1d = d[0]+d[1]+d[2]+d[3]+d[4]+d[5]+d[6]+d[7];
    wire use_xnor = (n1d > 4'd4) || (n1d == 4'd4 && d[0] == 1'b0);

    wire [8:0] qm;
    assign qm[0] = d[0];
    genvar k;
    generate
        for (k = 1; k < 8; k = k + 1) begin : g_qm
            assign qm[k] = use_xnor ? ~(qm[k-1] ^ d[k]) : (qm[k-1] ^ d[k]);
        end
    endgenerate
    assign qm[8] = ~use_xnor;

    // ---- stage B: DC balancing ----
    wire [3:0] n1q = qm[0]+qm[1]+qm[2]+qm[3]+qm[4]+qm[5]+qm[6]+qm[7];
    wire [3:0] n0q = 4'd8 - n1q;
    wire signed [4:0] diff = $signed({1'b0, n1q}) - $signed({1'b0, n0q}); // n1 - n0

    reg signed [4:0] cnt;   // running disparity

    always @(posedge clk) begin
        if (rst) begin
            cnt <= 5'sd0;
            q   <= 10'b1101010100;
        end else if (!de) begin
            cnt <= 5'sd0;
            case (c)
                2'b00: q <= 10'b1101010100;
                2'b01: q <= 10'b0010101011;
                2'b10: q <= 10'b0101010100;
                default: q <= 10'b1010101011;
            endcase
        end else if (cnt == 5'sd0 || n1q == n0q) begin
            q[9]   <= ~qm[8];
            q[8]   <=  qm[8];
            q[7:0] <=  qm[8] ? qm[7:0] : ~qm[7:0];
            if (qm[8]) cnt <= cnt + diff;
            else       cnt <= cnt - diff;
        end else if ((cnt > 5'sd0 && n1q > n0q) || (cnt < 5'sd0 && n0q > n1q)) begin
            q[9]   <= 1'b1;
            q[8]   <= qm[8];
            q[7:0] <= ~qm[7:0];
            cnt    <= cnt + (qm[8] ? 5'sd2 : 5'sd0) - diff;
        end else begin
            q[9]   <= 1'b0;
            q[8]   <= qm[8];
            q[7:0] <= qm[7:0];
            cnt    <= cnt - (qm[8] ? 5'sd0 : 5'sd2) + diff;
        end
    end
endmodule
