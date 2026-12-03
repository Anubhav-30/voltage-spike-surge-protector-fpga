// bin2bcd.v - sequential double-dabble, 16-bit binary -> 5 BCD digits
// Pulse 'start'; result valid 17 clocks later (hold 'bin' stable meanwhile is NOT needed,
// it is captured on start).
module bin2bcd (
    input  wire        clk,
    input  wire        start,
    input  wire [15:0] bin,
    output wire [19:0] bcd       // {d4,d3,d2,d1,d0}
);
    reg [35:0] sh;               // [35:16] bcd, [15:0] binary
    reg [4:0]  cnt;

    // add 3 to every BCD digit that is >= 5
    function [19:0] adj;
        input [19:0] b;
        integer i;
        begin
            for (i = 0; i < 5; i = i + 1)
                adj[i*4 +: 4] = (b[i*4 +: 4] >= 4'd5) ? (b[i*4 +: 4] + 4'd3) : b[i*4 +: 4];
        end
    endfunction

    always @(posedge clk) begin
        if (start) begin
            sh  <= {20'd0, bin};
            cnt <= 5'd16;
        end else if (cnt != 5'd0) begin
            sh  <= {adj(sh[35:16]), sh[15:0]} << 1;
            cnt <= cnt - 5'd1;
        end
    end

    assign bcd = sh[35:16];
endmodule
