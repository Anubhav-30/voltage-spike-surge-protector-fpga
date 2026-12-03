// uart_tx.v - 8N1 transmitter. Pulse 'go' while !busy.
module uart_tx #(
    parameter CLK_HZ = 27000000,
    parameter BAUD   = 115200
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       go,
    input  wire [7:0] data,
    output reg        busy,
    output reg        tx
);
    localparam integer DIV = CLK_HZ / BAUD;
    reg [15:0] cnt;
    reg [3:0]  bitn;
    reg [9:0]  sh;
    always @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; tx <= 1'b1;
        end else if (!busy) begin
            tx <= 1'b1;
            if (go) begin
                sh <= {1'b1, data, 1'b0};      // stop, data (LSB first), start
                busy <= 1'b1; cnt <= 16'd0; bitn <= 4'd0;
            end
        end else begin
            tx <= sh[0];
            if (cnt == DIV - 1) begin
                cnt <= 16'd0;
                sh  <= {1'b1, sh[9:1]};
                if (bitn == 4'd9) busy <= 1'b0;
                else              bitn <= bitn + 4'd1;
            end else
                cnt <= cnt + 16'd1;
        end
    end
endmodule
