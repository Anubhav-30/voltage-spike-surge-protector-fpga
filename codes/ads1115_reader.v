// ads1115_reader.v - reads ADS1115 A0 (voltage) and A1 (current) alternately, forever.
// Single-shot mode, PGA +/-4.096 V (125 uV/count), 860 SPS, address 0x48 (ADDR -> GND).
module ads1115_reader #(
    parameter CLK_HZ = 27000000,
    parameter I2C_HZ = 100000
)(
    input  wire        clk,
    input  wire        rst,
    output wire        scl_rel,      // 1 = release SCL
    output wire        sda_rel,      // 1 = release SDA
    input  wire        sda_in,
    output reg  [15:0] raw0,         // A0 counts (0..32767)
    output reg  [15:0] raw1,         // A1 counts
    output reg         new0,         // 1-clk pulse: raw0 updated
    output reg         new1,
    output reg         ok            // ADS1115 answering
);
    localparam integer WAIT_CONV = CLK_HZ / 500;          // 2 ms
    localparam OP_START = 3'd0, OP_WR = 3'd1, OP_RDA = 3'd2, OP_RDN = 3'd3, OP_STOP = 3'd4;

    reg        go;
    reg  [2:0] op;
    reg  [7:0] din;
    wire       busy, done, nack;
    wire [7:0] dout;
    i2c_master #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) u_i2c (
        .clk(clk), .rst(rst), .go(go), .op(op), .din(din), .busy(busy), .done(done),
        .dout(dout), .nack(nack), .scl_rel(scl_rel), .sda_rel(sda_rel), .sda_in(sda_in));

    reg [4:0]  pc;
    reg        ch, err, waiting;
    reg [7:0]  msb;
    reg [31:0] wcnt;

    // program: config write, wait, pointer write, 2-byte read
    always @(*) begin
        op = OP_START; din = 8'h00;
        case (pc)
            5'd0, 5'd7, 5'd11: op = OP_START;
            5'd1, 5'd8:        begin op = OP_WR; din = 8'h90; end      // addr 0x48, write
            5'd2:              begin op = OP_WR; din = 8'h01; end      // config register
            5'd3:              begin op = OP_WR; din = ch ? 8'hD3 : 8'hC3; end // OS, MUX A1/A0, PGA 4.096, single
            5'd4:              begin op = OP_WR; din = 8'hE3; end      // 860 SPS, comparator off
            5'd9:              begin op = OP_WR; din = 8'h00; end      // conversion register
            5'd12:             begin op = OP_WR; din = 8'h91; end      // addr 0x48, read
            5'd13:             op = OP_RDA;
            5'd14:             op = OP_RDN;
            default:           op = OP_STOP;                           // 5, 10, 15
        endcase
    end

    always @(posedge clk) begin
        go <= 1'b0; new0 <= 1'b0; new1 <= 1'b0;
        if (rst) begin
            pc <= 5'd0; ch <= 1'b0; err <= 1'b0; waiting <= 1'b0; ok <= 1'b0;
            raw0 <= 16'd0; raw1 <= 16'd0; wcnt <= 32'd0;
        end else if (pc == 5'd6) begin                 // wait for the conversion
            if (wcnt == WAIT_CONV - 1) begin wcnt <= 32'd0; pc <= 5'd7; end
            else wcnt <= wcnt + 32'd1;
        end else if (pc == 5'd16) begin                // publish result
            if (!err) begin
                if (ch) begin raw1 <= {msb[7] ? 8'd0 : msb, msb[7] ? 8'd0 : dout}; new1 <= 1'b1; end
                else    begin raw0 <= {msb[7] ? 8'd0 : msb, msb[7] ? 8'd0 : dout}; new0 <= 1'b1; end
            end
            ok  <= !err;
            err <= 1'b0;
            ch  <= ~ch;
            pc  <= 5'd0;
        end else if (!waiting) begin
            if (!busy && !go) begin go <= 1'b1; waiting <= 1'b1; end
        end else if (done) begin
            waiting <= 1'b0;
            if (op == OP_WR && nack) err <= 1'b1;
            if (pc == 5'd13) msb <= dout;
            pc <= pc + 5'd1;
        end
    end
endmodule
