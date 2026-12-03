// i2c_master.v - byte-level I2C master (open drain, no clock stretching)
// op: 0 START, 1 WRITE din, 2 READ + ACK, 3 READ + NACK, 4 STOP
// Pulse 'go' while !busy; 'done' pulses when the op is finished.
module i2c_master #(
    parameter CLK_HZ = 27000000,
    parameter I2C_HZ = 100000
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       go,
    input  wire [2:0] op,
    input  wire [7:0] din,
    output reg        busy,
    output reg        done,
    output reg  [7:0] dout,
    output reg        nack,      // 1 = slave did not acknowledge the last WRITE
    output reg        scl_rel,   // 1 = release SCL (pulled up), 0 = drive low
    output reg        sda_rel,
    input  wire       sda_in
);
    localparam integer QDIV = (CLK_HZ / (I2C_HZ * 4)) < 1 ? 1 : (CLK_HZ / (I2C_HZ * 4));
    localparam OP_START = 3'd0, OP_WR = 3'd1, OP_RDA = 3'd2, OP_RDN = 3'd3, OP_STOP = 3'd4;

    reg [15:0] qcnt;
    wire       q = (qcnt == QDIV - 1);
    reg [1:0]  ph;
    reg [3:0]  bitn;
    reg [2:0]  cop;
    reg [7:0]  sh;

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0; scl_rel <= 1'b1; sda_rel <= 1'b1; qcnt <= 16'd0;
            ph <= 2'd0; bitn <= 4'd0; nack <= 1'b0; dout <= 8'd0;
        end else if (!busy) begin
            qcnt <= 16'd0;
            if (go) begin
                busy <= 1'b1; cop <= op; sh <= din; ph <= 2'd0; bitn <= 4'd0;
            end
        end else begin
            qcnt <= q ? 16'd0 : qcnt + 16'd1;
            if (q) begin
                ph <= ph + 2'd1;
                case (cop)
                OP_START: case (ph)
                    2'd0: begin sda_rel <= 1'b1; scl_rel <= 1'b1; end
                    2'd1: sda_rel <= 1'b0;
                    2'd2: scl_rel <= 1'b0;
                    2'd3: begin busy <= 1'b0; done <= 1'b1; end
                endcase
                OP_STOP: case (ph)
                    2'd0: begin sda_rel <= 1'b0; scl_rel <= 1'b0; end
                    2'd1: scl_rel <= 1'b1;
                    2'd2: sda_rel <= 1'b1;
                    2'd3: begin busy <= 1'b0; done <= 1'b1; end
                endcase
                OP_WR: case (ph)
                    2'd0: begin scl_rel <= 1'b0; sda_rel <= (bitn == 4'd8) ? 1'b1 : sh[7]; end
                    2'd1: scl_rel <= 1'b1;
                    2'd2: if (bitn == 4'd8) nack <= sda_in;
                    2'd3: begin
                        scl_rel <= 1'b0;
                        if (bitn == 4'd8) begin busy <= 1'b0; done <= 1'b1; end
                        else begin sh <= {sh[6:0], 1'b0}; bitn <= bitn + 4'd1; end
                    end
                endcase
                default: case (ph)    // READ
                    2'd0: begin
                        scl_rel <= 1'b0;
                        sda_rel <= (bitn == 4'd8) ? (cop == OP_RDN) : 1'b1;
                    end
                    2'd1: scl_rel <= 1'b1;
                    2'd2: if (bitn != 4'd8) sh <= {sh[6:0], sda_in};
                    2'd3: begin
                        scl_rel <= 1'b0;
                        if (bitn == 4'd8) begin
                            sda_rel <= 1'b1; busy <= 1'b0; done <= 1'b1; dout <= sh;
                        end else bitn <= bitn + 4'd1;
                    end
                endcase
                endcase
            end
        end
    end
endmodule
