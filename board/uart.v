// uart.v — 8N1 UART, CPB = clock cycles per bit.
module uart_rx #(parameter CPB = 76) (
    input  wire       clk, rst_n, rx,
    output reg        valid,
    output reg  [7:0] data
);
    reg rx1 = 1'b1, rx2 = 1'b1;
    always @(posedge clk) begin rx1 <= rx; rx2 <= rx1; end

    reg [1:0]  st;
    reg [15:0] cnt;
    reg [2:0]  bi;
    reg [7:0]  sh;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= 0; cnt <= 0; bi <= 0; sh <= 0; valid <= 0; data <= 0;
        end else begin
            valid <= 1'b0;
            case (st)
                2'd0: if (!rx2) begin cnt <= CPB / 2; st <= 2'd1; end          // start edge
                2'd1: if (cnt == 0) begin                                       // mid start bit
                          if (!rx2) begin cnt <= CPB - 1; bi <= 0; st <= 2'd2; end
                          else st <= 2'd0;                                      // glitch
                      end else cnt <= cnt - 1'b1;
                2'd2: if (cnt == 0) begin                                       // mid data bit
                          sh <= {rx2, sh[7:1]}; cnt <= CPB - 1;
                          if (bi == 3'd7) st <= 2'd3; else bi <= bi + 1'b1;
                      end else cnt <= cnt - 1'b1;
                2'd3: if (cnt == 0) begin data <= sh; valid <= 1'b1; st <= 2'd0; end  // mid stop bit
                      else cnt <= cnt - 1'b1;
            endcase
        end
    end
endmodule

module uart_tx #(parameter CPB = 76) (
    input  wire       clk, rst_n, start,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy
);
    reg [9:0]  sh;
    reg [3:0]  n;
    reg [15:0] cnt;
    reg        act;
    assign busy = act;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx <= 1'b1; act <= 1'b0; sh <= 0; n <= 0; cnt <= 0;
        end else if (!act) begin
            if (start) begin sh <= {1'b1, data, 1'b0}; act <= 1'b1; n <= 0; cnt <= CPB - 1; tx <= 1'b0; end
        end else if (cnt == 0) begin
            if (n == 4'd9) act <= 1'b0;
            else begin n <= n + 1'b1; tx <= sh[n + 1]; cnt <= CPB - 1; end
        end else cnt <= cnt - 1'b1;
    end
endmodule
