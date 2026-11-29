// tb_echo_board.v — UART 바이트 단위로 echo_board_top을 구동해 결과를 정답과 비교.
`timescale 1ns/1ps
module tb_echo_board;
    localparam CPB = 8;
    localparam NMAX = 8192;
    reg clk = 0, rstn = 0, rx = 1;
    wire tx;
    wire [1:0] led;
    always #5 clk = ~clk;

    echo_board_top #(.CPB(CPB), .SIM(1)) dut (.clk(clk), .rstn(rstn), .uart_rx(rx), .uart_tx(tx), .led(led));

    // 보드 송신 디코더
    wire       hv; wire [7:0] hd;
    uart_rx #(.CPB(CPB)) u_mon (.clk(clk), .rst_n(rstn), .rx(tx), .valid(hv), .data(hd));

    reg [7:0]  txb [0:NMAX-1];
    reg [23:0] expw [0:511];
    integer ntx, np, i, b, nrx, bad, fo;
    reg [7:0] rxb [0:8191];

    task send_byte(input [7:0] v); begin
        rx = 0; repeat (CPB) @(posedge clk);
        for (b = 0; b < 8; b = b + 1) begin rx = v[b]; repeat (CPB) @(posedge clk); end
        rx = 1; repeat (CPB) @(posedge clk);
    end endtask

    always @(posedge clk) if (hv) begin rxb[nrx] = hd; nrx = nrx + 1; end

    initial begin
        for (i = 0; i < NMAX; i = i + 1) txb[i] = 8'hxx;
        $readmemh("sim_tx.hex", txb);
        $readmemh("sim_exp.hex", expw);
        ntx = 0; while (txb[ntx] !== 8'hxx) ntx = ntx + 1;
        np = txb[1] | (txb[2] << 8);
        nrx = 0; bad = 0;
        repeat (5) @(posedge clk); rstn = 1; repeat (10) @(posedge clk);
        for (i = 0; i < ntx; i = i + 1) send_byte(txb[i]);
        wait (nrx == 5 + 3 * np);
        repeat (20) @(posedge clk);
        if (rxb[0] !== 8'h52) begin $display("BAD HEADER %h", rxb[0]); bad = bad + 1; end
        for (i = 0; i < np; i = i + 1)
            if ({rxb[5+3*i+2], rxb[5+3*i+1], rxb[5+3*i]} !== expw[i]) begin
                bad = bad + 1;
                $display("MISMATCH p%0d got %h exp %h", i, {rxb[5+3*i+2], rxb[5+3*i+1], rxb[5+3*i]}, expw[i]);
            end
        $display("particles=%0d cycles=%0d mismatches=%0d", np,
                 {rxb[4], rxb[3], rxb[2], rxb[1]}, bad);
        fo = $fopen("sim_got.txt", "w");
        $fdisplay(fo, "%0d", {rxb[4], rxb[3], rxb[2], rxb[1]});
        for (i = 0; i < np; i = i + 1) $fdisplay(fo, "%0d", $signed({rxb[5+3*i+2], rxb[5+3*i+1], rxb[5+3*i]}));
        $fclose(fo);
        if (bad == 0) $display("PASS");
        $finish;
    end
    initial begin #2_000_000_000; $display("TIMEOUT nrx=%0d", nrx); $finish; end
endmodule
