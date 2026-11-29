// echo_board_top.v — Nexys4 DDR(xc7a100t)에서 particle_scorer_dgen_oct_arb(8 PE)를
// UART로 구동하는 보드 래퍼.
//
// 프로토콜 (921600 8N1, 리틀엔디언)
//   호스트 → 보드: 'S', N(2B), r_obs 60개 × 2B, 파티클 N개 × 9B {x 3B(Q9.8 18b), y 3B, theta_raw 3B(24b)}
//   보드 → 호스트: 'R', 계산 사이클 수(4B), weight N개 × 3B(20b 부호확장)
// 사이클 수는 파티클 데이터 수신이 끝난 뒤 첫 파티클 투입부터 마지막 결과 저장까지 = 순수 칩 내부 계산 시간.
module echo_board_top #(
    parameter CPB  = 76,   // 70 MHz / 921600 = 75.95
    parameter SIM  = 0,    // 1: MMCM 없이 clk 그대로 (시뮬레이션용)
    parameter NUM_RAYS = 60
) (
    input  wire       clk,       // 100 MHz
    input  wire       rstn,      // CPU_RESETN (active low)
    input  wire       uart_rx,
    output wire       uart_tx,
    output wire [1:0] led        // [0]=계산 중, [1]=동작(리셋 해제)
);
    // ── 클럭: 100 MHz → 70 MHz (VCO 700 MHz) ───────────────────────────
    // ponytail: 70 MHz 고정 — 100 MHz에서 WNS -2.7 ns라 여유를 둔 값. 타이밍이 개선되면 CLKOUT0_DIVIDE_F만 바꿀 것.
    wire sclk, locked;
    generate if (SIM) begin : g_sim
        assign sclk = clk; assign locked = 1'b1;
    end else begin : g_mmcm
        wire clkfb, clk70;
        MMCME2_BASE #(.CLKIN1_PERIOD(10.0), .CLKFBOUT_MULT_F(7.0), .DIVCLK_DIVIDE(1),
                      .CLKOUT0_DIVIDE_F(10.0)) u_mmcm (
            .CLKIN1(clk), .CLKFBIN(clkfb), .CLKFBOUT(clkfb), .CLKOUT0(clk70),
            .LOCKED(locked), .PWRDWN(1'b0), .RST(1'b0),
            .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
            .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6());
        BUFG u_bufg (.I(clk70), .O(sclk));
    end endgenerate

    reg [3:0] rsh;
    wire arst_n = rstn & locked;
    always @(posedge sclk or negedge arst_n)
        if (!arst_n) rsh <= 4'b0; else rsh <= {rsh[2:0], 1'b1};
    wire rst_n = rsh[3];

    // ── UART ───────────────────────────────────────────────────────────
    wire       rx_v;
    wire [7:0] rx_d;
    reg        tx_go;
    reg  [7:0] tx_d;
    wire       tx_busy;
    uart_rx #(.CPB(CPB)) u_rx (.clk(sclk), .rst_n(rst_n), .rx(uart_rx), .valid(rx_v), .data(rx_d));
    uart_tx #(.CPB(CPB)) u_tx (.clk(sclk), .rst_n(rst_n), .start(tx_go), .data(tx_d), .tx(uart_tx), .busy(tx_busy));

    // ── 버퍼: r_obs(60), 파티클 입력/결과(최대 512) ───────────────────────
    reg  [8:0]  rbuf [0:63];
    reg         rb_we;  reg [5:0] rb_wa;  reg [8:0] rb_wd;
    always @(posedge sclk) if (rb_we) rbuf[rb_wa] <= rb_wd;

    reg  [59:0] pbuf [0:511];           // {theta24, y18, x18}
    reg         pb_we;  reg [8:0] pb_wa;  reg [59:0] pb_wd;
    reg  [8:0]  pb_ra;  reg [59:0] pb_q;
    always @(posedge sclk) begin
        if (pb_we) pbuf[pb_wa] <= pb_wd;
        pb_q <= pbuf[pb_ra];
    end

    reg  [19:0] wbuf [0:511];
    reg         wb_we;  reg [8:0] wb_wa;  reg [19:0] wb_wd;
    reg  [8:0]  wb_ra;  reg [19:0] wb_q;
    always @(posedge sclk) begin
        if (wb_we) wbuf[wb_wa] <= wb_wd;
        wb_q <= wbuf[wb_ra];
    end

    // ── PE 8개 ─────────────────────────────────────────────────────────
    reg         pstart [0:7];
    reg         bstart [0:7];
    reg  [17:0] px [0:7], py [0:7];
    reg  [23:0] pth [0:7];
    reg  [8:0]  pr [0:7];
    wire [7:0]  bdone, pdone;
    wire [19:0] pw [0:7];

    particle_scorer_dgen_oct_arb u_oct (
        .clk(sclk), .rst_n(rst_n),
        .particle_start0(pstart[0]), .x0_0(px[0]), .y0_0(py[0]), .theta_raw0(pth[0]), .beam_start0(bstart[0]), .r_obs0(pr[0]), .beam_done0(bdone[0]), .particle_done0(pdone[0]), .weight_o0(pw[0]),
        .particle_start1(pstart[1]), .x0_1(px[1]), .y0_1(py[1]), .theta_raw1(pth[1]), .beam_start1(bstart[1]), .r_obs1(pr[1]), .beam_done1(bdone[1]), .particle_done1(pdone[1]), .weight_o1(pw[1]),
        .particle_start2(pstart[2]), .x0_2(px[2]), .y0_2(py[2]), .theta_raw2(pth[2]), .beam_start2(bstart[2]), .r_obs2(pr[2]), .beam_done2(bdone[2]), .particle_done2(pdone[2]), .weight_o2(pw[2]),
        .particle_start3(pstart[3]), .x0_3(px[3]), .y0_3(py[3]), .theta_raw3(pth[3]), .beam_start3(bstart[3]), .r_obs3(pr[3]), .beam_done3(bdone[3]), .particle_done3(pdone[3]), .weight_o3(pw[3]),
        .particle_start4(pstart[4]), .x0_4(px[4]), .y0_4(py[4]), .theta_raw4(pth[4]), .beam_start4(bstart[4]), .r_obs4(pr[4]), .beam_done4(bdone[4]), .particle_done4(pdone[4]), .weight_o4(pw[4]),
        .particle_start5(pstart[5]), .x0_5(px[5]), .y0_5(py[5]), .theta_raw5(pth[5]), .beam_start5(bstart[5]), .r_obs5(pr[5]), .beam_done5(bdone[5]), .particle_done5(pdone[5]), .weight_o5(pw[5]),
        .particle_start6(pstart[6]), .x0_6(px[6]), .y0_6(py[6]), .theta_raw6(pth[6]), .beam_start6(bstart[6]), .r_obs6(pr[6]), .beam_done6(bdone[6]), .particle_done6(pdone[6]), .weight_o6(pw[6]),
        .particle_start7(pstart[7]), .x0_7(px[7]), .y0_7(py[7]), .theta_raw7(pth[7]), .beam_start7(bstart[7]), .r_obs7(pr[7]), .beam_done7(bdone[7]), .particle_done7(pdone[7]), .weight_o7(pw[7])
    );

    // ── 제어 FSM ───────────────────────────────────────────────────────
    localparam S_CMD = 0, S_NLO = 1, S_NHI = 2, S_R = 3, S_P = 4, S_RUN = 5,
               S_TXH = 6, S_TXW0 = 7, S_TXW1 = 8, S_TXB = 9;
    reg [3:0]  st;
    reg [9:0]  n_part;         // 1..512
    reg [6:0]  bcnt;           // r_obs 바이트 카운터(0..119)
    reg [7:0]  rlo;
    reg [3:0]  pbyte;          // 파티클 내 바이트 0..8
    reg [63:0] pacc;
    reg [9:0]  pcnt;

    reg [9:0]  next_p, done_cnt;
    reg        pend1, pend2;
    reg [2:0]  dslot;
    reg [7:0]  busy;
    reg [5:0]  bidx [0:7];
    reg [8:0]  pid [0:7];
    reg [7:0]  resv;
    reg [19:0] resw [0:7];
    reg [31:0] cyc;

    reg [2:0]  hidx;           // 헤더 바이트 0..4 ('R' + cyc 4B)
    reg [1:0]  wbyte;
    reg [23:0] txw;
    reg [9:0]  tcnt;

    assign led = {rst_n, st == S_RUN};

    // 빈 슬롯/결과 대기 슬롯 찾기 (낮은 번호 우선)
    reg [2:0] free_i, res_i;
    reg       free_ok, res_ok;
    integer k;
    always @* begin
        free_ok = 1'b0; free_i = 3'd0; res_ok = 1'b0; res_i = 3'd0;
        for (k = 7; k >= 0; k = k - 1) begin
            if (!busy[k]) begin free_ok = 1'b1; free_i = k; end
            if (resv[k])  begin res_ok  = 1'b1; res_i  = k; end
        end
    end

    wire [71:0] pfull = {rx_d, pacc};   // 9번째 바이트 도착 시 전체 9바이트
    wire        tx_ready = !tx_busy && !tx_go;

    integer i;
    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CMD; n_part <= 0; bcnt <= 0; rlo <= 0; pbyte <= 0; pacc <= 0; pcnt <= 0;
            next_p <= 0; done_cnt <= 0; pend1 <= 0; pend2 <= 0; dslot <= 0; busy <= 0; resv <= 0; cyc <= 0;
            hidx <= 0; wbyte <= 0; txw <= 0; tcnt <= 0; tx_go <= 0; tx_d <= 0;
            rb_we <= 0; rb_wa <= 0; rb_wd <= 0; pb_we <= 0; pb_wa <= 0; pb_wd <= 0; pb_ra <= 0;
            wb_we <= 0; wb_wa <= 0; wb_wd <= 0; wb_ra <= 0;
            for (i = 0; i < 8; i = i + 1) begin
                pstart[i] <= 0; bstart[i] <= 0; px[i] <= 0; py[i] <= 0; pth[i] <= 0; pr[i] <= 0;
                bidx[i] <= 0; pid[i] <= 0; resw[i] <= 0;
            end
        end else begin
            rb_we <= 0; pb_we <= 0; wb_we <= 0; tx_go <= 0;
            for (i = 0; i < 8; i = i + 1) begin pstart[i] <= 0; bstart[i] <= 0; end

            case (st)
                // ── 수신 ──
                S_CMD: if (rx_v && rx_d == 8'h53) st <= S_NLO;
                S_NLO: if (rx_v) begin n_part[7:0] <= rx_d; st <= S_NHI; end
                S_NHI: if (rx_v) begin n_part[9:8] <= rx_d[1:0]; bcnt <= 0; st <= S_R; end
                S_R: if (rx_v) begin
                    if (!bcnt[0]) rlo <= rx_d;
                    else begin rb_we <= 1; rb_wa <= bcnt[6:1]; rb_wd <= {rx_d[0], rlo}; end
                    if (bcnt == 2 * NUM_RAYS - 1) begin pbyte <= 0; pcnt <= 0; st <= S_P; end
                    bcnt <= bcnt + 1'b1;
                end
                S_P: if (rx_v) begin
                    if (pbyte == 4'd8) begin
                        pb_we <= 1; pb_wa <= pcnt[8:0];
                        pb_wd <= {pfull[71:48], pfull[41:24], pfull[17:0]};
                        pbyte <= 0;
                        if (pcnt + 1'b1 == n_part) begin
                            next_p <= 0; done_cnt <= 0; busy <= 0; resv <= 0; pend1 <= 0; pend2 <= 0; cyc <= 0;
                            st <= S_RUN;
                        end
                        pcnt <= pcnt + 1'b1;
                    end else begin
                        pacc <= {rx_d, pacc[63:8]};
                        pbyte <= pbyte + 1'b1;
                    end
                end

                // ── 계산 ──
                S_RUN: begin
                    cyc <= cyc + 1'b1;
                    // 1) 투입: 빈 슬롯 예약 → pbuf 읽기(2클럭) → particle_start
                    if (!pend1 && !pend2 && free_ok && next_p < n_part) begin
                        pb_ra <= next_p[8:0]; dslot <= free_i; pid[free_i] <= next_p[8:0];
                        busy[free_i] <= 1'b1; next_p <= next_p + 1'b1; pend1 <= 1'b1;
                    end
                    pend2 <= pend1;
                    if (pend1) pend1 <= 1'b0;
                    if (pend2) begin
                        px[dslot] <= pb_q[17:0]; py[dslot] <= pb_q[35:18]; pth[dslot] <= pb_q[59:36];
                        pstart[dslot] <= 1'b1; bidx[dslot] <= 0;
                    end
                    // 2) 빔 공급: particle_start 다음 클럭에 빔0, 이후 beam_done마다 다음 빔
                    for (i = 0; i < 8; i = i + 1) begin
                        if (pstart[i] || (bdone[i] && bidx[i] < NUM_RAYS)) begin
                            pr[i] <= rbuf[bidx[i]]; bstart[i] <= 1'b1; bidx[i] <= bidx[i] + 1'b1;
                        end
                        if (pdone[i]) begin resv[i] <= 1'b1; resw[i] <= pw[i]; end
                    end
                    // 3) 결과 저장 (한 클럭에 하나) → 슬롯 해제
                    if (res_ok) begin
                        wb_we <= 1; wb_wa <= pid[res_i]; wb_wd <= resw[res_i];
                        resv[res_i] <= 1'b0; busy[res_i] <= 1'b0;
                        done_cnt <= done_cnt + 1'b1;
                        if (done_cnt + 1'b1 == n_part) begin hidx <= 0; st <= S_TXH; end
                    end
                end

                // ── 송신 ──
                S_TXH: if (tx_ready) begin
                    tx_go <= 1;
                    case (hidx)
                        3'd0: tx_d <= 8'h52;
                        3'd1: tx_d <= cyc[7:0];
                        3'd2: tx_d <= cyc[15:8];
                        3'd3: tx_d <= cyc[23:16];
                        default: tx_d <= cyc[31:24];
                    endcase
                    if (hidx == 3'd4) begin tcnt <= 0; wb_ra <= 0; st <= S_TXW0; end
                    hidx <= hidx + 1'b1;
                end
                S_TXW0: st <= S_TXW1;                       // wbuf 읽기 지연
                S_TXW1: begin txw <= {{4{wb_q[19]}}, wb_q}; wbyte <= 0; st <= S_TXB; end
                S_TXB: if (tx_ready) begin
                    tx_go <= 1; tx_d <= txw[7:0]; txw <= {8'h00, txw[23:8]};
                    if (wbyte == 2'd2) begin
                        if (tcnt + 1'b1 == n_part) st <= S_CMD;
                        else begin tcnt <= tcnt + 1'b1; wb_ra <= tcnt[8:0] + 1'b1; st <= S_TXW0; end
                    end
                    wbyte <= wbyte + 1'b1;
                end
                default: st <= S_CMD;
            endcase
        end
    end
endmodule
