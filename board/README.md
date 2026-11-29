# board/ — Nexys4 DDR(xc7a100t)에서 실제로 돌리기

PE 8개 설계(`particle_scorer_dgen_oct_arb`)에 UART(921,600 8N1)·버퍼·사이클 카운터를 붙인 보드용 top.
MMCM으로 100 MHz → 70 MHz.

| 파일 | 역할 |
|---|---|
| `echo_board_top.v`, `uart.v`, `board.xdc` | 보드 top, UART, 핀 제약 |
| `build.tcl` / `program.tcl` | `vivado -mode batch -source build.tcl` → `echo_board.bit`, 이어서 `program.tcl`로 굽기 |
| `echo_host.py` | `python echo_host.py --port COM4` — 실제 ZERO 프레임(`frame001.json`, 파티클 500개) 송신·결과 대조 |
| `tb_echo_board.v` | UART 바이트 단위 RTL 시뮬레이션(`python echo_host.py --gen-sim 500`로 입력 생성), 결과는 `sim_got.txt` |

프로토콜: 호스트→보드 `'S'`, N(2B LE), r×60(2B), N×{x 3B, y 3B, theta_raw 3B} / 보드→호스트 `'R'`, cycles(4B), N×weight(3B, 부호확장).

## 결과 (2026-11-29)

| 항목 | 값 |
|---|---|
| 보드 vs RTL 시뮬레이션 | 500/500 비트 일치 (3회 반복) |
| 연산 | 96,034 사이클 = 1.372 ms @ 70 MHz |
| UART 왕복 | 약 78 ms (tx 4,623 B + rx 1,505 B) |
| 자원 | LUT 15,303 (24.1%), BRAM 40.5, DSP 0, WNS +0.215 ns |
| 파이썬 `cordic_logw` 대비 | 420/500 (나머지 80개 최대 8 LSB 차이 — RTL↔참조모델 기존 불일치, 미해결) |
