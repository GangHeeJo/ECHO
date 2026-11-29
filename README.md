# ECHO

ZERO(F1TENTH)의 `particle_filter` 위치추정 연산을 위한 FPGA 가속기 프로젝트.
이번 학기 디지털 회로설계 수업과 연계해서 진행하는 개인 프로젝트 — ZERO 팀
레포(`~/zero/src`)와는 완전히 별개, git 미포함.

**현재 상태 (2026-11-29): v1~v4 완료, 실제 FPGA 보드(Nexys4 DDR, xc7a100t,
70MHz)에서 ZERO 프레임 500파티클을 돌려 RTL 시뮬레이션과 500/500 비트 일치,
연산 1.372ms(96,034사이클)를 실측했다 — 노트북 CPU(1.428ms)보다 약 3.9%,
Jetson Orin Nano 추정 대비 약 1.90배 빠름. 보드 코드는 [`board/`](board/).
검증은 cocotb 기반 랜덤화 테스트 6종(`verify/`).**

> **11/29 정정:** 그 전의 모든 합성 수치는 점유 지도가 빠진 채였다 —
> `reg map_bit_arr [...]`(폭 없는 1비트 배열)에 대해 Vivado가 `$readmemb`를
> 무시함(Synth 8-2898). iverilog는 정상 로드해서 시뮬레이션은 영향 없음.
> `reg [0:0]`로 고친 뒤 재측정한 값이 아래 표들이다(`synth/map_fix/`).

## 핵심 아이디어

원본 소프트웨어는 파티클 하나의 점수를 "라이다 빔 60개의 확률을 곱해서"
계산한다. 이 프로젝트는 그 계산 전체(방향벡터 생성 + 레이마칭 + 센서모델
평가)를 **곱셈기 없이** RTL로 옮긴다 — 삼각함수는 CORDIC(시프트-덧셈
반복)으로, 확률은 log 영역에 저장해 곱을 덧셈으로 바꾸고(`sensor_pe`),
주소 계산은 시프트-덧셈으로(`addr_gen`), 레이마칭의 가변 스텝은 배럴
시프터로(`ray_march_edt`) 대체한다.

```
Jetson: 파티클 위치(x0,y0) + theta(랩 안 된 원본) + LiDAR 관측(r_obs)×60빔
        │
        ▼
  theta_wrap + angle_wrap   theta를 [-pi,pi]로 감고 빔별 상대각 더함(순수 덧셈)
        │
        ▼
  cordic_sincos_full   CORDIC(시프트-덧셈 반복, 곱셈기 없음) → dx,dy
        │  (다음 빔 방향 계산을 이번 빔 레이마칭과 겹쳐 미리 끝내둠 — prefetch)
        ▼
  ray_march_edt   거리장(EDT) 기반, 곱셈기 없음 → 기대거리 d
        │
        ▼
  addr_gen        (r_obs, d) → 테이블 주소, 시프트-덧셈만
        │
        ▼
  arbiter2/4/8    전국AI반도체경진대회 프로젝트 재사용 → 공유 테이블 포트 승인
        │
        ▼
  table_mem       센서모델 log-확률 BRAM — 파티클이 몇 개든 물리적으로 1개
        │
        ▼
  sensor_pe       룩업값 누적(곱셈기 없음) → 파티클 log-weight
```

**왜 CORDIC이 필요했나**: 처음엔 Jetson이 dx,dy(빔 방향벡터)를 미리
계산해 FPGA로 스트리밍하는 인터페이스였는데, 이 삼각함수 계산 자체가
Jetson에서 0.782ms나 걸려서 FPGA가 벌어놓은 속도 이득을 그대로 잡아먹는
게 드러남(500파티클×60빔 실측). 그래서 그 계산을 FPGA 안으로 옮김 —
그 결과 Jetson→FPGA로 넘어가는 데이터도 133KB/프레임(빔마다 dx,dy
스트리밍) → **4.95KB/프레임(27배 가벼움)**으로 줄어듦(이제 파티클당
pose+theta 한 번, 결과 weight 한 번만 오가면 됨).

## ECHO(FPGA) vs ZERO(소프트웨어) — 실제 ZERO 프레임 500파티클 실측

| 구성 | 사이클 | 클럭(post-route 실측) | 시간 | ZERO(1.428ms) 대비 |
|---|---|---|---|---|
| 외부 dx,dy(Jetson 전처리 0.782ms 포함, 지도 수정 전 값) | 72,289 | 79.0MHz | 1.697ms | 19% 느림 |
| 온칩 dgen, 8-way, **보드 실측** | 96,034 | 70MHz(보드) | **1.372ms** | **약 3.9% 빠름** |
| 〃, xc7a35t post-route 클럭 환산 | 96,034 | 82.88MHz | 1.159ms | 약 18.9% 빠름 |
| 〃, Jetson 기준(Geekbench 6 비율 추정) | 96,034 | 70MHz(보드) | 1.372ms vs ZERO 2.606ms | 약 1.90배 |

CPU 비교는 이 개발 노트북(Core Ultra 7 258V) 실측 1.428ms 기준 — Jetson
Orin Nano 행은 실물이 없어 공개 Geekbench 6 싱글코어 점수 비율(1.825배
느림)로 추정한 것(방향성은 신뢰할 만하나 숫자 자체는 근사치). 통신 비용은
보드 UART(921,600 baud) 왕복만 실측(약 78ms, 연산의 약 57배) — 실제 시스템
링크 비용은 여전히 계산값. 정확도(ESS/순위)는 CORDIC 버전과
정확한 삼각함수 버전이 사실상 동일(Spearman 0.9979 vs 0.9979) — 오차는
CORDIC이 아니라 원래부터 있던 Q9.8 양자화/EDT 근사 쪽. 상세 계산과 남은
캐비엇은 [`progress.md`](progress.md)의 2026-09-02(이어서11~12) 항목.

## 합성 자원/타이밍 (Vivado ML Standard, Arty A7-35T `xc7a35ticsg324-1L`, 무료 라이선스 대상 — 지도 수정 후 재측정, 2026-11-29)

| 구성 | BRAM(50개 중) | LUT(20800개 중) | DSP | post-route WNS(100MHz 제약) / fMax |
|---|---|---|---|---|
| 파티클 1개(테이블 전용 소유) | 39 (78%) | 7.05% | 0 | (post-synth) |
| 독립 테이블로 2개 이상 병렬 | **156(2개분) — 예산초과, 합성 실패** | — | — | — |
| `arbiter2`로 2개가 테이블 공유 | 39 (78%, 동일) | 14.47% | 0 | (post-synth) |
| `arbiter4`로 4개가 테이블 공유 | 39 (78%, 동일) | 28.67% | 0 | (post-synth) |
| `arbiter8`로 8개가 테이블 공유(외부 dx,dy) | 39 (78%, 동일) | 56.62% | 0 | (post-synth) |
| direction_gen 단독(CORDIC, θ→dx,dy) | 0 (0%) | 1.64% | 0 | **+4.119ns(양수! 여유 통과)** |
| `arbiter8` + 온칩 dgen 8개(θ wrap 포함, 최종) | **39 (78%, 동일)** | 75.82% | 0 | -2.065ns(**82.88MHz**) |
| 보드 top(위 + UART·버퍼, xc7a100t, 70MHz 제약) | 40.5 (30%) | 24.14% | 0 | **+0.215ns(통과)** |

전 구성 DSP 0개(곱셈기 없는 설계 원칙이 post-route까지 실증됨). **BRAM은
1→8개+CORDIC까지 붙여도 항상 39/50(78%)로 고정** — 처음 가설(BRAM 포트
경합)은 arbiter 공유로 완전히 해소됐고, 8-way의 실제 병목은 배선 혼잡
(LUT 76%까지 참)임을 확인. CORDIC 자체는 341LUT(1.64%)로 매우 저렴하고
자체 크리티컬 패스도 얕아서(WNS 유일하게 양수) 8-way 전체 WNS를 거의
안 깎아먹음. PE 수별 자원/타이밍 전체 데이터와 "왜 8-way가 이 칩의
실질적 상한인지"는 [`docs/pareto_analysis.md`](docs/pareto_analysis.md).

자세한 실패 원인(왜 진짜 듀얼포트 공유는 합성이 안 통했는지)과 전체
디버깅 로그는 [`progress.md`](progress.md)의 2026-09-02 항목 참고.

## 검증 환경 (`verify/`, cocotb)

기존 검증(`tb/`, `.hex` 정답지 미리 생성해 대조)은 정확하지만 케이스가
전부 고정값이었음 — [cocotb](https://www.cocotb.org/)로 무작위 입력을
매 실행마다 그 자리에서 만들어 대조하는 환경을 추가로 구축(`verify/`).
6개 테스트 스위트, 전부 통과:

- `angle_wrap` — 무작위 3000케이스 + 경계 9케이스, 비트 단위 완전일치
- `particle_scorer_dgen_arb` — 실제로 찾았던 데드락 버그(가변 길이 대기
  state에서 `beam_start` 펄스를 놓치는 레이스)를 정확히 겨냥한 회귀
- `arbiter8` — 안전성 불변식(2000사이클), 완전부하 공정성, 70% dropout
  굶주림 없음(최대 대기 7클럭, 기준 100클럭)
- `direction_gen`/CORDIC — theta_i 전체 [-pi,pi] 범위 랜덤 300케이스 +
  사분면 접기 경계 14케이스
- `ray_march_edt` 경계조건 — 전용 8x8 합성 지도로 지도 경계·max-range
  빔 7케이스
- req/gnt·beam_done/particle_done 프로토콜 모니터 — 무작위 grant 지연
  하에서 핸드셰이크 계약(펄스 폭, req 해제 타이밍) 검증

```bash
~/zero/.venv/bin/pip install cocotb   # 이미 설치돼있으면 생략
cd ~/echo/verify && ~/zero/.venv/bin/python3 run_arbiter8.py   # 예시
```

각 테스트가 뭘 검증하는지, 과정에서 잡은 버그(정답지 자체의 버그 포함)는
[`verify/README.md`](verify/README.md).

## 빠른 시작

시뮬레이션만이면 지도 파일 없이 바로 됨 — `sim/`에 필요한 `.hex`가 전부
커밋돼 있음:

```bash
cd ~/echo
iverilog -o sim/tb_particle_scorer_quad_arb.vvp \
  rtl/ray_march_edt.v rtl/addr_gen.v rtl/table_mem.v rtl/sensor_pe.v \
  rtl/arbiter4.v rtl/particle_scorer_arb.v rtl/particle_scorer_quad_arb.v \
  tb/tb_particle_scorer_quad_arb.v
cd sim && vvp tb_particle_scorer_quad_arb.vvp   # 파티클 4개 다 PASS 나와야 정상
```

**테스트 벡터를 처음부터 재현**하려면(선택, 이미 만들어진 `.hex`를 그냥 쓸
거면 필요 없음) `tools/gen_particle_scorer_test.py`를 돌리면 되는데, 이
스크립트는 ZERO 팀 레포의 지도 파일(`~/zero/src/track_assets/maps/changwon/map.pgm`)
을 하드코딩된 절대경로로 읽는다 — 이 레포만 단독으로 clone해서는 못 돌리고,
`~/zero/src`가 옆에 있어야 함(이 프로젝트 자체는 `~/zero/src`와 git 분리돼
있지만, 지도 데이터는 그쪽이 원본이라 재사용). scipy 필요(`compute_edt_shift`).

```bash
cd ~/echo/sim
python3 ../tools/gen_particle_scorer_test.py
```

**합성**은 Vivado가 필요(무료 ML Standard Edition, Artix-7/Zynq-7000 계열은
라이선스 없이 지원). ⚠️ 작업 폴더 경로에 한글이 있으면 Vivado가 크래시하니
(`progress.md` 참고) 순수 영문 경로에서 실행할 것 — `rtl/*.v` + `sim/*.hex` +
`synth/*.tcl,*.xdc`를 한 폴더에 모은 뒤:

```
vivado -mode batch -source synth_quad_arb.tcl -log vivado_quad_arb.log
```

## 구조

```
progress.md                 세션별 진행 기록
rtl/
  sensor_pe.v                센서모델 PE 1개 — 룩업+누적, 곱셈기 없음
  table_mem.v                log(확률) 테이블 BRAM, 싱글포트 (.hex 로드)
  table_mem_dp.v              위와 같은 테이블의 듀얼포트 버전 — PE 2개가 동시에 읽음
  addr_gen.v                  r*301+d 주소를 시프트+덧셈만으로 계산(곱셈기 없음)
  ray_march.v                 [v2.0] 방향벡터 따라 격자 지도를 걸어 벽까지 거리 재기 (20x20 테스트지도, 2차원 배열 인덱싱)
  ray_march_bram.v             [v2.1] 위와 같은 알고리즘, 실제 changwon 트랙(400x160칸) — 평면(flat) BRAM 주소 계산으로 교체
  ray_march_edt.v               [v2.2] 거리장(EDT) 기반 마칭 — 빈 공간에서 2^k칸씩 성큼성큼(배럴 시프터, 곱셈기 없음)
  particle_scorer.v            [v3] v1+v2 결합 — 빔마다 레이마칭으로 기대거리 구하고 센서모델로 채점, 파티클 전체 점수까지
  particle_scorer_shared.v      [v3.1, 폐기] 테이블을 외부 포트로 뺀 버전 — table_mem_dp로 진짜 듀얼포트 공유 시도, 합성기가 통째 복사해 BRAM 2배로 실패
  particle_scorer_pair.v        [v3.1, 폐기] particle_scorer_shared 2개 + table_mem_dp — 합성 실패(BRAM 156/100)로 폐기, 코드는 실패 사례로 보존
  particle_scorer_arb.v         [v3.2] particle_scorer_shared를 중재(arbiter) 방식으로 재설계 — 공유 테이블 포트에 req/gnt 인터페이스 추가
  particle_scorer_pair_arb.v    [v3.2] particle_scorer_arb 2개가 arbiter2(전국AI반도체경진대회 프로젝트 재사용)로 single-port table_mem 하나를 시분할 — BRAM 추가비용 0으로 합성 성공
  particle_scorer_quad_arb.v    [v3.3] particle_scorer_arb 4개가 arbiter4(같은 프로젝트 재사용)로 single-port table_mem 하나를 시분할 — BRAM 39/50 그대로 유지
  particle_scorer_oct_arb.v     [v3.4] particle_scorer_arb 8개 + arbiter8 — 기능검증 8/8 PASS(1660ns), 합성도 완료(BRAM 39/50 동일, LUT 51.77%)
  arbiter2.v / arbiter4.v / arbiter8.v   전국AI반도체경진대회 프로젝트에서 그대로 재사용 — round-robin 중재기(안 건드림)
  cordic_sincos.v                [v4] CORDIC 코어(회전모드, N=16 반복, [-90,90]도 안에서만 수렴)
  cordic_sincos_full.v            [v4] 위를 사분면 접기(짝/홀함수 대칭)로 감싸 ±180도 전체로 확장 — 곱셈 없음
  angle_wrap.v                    [v4] 파티클θ+빔 상대각을 더하고 최대 1회 ±2π 보정(순수 조합논리, 곱셈/나눗셈 없음)
  theta_wrap.v                    [v4] angle_wrap과 달리 임의로 큰 원본 θ(랩 안 된 값)를 반복 보정으로 [-pi,pi]로 감음(FSM)
  direction_gen.v                 [v4] angle_wrap+cordic_sincos_full+beam_angle_rom(실제 ZERO 60빔 각도) 통합 — theta+beam_id → dx,dy
  particle_scorer_dgen.v          [v4] direction_gen을 겹침(prefetch)으로 particle_scorer에 통합(단일 파티클, 중재 없음)
  particle_scorer_dgen_arb.v      [v4] 위 + particle_scorer_arb의 req/gnt 중재 결합 — 8-way로 묶는 단위 셀, theta_wrap 포함
  particle_scorer_dgen_oct_arb.v  [v4, 최종] particle_scorer_dgen_arb 8개 + arbiter8 + direction_gen 8개 복제 — post-route 78.64MHz, ZERO 대비 12.6%(노트북)/약 52%(Jetson 추정) 빠름
tb/
  tb_sensor_pe.v              PE 1개, 파이썬 정답지와 대조하는 자가검증 테스트벤치 (60빔)
  tb_sensor_pe_parallel.v     PE 2개가 듀얼포트 메모리를 공유하며 파티클 2개를 동시 처리하는지 검증
  tb_sensor_pe_x4.v           PE 4개(테이블 복사본 2개, generate로 인스턴스화), 파티클 4개 동시 처리 검증
  tb_sensor_pe_seq4.v         PE 1개로 파티클 4개를 순서대로(대조군) — 병렬 대비 속도 비교용
  tb_addr_gen.v                addr_gen 단독 검증(손으로 계산한 값과 대조)
  tb_sensor_pe_addrgen.v      addr_gen을 실제로 PE 앞단에 연결 — 주소를 하드웨어가 직접 계산하는 전체 파이프라인 검증
  tb_ray_march.v               레이마칭 v2.0 — 벽/경계/대각선/최대거리 4가지 케이스 검증
  tb_ray_march_bram.v          레이마칭 v2.1 — 실제 changwon 트랙에서 6가지 방향 검증
  tb_ray_march_edt.v            거리장 기반 마칭 검증 — 같은 6케이스에서 기존 대비 클럭 수 직접 대조(최대 6배 이상 감소)
  tb_particle_scorer.v         v3 — 파티클 1개, 빔 8개, 레이마칭+센서모델 전체 파이프라인 검증
  tb_particle_scorer_parallel.v v3 병렬 — particle_scorer 2개 동시 처리, 소요시간이 단일 처리와 동일함을 확인
  tb_particle_scorer_x4.v       v3 4배 병렬 — particle_scorer 4개 동시 처리(1520ns, 단일 처리와 비슷)
  tb_particle_scorer_pair.v     [폐기] particle_scorer_pair(진짜 듀얼포트 공유) 기능검증 — 시뮬은 통과하나 합성이 실패해 폐기된 경로
  tb_particle_scorer_pair_arb.v v3.2 — particle_scorer_pair_arb(중재 공유) 기능검증, 파티클 2개 다 PASS
  tb_particle_scorer_quad_arb.v v3.3 — particle_scorer_quad_arb(4-way 중재 공유) 기능검증, 파티클 4개 다 PASS(1540ns)
  tb_particle_scorer_oct_arb.v  v3.4 — particle_scorer_oct_arb(8-way 중재 공유) 기능검증, 파티클 8개 다 PASS(1660ns)
  tb_cordic_sincos.v             v4 — CORDIC 코어 15/15 PASS
  tb_cordic_sincos_full.v        v4 — 사분면 접기 포함 19/19 PASS
  tb_angle_wrap.v                v4 — 17/17 PASS(오차 정확히 0)
  tb_direction_gen.v             v4 — 실제 ZERO 파티클5×60빔=300케이스, 300/300 PASS
  tb_particle_scorer_dgen.v      v4 — direction_gen 겹침 통합, 실제 데드락 버그를 여기서 발견·수정(S_WAIT_BEAM 합침)
  tb_particle_scorer_dgen_oct_arb_realbatch.v  v4 최종 — 실제 ZERO 500파티클(63배치) 전체, theta_wrap 포함
tools/
  gen_track_map.py             changwon map.pgm -> 지도 .hex + 파이썬으로 미리 계산한 테스트 시나리오 정답
  gen_sensor_model.py          ZERO 실제 센서모델 수식을 이식 — 룩업테이블(.hex)과 RTL 테스트벡터 생성
  gen_particle_scorer_test.py  particle_scorer 통합 테스트용 정답지(위 두 스크립트를 그대로 import해서 재사용) — 재현 방법은 위 "빠른 시작" 참고
  gen_cordic_table.py / gen_cordic_full_table.py   CORDIC atan 테이블 + 코어/사분면접기 테스트벡터 생성
  gen_angle_wrap_table.py      angle_wrap 테스트벡터(반올림 순서 버그를 여기서 실제로 잡음 — RTL과 같은 순서로 먼저 양자화해야 함)
  gen_theta_wrap_table.py      theta_wrap(임의로 큰 원본 θ 반복보정) 테스트벡터
  gen_direction_gen_test.py    direction_gen 통합 테스트벡터(실제 ZERO 60빔 각도 ROM 포함)
  gen_dgen_batch_theta.py      실제 ZERO 500파티클을 63배치로 나눠 theta_raw hex 생성(하드웨어 배치 크기=8에 맞춤)
  gen_dgen_accuracy_test.py    RTL의 CORDIC을 파이썬 정수 연산으로 비트단위 재현 — 500파티클 전체 재계산해 ESS/Spearman 비교(bench/cordic_recompute_001.npz 생성)
synth/
  constraints.xdc              100MHz 클럭 제약(합성 타이밍 분석용)
  synth_v1_sanity.tcl          가장 작은 모듈(sensor_pe)로 Vivado 배치모드 파이프라인 자체를 검증
  synth_v3_timed.tcl / util_v3_timed.rpt / timing_v3_timed.rpt / timing_v3_worstpath.rpt
                                particle_scorer(파티클 1개) 합성+타이밍 — LUT 6.4%/FF 0.61%/BRAM 78%/DSP 0%, 합성 기준 추정 ≈79MHz(실물 보드 측정 아님, place&route 전 수치)
  synth_v3_route.tcl / util_v3_postroute.rpt / timing_v3_postroute*.rpt
                                particle_scorer place&route까지 실행 — BRAM/DSP 동일, 타이밍 post-route 실측 -2.370ns(≈80.8MHz, 합성 추정치보다 오히려 좋음), 크리티컬 패스 동일(ray_march_edt 배럴 시프터) 재확인
  synth_pair_arb.tcl / util_pair_arb*.rpt / timing_pair_arb.rpt
                                particle_scorer_pair_arb(파티클 2개, 테이블 공유) 합성 — BRAM 39/50 그대로
  synth_quad_arb.tcl / util_quad_arb*.rpt / timing_quad_arb.rpt
                                particle_scorer_quad_arb(파티클 4개, 테이블 공유) 합성 — BRAM 39/50 그대로
  synth_oct_arb.tcl / util_oct_arb*.rpt / timing_oct_arb.rpt
                                particle_scorer_oct_arb(파티클 8개, 테이블 공유) 합성 — BRAM 39/50 그대로, LUT 51.77%
  synth_direction_gen.tcl / util_direction_gen.rpt / timing_direction_gen.rpt
                                direction_gen 단독 합성 — LUT 1.64%/BRAM 0%/DSP 0%, WNS +4.119ns(유일하게 양수)
  synth_dgen_oct.tcl / synth_dgen_oct_v2.tcl / util_dgen_oct*.rpt / timing_dgen_oct*.rpt
                                8-way+온칩dgen 합성(v2가 theta_wrap 포함 최종본) — BRAM 39/50 동일, LUT 71.17%, post-route -2.716ns(78.64MHz)
sim/
  sensor_model_log_q5_8.hex   룩업테이블 데이터
  testvec_addrs.hex           테스트용 주소 목록 (파티클 5개 x 빔 60개)
  testvec_expected.hex        파티클별 정답(log-weight)
  particle{0..7}_*.hex        particle_scorer 계열 통합 테스트용 정답지(파티클 8개분)
  changwon_occ.hex / changwon_edt_shift.hex  changwon 트랙 지도(점유격자 + EDT 배럴시프트값)
  cordic_atan.hex / beam_angles.hex / rf_b*_theta.hex  CORDIC atan 테이블 + 실제 ZERO 60빔 각도 ROM + 500파티클 배치 θ
  (전부 tools/의 스크립트 산출물 — 이미 커밋돼 있어 재생성 없이 바로 시뮬 가능)
verify/
  cocotb 기반 랜덤화 검증 환경 6종(위 "검증 환경" 섹션) — 구성/실행법은
  verify/README.md 참고
docs/
  problem_statement.md         실측 기반 문제정의·목표(반드시 먼저 읽을 것)
  pareto_analysis.md           PE 수(1/2/4/8)×자원/타이밍/지연시간 종합 표, "왜 8-way가 실질적 상한인지"
bench/
  zero_frame_001.npz / cordic_recompute_001.npz   실제 ZERO 프레임(500파티클) + CORDIC 비트단위 재현 결과 — 정확도/ESS 비교의 기준 데이터
```

## 툴체인

- **시뮬레이션**: Icarus Verilog(`iverilog`/`vvp`) + GTKWave — 둘 다 설치됨
- **검증(랜덤화)**: [cocotb](https://www.cocotb.org/) 2.0.1 + Icarus 백엔드
  (`~/zero/.venv`에 설치) — `verify/` 참고
- **합성**: Vivado ML Standard Edition(무료, Artix-7/Zynq-7000 계열은 라이선스
  불필요) — `C:\Xilinx\Vivado\2024.1`에 설치돼 있음. 실물 보드는 Nexys4 DDR(xc7a100t)
  — [`board/`](board/) 참고.
- VS Code + "Verilog-HDL/SystemVerilog" 확장(Remote-WSL 창에서 별도 설치 필요)

## 전체 빌드 명령 (버전별)

```bash
cd ~/echo

# v1 — PE 1개, 60빔짜리 정식 스펙 검증
iverilog -o sim/tb_sensor_pe.vvp rtl/table_mem.v rtl/sensor_pe.v tb/tb_sensor_pe.v
cd sim && vvp tb_sensor_pe.vvp && cd ..

# v1 — PE 2개 병렬 처리 검증 (듀얼포트 메모리 공유)
iverilog -o sim/tb_sensor_pe_parallel.vvp rtl/table_mem_dp.v rtl/sensor_pe.v tb/tb_sensor_pe_parallel.v
cd sim && vvp tb_sensor_pe_parallel.vvp && cd ..

gtkwave sim/tb_sensor_pe.vcd            # 단일 PE 파형
gtkwave sim/tb_sensor_pe_parallel.vcd   # 병렬 PE 파형
```

v3 계열(particle_scorer/pair_arb/quad_arb/oct_arb)의 정확한 `iverilog` 명령은
각 `tb/*.v` 파일 맨 위 주석에 그대로 있음 — "빠른 시작"의 quad_arb 명령과
같은 패턴으로 파일명만 바꾸면 됨.

상세 진행 기록(실패 사례·디버깅 과정 포함)은 [`progress.md`](progress.md).
