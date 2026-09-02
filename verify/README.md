# ECHO 검증 환경 (cocotb)

이 세션까지 이 프로젝트의 검증은 전부 "파이썬으로 정답지 hex 파일을
미리 만들고 → Verilog 테스트벤치가 `$readmemh`로 읽어서 비교"하는 방식
이었다(`tools/`, `tb/`). 정확하지만 케이스가 전부 **미리 정해진 고정
값**이라, 랜덤화·경계조건 자동 탐색·타이밍 레이스 재현 같은 건 손으로
케이스를 늘리는 수밖에 없었다.

이 디렉터리는 [cocotb](https://www.cocotb.org/)(파이썬으로 직접 DUT를
구동·검사하는 업계 표준 검증 프레임워크, Icarus Verilog 백엔드 지원)로
그 빈틈을 메운다 — **매 실행마다 새로운 무작위 입력을 그 자리에서
생성**해서 DUT에 넣고, 같은 파이썬 프로세스 안에서 골든 모델과 즉시
비교한다.

## 설치

```bash
~/zero/.venv/bin/pip install cocotb   # 이미 설치됨(2.0.1)
```

## 실행

```bash
cd ~/echo/verify
~/zero/.venv/bin/python3 run_angle_wrap.py
~/zero/.venv/bin/python3 run_particle_scorer_dgen_arb.py
```

## 파일

- `test_angle_wrap.py` / `run_angle_wrap.py` — `angle_wrap.v`(순수 정수
  연산) 무작위 3000케이스 + 경계 9케이스, 전부 비트 단위 완전일치 기대.
- `test_particle_scorer_dgen_arb.py` / `run_particle_scorer_dgen_arb.py` —
  **이 세션에서 실제로 찾은 데드락 버그 계열의 회귀 테스트**. `beam_start`
  (외부 r_obs 공급)를 매 빔마다 0~5클럭 무작위 지연으로 주면서 실제 ZERO
  파티클 8개를 처리 — 절대 안 멈춰야 하고(타임아웃으로 확인), weight도
  `bench/cordic_recompute_001.npz`(RTL의 CORDIC을 비트단위 재현한 파이썬
  모델) 기준값과 정확히 일치해야 함. 1차 구현(`S_PREP_DIR0`/
  `S_WAIT_NEXT_DIR` 분리)이 정확히 이 타이밍 패턴에서 데드락났었음(실제
  이력은 `progress.md`/`docs/problem_statement.md` 참고) — 이 테스트는
  그 수정이 일반적으로 안전한지 반복 확인한다.
- `tb_wrapper_dgen_arb.v` — `particle_scorer_dgen_arb`는 원래
  오케스트레이터(`particle_scorer_dgen_oct_arb`)만 직접 다루는
  `table_addr`/`table_data`/`req`/`gnt` 포트가 있어서, 단독 테스트하려면
  `table_mem`을 붙이고 `gnt`를 항상 1로 고정해주는 작은 하네스가 필요함.
- `*.hex` — `ray_march_edt`/`table_mem`/`cordic_sincos`/`direction_gen`
  이 기본 파라미터로 찾는 룩업 테이블들의 복사본(원본은 `sim/`) — cocotb
  가 `$readmemh`를 실행할 때의 작업 디렉터리가 `verify/`라서 필요.
- `rf_b0_p{0..7}_*.hex` — 실제 ZERO 파티클 0~7의 실측 데이터(`sim/`의
  복사본, `gen_real_frame_test.py`/`gen_dgen_batch_theta.py`가 만든 것).

- `test_arbiter8.py` / `run_arbiter8.py` — `arbiter8.v`(전국AI반도체경진대회
  AER 프로젝트에서 재사용한 8-way round-robin arbiter, 이 세션 초반
  BRAM 공유 아키텍처의 핵심 부품) 직접 스트레스 테스트. 지금까지는
  `particle_scorer_oct_arb` 안에서 실제 트래픽을 통해서만 간접 검증됐음.
  세 가지: ① 안전성 불변식(무작위 req 2000사이클 — 동시 2곳 승인 금지,
  요청 안 한 곳 승인 금지, 요청 있는데 승인 없음 금지) ② 완전부하
  공정성(8개 다 항상 요청, 64클럭=8라운드 동안 정확히 8번씩 균등 승인) ③
  현실적 dropout(요청확률 70%, 3000사이클) 시나리오에서 굶주림(starvation)
  없음(최대 연속대기 7클럭, 기준 100클럭 이내). 3/3 전부 통과.

- `test_direction_gen.py` / `run_direction_gen.py` — `direction_gen.v`
  (angle_wrap+cordic_sincos_full+beam_angle_rom 묶음) 무작위 회귀. theta_i를
  전체 [-pi,pi] 범위에서, beam_id를 0~59에서 무작위로 300케이스 + 경계
  14케이스(0, ±pi, ±pi/2 사분면 접기 경계 및 그 바로 옆, beam 0/59)
  뽑아서 dx,dy가 golden model(cordic_core/cordic_full을 파이썬으로 비트
  단위 재현, `gen_dgen_accuracy_test.py`와 동일 로직)과 정확히 일치하는지
  확인. 다른 시드 2개로 전부 통과(314/314). **처음 구현 시 golden model
  쪽 버그를 실제로 잡음** — `expected_dxdy`가 `trunc()`(부호 없는 18비트
  마스킹) 결과를 그대로 반환해서 음수 값이 전부 큰 양수(예: -245가
  261899)로 보여 247/314가 틀리게 나왔음; RTL 문제가 아니라 골든모델이
  DUT처럼 `sign_extend`를 안 거친 게 원인 — 이 프로젝트에서 반복적으로
  나온 "정답지도 검증 대상"이라는 패턴이 cocotb 환경에서도 재현됨.

- `test_ray_march_edt_boundary.py` / `run_ray_march_edt_boundary.py` —
  `ray_march_edt.v`의 경계조건(맵 가장자리, max-range 빔) 전용 테스트.
  기존 `tb/tb_ray_march_edt.v`는 실제 changwon 트랙(400x160)에서 6가지
  "중앙→벽" 시나리오만 검증했음 — 실제 트랙에는 원하는 자리에 정확히
  경계 케이스를 배치하기 어려워서, 이 테스트는 **전용 합성 8x8 지도**
  (`boundary_occ.hex`/`boundary_edt_shift.hex`, 전부 free)와 이 빌드에서만
  `MAX_STEPS=3`으로 축소한 파라미터(cocotb `parameters=` 오버라이드)로
  작은 지도 안에서도 세 가지 코드경로를 확실히 때림: ① 지도 가장자리
  자유칸에서 바깥으로 쏘면(상하좌우+대각선) 딱 1스텝 만에
  `out_of_bounds`로 걸림(지도에 그려진 벽이 아니라 지도 자체의 경계를
  감지하는 별개 로직) ② 아예 지도 밖(x_int=-1)에서 시작하면 스텝 한 번도
  없이 즉시 hit(dist=0) — 시작점 자체가 이미 경계 밖인 방어 로직 ③
  지도 중앙에서 쏘면 벽도 경계도 안 만나고 MAX_STEPS 소진으로 hit=0
  (max-range). 7/7 첫 시도에 전부 통과.

- `test_protocol_monitor.py` / `run_protocol_monitor.py` —
  `particle_scorer_dgen_arb.v`의 req/gnt(공유 table_mem 포트 중재)·
  beam_done/particle_done 핸드셰이크가 인터페이스 계약을 매 클럭 지키는지
  자동 검증하는 모니터. 지금까지의 테스트들은 "최종 weight_o가 정답과
  맞는가"만 봤음(맞으려면 프로토콜이 사실 지켜져야 하니 간접 검증은
  됐지만) — 이건 프로토콜 자체를 직접 본다. gnt를 항상 즉시 주지 않고
  매 요청마다 무작위 0~3클럭 지연을 줘서 req가 실제로 gnt를 기다리는
  상황을 만든 뒤, 매 클럭 불변식 확인: ① beam_done/particle_done은
  항상 정확히 1클럭짜리 펄스(연속 2클럭 하이 금지) ② gnt 받은 바로
  다음 클럭엔 req가 반드시 0(승인된 요청을 계속 들고 있으면 안 됨)
  ③ 파티클 1개 처리 동안 beam_done 펄스 개수가 정확히 NUM_RAYS(60)번.
  다른 시드 2개로 전부 통과(60/60 펄스, 위반 0건).

## 다음에 추가할 만한 것 (미착수)

(2026-09-02 세션에서 계획했던 검증 환경 구축 체크리스트는 여기까지 —
angle_wrap/particle_scorer_dgen_arb 데드락 회귀/arbiter8 fairness·
starvation/direction_gen CORDIC 랜덤화/ray_march_edt 경계조건/req·gnt·
beam_done 프로토콜 모니터, 총 6개 모두 완료.)
