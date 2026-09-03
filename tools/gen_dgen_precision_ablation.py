#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ESS 격차(ECHO 23.5% vs ZERO 63.5%) 원인 분리 — Q9.8 dx,dy 양자화와
march_edt(EDT 큰걸음 근사) 중 어느 쪽이 더 큰 기여를 하는지 나눠본다.

이전 세션에서 확정된 것: CORDIC 자체는 원인이 아님(정확한 삼각함수를 써도
ESS가 거의 그대로, 23.4% vs 23.5%) — `tools/gen_real_frame_test.py`(현재
"정확한 버전" 취급받는 echo_recompute_001.npz)를 다시 읽어보니 사실
그 "정확한 버전"도 이미 두 근사를 안고 있었음:
  1) dx = round(cos*256)/256 로 이미 Q9.8 양자화됨(파이썬 math.cos를 쓰지만
     그 결과를 곧바로 정수로 반올림)
  2) march_edt()(EDT 기반 큰걸음 마칭)를 씀 — range_libc처럼 매 칸 정밀하게
     보는 게 아니라 2^shift칸씩 건너뜀

그래서 이 스크립트는 세 변형을 전부 새로 계산해서 비교한다:
  A) 양자화 없음(float dx,dy 그대로) + march() (정밀 1칸 마칭)
     — 이 프로젝트 알고리즘 안에서 근사가 최소인 상한선
  B) Q9.8 양자화 + march() (정밀 1칸 마칭)
     — A와 비교하면 "양자화 단독"의 기여를 분리
  C) Q9.8 양자화 + march_edt() (EDT 큰걸음)
     — B와 비교하면 "EDT 근사 단독"의 기여를 분리, 기존 echo_recompute_001과
       같은 조건이라 재현성 확인도 겸함(ESS가 23.4%대로 나와야 정상)

전부 같은 ground truth(bench/zero_frame_001.npz)와 같은 squash(1/2.2) 후처리를
씀 — gen_dgen_accuracy_test.py/gen_real_frame_test.py와 동일 규칙.

**A/B/C(march/march_edt 기반)는 견고한 결론**: 셋 다 ESS 23.4%로 동일 —
양자화도 EDT 근사도 원인이 아님이 확정됨(이 결론은 아래 D와 무관하게 유효).

**⚠️ D(RangeLibc의 ranges_pred 사용)는 신뢰 불가 — 2026-09-03 세션에서 발견**:
`ranges_pred`(zero_frame_001.npz)를 (500,60)/(60,500).T 두 가지로 reshape해봐도
서로 모순되는 결과가 나옴(전자는 359/500 파티클이 60빔 전부 똑같은 값=버그
의심, 후자는 march_edt와 상관계수가 0에 가까움=레이아웃도 다시 틀렸을 가능성).
이 필드를 만든 `ECHO_FRAME_DUMP` 임시 훅(2026-09-02 이어서11)은 이미
`git checkout --`로 원복되어 원본 캡처 코드를 다시 확인할 방법이 없음 — 즉
**이 필드의 정확한 배열 순서/의미를 검증할 수 없는 상태**. D 변형과 "63.5%와
완전히 일치했다"는 관측은 이 검증 안 된 데이터 위에 세워진 것이라 **확정된
결론으로 취급하면 안 됨** — 다음 세션에서 새로 검증된 캡처 훅으로 재확인 필요
(상세 경위는 progress.md 2026-09-03 항목)."""

import math

import numpy as np

from gen_sensor_model import MAX_RANGE_M, MAP_RESOLUTION_M, precompute_sensor_model_table, to_fixed_q
from gen_track_map import GRID_W, GRID_H, FRAC_W as RM_FRAC_W, load_occupancy, compute_edt_shift, march, march_edt

FRAME = '/home/ganghee/echo/bench/zero_frame_001.npz'
NUM_RAYS = 60
NUM_PARTICLES = 500
SQUASH = 1 / 2.2


def rankdata(a):
    order = np.argsort(a)
    ranks = np.empty_like(order, dtype=float)
    ranks[order] = np.arange(len(a))
    return ranks


def spearman(a, b):
    n = len(a)
    ra, rb = rankdata(a), rankdata(b)
    d2 = np.sum((ra - rb) ** 2)
    return 1 - 6 * d2 / (n * (n ** 3 - 1))


def ess_from_logw(logw):
    lw = logw - logw.max()
    w_raw = np.exp(lw)
    w_sq = np.power(w_raw, SQUASH)
    w_n = w_sq / w_sq.sum()
    return 1.0 / np.sum(w_n ** 2)


def compute_variant(particles, angles, obs_px, gx_arr, gy_arr, occ, shift, q,
                     quantize_dxdy, use_edt, label):
    logw = np.zeros(NUM_PARTICLES)
    for pidx in range(NUM_PARTICLES):
        if pidx % 100 == 0:
            print('  [%s] 진행 %d/%d' % (label, pidx, NUM_PARTICLES))
        theta = particles[pidx, 2]
        gx, gy = gx_arr[pidx], gy_arr[pidx]
        total = 0.0
        for bidx in range(NUM_RAYS):
            world_ang = theta + angles[bidx]
            dx, dy = math.cos(world_ang), math.sin(world_ang)
            if quantize_dxdy:
                dx = round(dx * 256) / 256
                dy = round(dy * 256) / 256
            if use_edt:
                dist, hit, _it = march_edt(occ, shift, gx, gy, dx, dy, 300)
            else:
                dist, hit = march(occ, gx, gy, dx, dy, 300)
            r = int(np.clip(round(obs_px[bidx]), 0, 300))
            total += q[r, dist] / 256.0   # 로그영역 실수로 누적(양자화 라운딩만 반영, 정수 오버플로 무관)
        logw[pidx] = total
    return logw


def main():
    d = np.load(FRAME)
    angles = d['angles']
    particles = d['particles']
    weights_zero = d['weights']
    origin = d['map_origin']
    res = float(d['map_resolution'])

    occ = load_occupancy('/home/ganghee/zero/src/track_assets/maps/changwon/map.pgm')
    shift = compute_edt_shift(occ)
    max_range_px = MAX_RANGE_M / MAP_RESOLUTION_M
    table = precompute_sensor_model_table(max_range_px)
    log_table = np.log(table)
    lo, hi = log_table.min(), log_table.max()
    int_bits = max(1, math.ceil(math.log2(max(abs(lo), abs(hi)) + 1))) + 1
    q = to_fixed_q(log_table, int_bits, 8)

    gx_arr = np.clip((particles[:, 0] - origin[0]) / res, 1, GRID_W - 2)
    gy_arr = np.clip((particles[:, 1] - origin[1]) / res, 1, GRID_H - 2)
    obs_px = d['obs'] / res

    # ZERO의 weight는 이미 squash 후 선형값이라 그대로 정규화만 하면 됨
    w_zero_n = weights_zero / weights_zero.sum()
    ess_zero = 1.0 / np.sum(w_zero_n ** 2)

    variants = [
        ('A: float dx,dy + march(정밀 1칸)', False, False),
        ('B: Q9.8 양자화 + march(정밀 1칸)', True, False),
        ('C: Q9.8 양자화 + march_edt(EDT 큰걸음)', True, True),
    ]

    print('ZERO 실측 ESS: %.1f%% (%.1f/%d)' % (100 * ess_zero / NUM_PARTICLES, ess_zero, NUM_PARTICLES))
    print('CORDIC+march_edt(기존, bench/cordic_recompute_001.npz) 참고값: ESS 23.5%%')
    print()

    results = {}
    for name, quant, edt in variants:
        logw = compute_variant(particles, angles, obs_px, gx_arr, gy_arr, occ, shift, q, quant, edt, name)
        ess = ess_from_logw(logw)
        sp = spearman(logw, weights_zero)
        results[name] = (ess, sp)
        print('%-40s ESS %5.1f%% (%.1f/%d)   Spearman %.4f'
              % (name, 100 * ess / NUM_PARTICLES, ess, NUM_PARTICLES, sp))

    # D: march/march_edt를 아예 안 쓰고 RangeLibc가 실제로 계산한 예측거리
    # (zero_frame_001.npz의 ranges_pred, 500x60)를 그대로 ECHO 테이블에 넣음 —
    # A/B/C가 전부 똑같이 나와서(양자화도 EDT도 원인 아님), "기대거리 계산
    # 자체(march 계열 vs RangeLibc)가 다른가"를 마지막으로 직접 확인.
    ranges_pred = d['ranges_pred'].reshape(NUM_PARTICLES, NUM_RAYS) / res
    logw_d = np.zeros(NUM_PARTICLES)
    for pidx in range(NUM_PARTICLES):
        total = 0.0
        for bidx in range(NUM_RAYS):
            dist = int(np.clip(round(ranges_pred[pidx, bidx]), 0, 300))
            r = int(np.clip(round(obs_px[bidx]), 0, 300))
            total += q[r, dist] / 256.0
        logw_d[pidx] = total
    ess_d = ess_from_logw(logw_d)
    sp_d = spearman(logw_d, weights_zero)
    print('%-40s ESS %5.1f%% (%.1f/%d)   Spearman %.4f  [⚠️ 신뢰 불가, 스크립트 상단 docstring 참고]'
          % ('D: RangeLibc 실제 ranges_pred + ECHO 테이블', 100 * ess_d / NUM_PARTICLES,
             ess_d, NUM_PARTICLES, sp_d))

    names = [v[0] for v in variants]
    ess_a, ess_b, ess_c = (results[n][0] for n in names)
    print()
    print('=== 분리 결과 ===')
    print('A->B (양자화 단독 기여):   ESS %.1f%% -> %.1f%% (delta %+.1f%%p)'
          % (100 * ess_a / NUM_PARTICLES, 100 * ess_b / NUM_PARTICLES,
             100 * (ess_b - ess_a) / NUM_PARTICLES))
    print('B->C (EDT 근사 단독 기여): ESS %.1f%% -> %.1f%% (delta %+.1f%%p)'
          % (100 * ess_b / NUM_PARTICLES, 100 * ess_c / NUM_PARTICLES,
             100 * (ess_c - ess_b) / NUM_PARTICLES))
    print('A->C (둘 다 합친 기여):    ESS %.1f%% -> %.1f%% (delta %+.1f%%p)'
          % (100 * ess_a / NUM_PARTICLES, 100 * ess_c / NUM_PARTICLES,
             100 * (ess_c - ess_a) / NUM_PARTICLES))

    np.savez('/home/ganghee/echo/bench/precision_ablation_001.npz',
             ess_zero=ess_zero,
             ess_a=ess_a, ess_b=ess_b, ess_c=ess_c, ess_d=ess_d,
             spearman_a=results[names[0]][1],
             spearman_b=results[names[1]][1],
             spearman_c=results[names[2]][1],
             spearman_d=sp_d)


if __name__ == '__main__':
    main()
