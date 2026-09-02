#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cocotb 랜덤화 회귀 테스트 — direction_gen.v(CORDIC 기반 방향생성기,
angle_wrap+cordic_sincos_full+beam_angle_rom을 묶은 조각). 지금까지
CORDIC 정확도는 tools/gen_dgen_accuracy_test.py로 500파티클x60빔을
"실측 hex 데이터 기준"으로만 확인했었음(정답지가 고정) — 여기선 theta_i/
beam_id를 매 실행마다 무작위로 뽑아서(전체 각도 범위+quadrant-fold
경계까지) direction_gen.v를 직접 두드린다.

golden model은 tools/gen_dgen_accuracy_test.py의 cordic_core/cordic_full과
비트 단위로 동일한 로직을 이 파일에 자체 포함(다른 cocotb 테스트들과
같은 스타일 — 외부 tools/ import 없이 self-contained)."""

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, with_timeout

# ── cordic_sincos.v와 동일 상수(Q1.16, W=18) ────────────────────────────
N_ITER = 16
W_CORE = 18
X0 = 39797
ATANS = [int(round(math.atan(2.0 ** (-i)) * (1 << 16))) for i in range(N_ITER)]

# ── cordic_sincos_full.v와 동일 상수(Q3.16, W=19) ───────────────────────
W_EXT = 19
PI_CONST = 205887
PI_HALF_CONST = 102944

# ── angle_wrap.v와 동일 상수(W_SUM=20) ──────────────────────────────────
TWO_PI = 411775

NUM_RAYS = 60
MAX_CYCLES = 200  # direction_gen 1회는 ~20클럭이면 끝남, 넉넉하게 상한


def sign_extend(v, width):
    if v >= (1 << (width - 1)):
        v -= (1 << width)
    return v


def trunc(v, width):
    return v & ((1 << width) - 1)


def cordic_core(theta_i_raw):
    x, y = X0, 0
    z = sign_extend(theta_i_raw, W_CORE)
    for i in range(N_ITER):
        xs, ys = sign_extend(x, W_CORE), sign_extend(y, W_CORE)
        x_shift, y_shift = xs >> i, ys >> i
        if z < 0:
            x_next, y_next, z_next = xs + y_shift, ys - x_shift, z + ATANS[i]
        else:
            x_next, y_next, z_next = xs - y_shift, ys + x_shift, z - ATANS[i]
        x, y = trunc(x_next, W_CORE), trunc(y_next, W_CORE)
        z = sign_extend(trunc(z_next, W_CORE), W_CORE)
    return sign_extend(x, W_CORE), sign_extend(y, W_CORE)


def cordic_full(theta_raw_ext):
    theta = sign_extend(theta_raw_ext, W_EXT)
    abs_theta = -theta if theta < 0 else theta
    fold = abs_theta > PI_HALF_CONST
    reduced = (PI_CONST - abs_theta) if fold else abs_theta
    core_cos, core_sin = cordic_core(trunc(reduced, W_CORE))
    cos_ext = -core_cos if fold else core_cos
    sin_ext = -core_sin if (theta < 0) else core_sin
    return cos_ext, sin_ext


def angle_wrap(theta_a, theta_b):
    s = sign_extend(theta_a, W_EXT) + sign_extend(theta_b, W_EXT)
    if s > PI_CONST:
        s -= TWO_PI
    elif s < -PI_CONST:
        s += TWO_PI
    return trunc(s, W_EXT)


def expected_dxdy(theta_i, beam_angle):
    world = angle_wrap(theta_i, beam_angle)
    cos_c, sin_c = cordic_full(world)
    dx = sign_extend(trunc(cos_c >> 8, 18), 18)
    dy = sign_extend(trunc(sin_c >> 8, 18), 18)
    return dx, dy


def read_beam_angles():
    with open("beam_angles.hex") as f:
        return [int(line.strip(), 16) for line in f if line.strip()]


async def run_one(dut, theta_i, beam_id):
    dut.theta_i.value = theta_i & ((1 << W_EXT) - 1)
    dut.beam_id.value = beam_id
    dut.start.value = 1
    await RisingEdge(dut.clk)
    dut.start.value = 0

    cycles = 0
    while not dut.done.value:
        await RisingEdge(dut.clk)
        cycles += 1
        if cycles > MAX_CYCLES:
            raise TimeoutError("direction_gen done never asserted")

    dx = sign_extend(int(dut.dx_o.value), 18)
    dy = sign_extend(int(dut.dy_o.value), 18)
    await RisingEdge(dut.clk)
    return dx, dy


@cocotb.test()
async def test_direction_gen_random(dut):
    """theta_i(전체 [-pi,pi] 범위, quadrant-fold 경계 포함)와 beam_id를
    무작위로 300케이스 뽑아서 dx,dy가 golden model과 정확히 일치하는지 확인.
    """
    random.seed(20260902)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    beam_angles = read_beam_angles()

    dut.rst_n.value = 0
    dut.start.value = 0
    dut.theta_i.value = 0
    dut.beam_id.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    # 경계 케이스: 0, +-pi, +-pi/2(사분면 접기 경계), beam 0/59
    boundary_thetas = [0, PI_CONST, -PI_CONST, PI_HALF_CONST, -PI_HALF_CONST,
                        PI_HALF_CONST + 1, -PI_HALF_CONST - 1]
    cases = [(t, b) for t in boundary_thetas for b in (0, 59)]
    cases += [(random.randint(-PI_CONST, PI_CONST), random.randint(0, NUM_RAYS - 1))
              for _ in range(300)]

    fails = 0
    for theta_i, beam_id in cases:
        got = await with_timeout(run_one(dut, theta_i, beam_id), MAX_CYCLES * 10, "ns")
        exp = expected_dxdy(theta_i, beam_angles[beam_id])
        if got != exp:
            fails += 1
            cocotb.log.error(
                "theta_i=%d beam_id=%d: got=%s expected=%s" % (theta_i, beam_id, got, exp)
            )

    cocotb.log.info("direction_gen random(%d cases): %d 실패" % (len(cases), fails))
    assert fails == 0, "%d/%d cases mismatched" % (fails, len(cases))
