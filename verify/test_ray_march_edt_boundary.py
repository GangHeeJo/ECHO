#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cocotb 경계조건 테스트 — ray_march_edt.v. 기존 tb/tb_ray_march_edt.v는
실제 changwon 트랙(400x160)에서 "중앙에서 벽까지" 6가지 시나리오만 검증
했음 — 여긴 그 트랙에선 우연히 한 번도 안 걸렸을 수 있는 경계 로직 자체
(out_of_bounds 판정, MAX_STEPS 소진)를 직접 노린다.

전용 합성 지도(8x8, 전부 free, EDT shift 전부 0)를 새로 만들어 씀
(boundary_occ.hex/boundary_edt_shift.hex, 이 파일과 함께 생성) — 실제
트랙 지도로는 "지도 가장자리에서 자유공간인 채로 바로 경계 밖으로 나가는"
케이스나 "MAX_STEPS 전에 절대 안 부딪히는" 케이스를 원하는 자리에 정확히
배치하기 어려움. MAX_STEPS도 이 테스트 전용으로 3으로 줄여서(run_ray_march_edt_
boundary.py의 parameters) 8칸짜리 작은 지도 안에서도 "벽/경계 다 안 만나고
그냥 스텝 소진" 상황을 재현한다."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, with_timeout

FRAC_W = 8
FIXED = 1 << FRAC_W  # 1.0을 Q10.8로

MAX_CYCLES = 200


async def run_one(dut, x0, y0, dx, dy):
    dut.x0.value = x0 & 0x3FFFF
    dut.y0.value = y0 & 0x3FFFF
    dut.dx.value = dx & 0x3FFFF
    dut.dy.value = dy & 0x3FFFF
    dut.start.value = 1
    await RisingEdge(dut.clk)
    dut.start.value = 0

    cycles = 0
    while not dut.done.value:
        await RisingEdge(dut.clk)
        cycles += 1
        if cycles > MAX_CYCLES:
            raise TimeoutError("ray_march_edt done never asserted")

    dist = int(dut.dist_o.value)
    hit = int(dut.hit_o.value)
    await RisingEdge(dut.clk)
    return dist, hit


@cocotb.test()
async def test_ray_march_edt_boundary_cases(dut):
    """8x8 전부-free 합성 지도(MAX_STEPS=3, 이 테스트 빌드 전용 파라미터)에서:
      A~D: 지도 가장자리 자유칸에서 바깥 방향으로 쏘면 딱 1스텝 만에
           out_of_bounds로 걸려야 함(진짜 지도 밖으로 벗어나는 것 — 지도에
           그려진 벽이 아니라 "지도 자체의 경계"를 감지하는 별개 코드경로)
      E: 모서리에서 대각선으로 나가도 동일하게 1스텝
      F: 아예 지도 밖(x_int=-1)에서 시작하면 스텝 한 번도 안 가고 즉시
         hit(dist=0) — 시작점 자체가 이미 out_of_bounds인 방어 로직 확인
      G: 지도 중앙(경계에서 충분히 먼)에서 쏘면 MAX_STEPS(3) 안에 벽도
         경계도 안 만나서 hit=0, dist=MAX_STEPS로 끝나야 함(max-range)
    """
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    dut.rst_n.value = 0
    dut.start.value = 0
    dut.x0.value = 0
    dut.y0.value = 0
    dut.dx.value = 0
    dut.dy.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    cases = {
        "A_left_edge":   ((0 * FIXED, 4 * FIXED, -1 * FIXED, 0), (1, 1)),
        "B_right_edge":  ((7 * FIXED, 4 * FIXED, 1 * FIXED, 0), (1, 1)),
        "C_top_edge":    ((4 * FIXED, 0 * FIXED, 0, -1 * FIXED), (1, 1)),
        "D_bottom_edge": ((4 * FIXED, 7 * FIXED, 0, 1 * FIXED), (1, 1)),
        "E_corner_diag": ((0, 0, -181, -181), (1, 1)),
        "F_start_oob":   ((-1 * FIXED, 4 * FIXED, 1 * FIXED, 0), (0, 1)),
        "G_max_range":   ((3 * FIXED, 3 * FIXED, 1 * FIXED, 0), (3, 0)),
    }

    fails = 0
    for name, (args, expected) in cases.items():
        got = await with_timeout(run_one(dut, *args), MAX_CYCLES * 10, "ns")
        if got != expected:
            fails += 1
            cocotb.log.error("%s: got(dist,hit)=%s expected=%s" % (name, got, expected))
        else:
            cocotb.log.info("%s: (dist,hit)=%s OK" % (name, got))

    assert fails == 0, "%d/%d boundary cases mismatched" % (fails, len(cases))
