#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cocotb 테스트 — arbiter8.v(전국AI반도체경진대회 AER 프로젝트에서
재사용한 8-way round-robin arbiter, 이 BRAM 공유 아키텍처의 핵심 부품).
지금까지는 particle_scorer_oct_arb 안에서 "간접적으로만"(실제 트래픽을
통해) 검증됐음 — 여기선 arbiter 자체를 무작위 요청 패턴으로 직접 스트레스
테스트한다: 매 클럭 안전성 불변식(최대 1개만 승인, 승인은 항상 요청
부분집합, 요청 있으면 승인도 있어야 함)과, 계속 요청하는 쪽이 절대
굶지 않는지(starvation) 확인.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge


def popcount(x):
    return bin(x).count("1")


@cocotb.test()
async def test_arbiter8_safety_random(dut):
    """무작위 req 패턴(매 클럭 새로 뽑음, 0000_0000~1111_1111 균일)을
    2000클럭 동안 흘리면서 매 클럭 세 가지 안전성 불변식을 확인:
      1) gnt는 항상 최대 1비트만 선다(동시에 두 곳에 승인 금지)
      2) gnt가 선 비트는 반드시 req에서도 선 비트여야 함(요청 안 한 곳에
         승인 금지)
      3) req가 하나라도 있으면 gnt도 반드시 하나는 있어야 함(요청 있는데
         아무도 승인 못 받는 상황 금지 — round-robin이 멈추지 않는지)
    """
    random.seed(20260902)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    dut.rst.value = 1
    dut.req.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)

    N = 2000
    viol_multi = 0
    viol_subset = 0
    viol_noprogress = 0

    for i in range(N):
        req = random.randint(0, 255)
        dut.req.value = req
        await RisingEdge(dut.clk)
        gnt = int(dut.gnt.value)

        if popcount(gnt) > 1:
            viol_multi += 1
            if viol_multi <= 5:
                cocotb.log.error("cycle %d: gnt=0x%02x has >1 bit set (req=0x%02x)" % (i, gnt, req))
        if (gnt & ~req) != 0:
            viol_subset += 1
            if viol_subset <= 5:
                cocotb.log.error("cycle %d: gnt=0x%02x not subset of req=0x%02x" % (i, gnt, req))
        if req != 0 and gnt == 0:
            viol_noprogress += 1
            if viol_noprogress <= 5:
                cocotb.log.error("cycle %d: req=0x%02x but gnt=0 (no progress)" % (i, req))

    cocotb.log.info(
        "arbiter8 safety(%d cycles): multi-grant 위반 %d, subset 위반 %d, no-progress 위반 %d"
        % (N, viol_multi, viol_subset, viol_noprogress)
    )
    assert viol_multi == 0, "%d cycles에서 동시에 2곳 이상 승인됨" % viol_multi
    assert viol_subset == 0, "%d cycles에서 요청 안 한 곳에 승인됨" % viol_subset
    assert viol_noprogress == 0, "%d cycles에서 요청 있는데 승인 없음" % viol_noprogress


@cocotb.test()
async def test_arbiter8_no_starvation_full_load(dut):
    """8개 다 항상 요청(req=8'hFF 고정) — 진짜 round-robin이면 64클럭
    (8라운드) 동안 각자 정확히 8번씩 승인받아야 함(완벽하게 균등)."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    dut.rst.value = 1
    dut.req.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)

    dut.req.value = 0xFF
    counts = [0] * 8
    ROUNDS = 8
    CYCLES = ROUNDS * 8

    for _ in range(CYCLES):
        await RisingEdge(dut.clk)
        gnt = int(dut.gnt.value)
        for b in range(8):
            if gnt & (1 << b):
                counts[b] += 1

    cocotb.log.info("arbiter8 full-load %d클럭(=%d라운드) 승인 분포: %s" % (CYCLES, ROUNDS, counts))
    for b in range(8):
        assert counts[b] == ROUNDS, (
            "요청자 %d가 %d클럭 동안 %d번만 승인됨(기대 %d번, 완벽한 라운드로빈이면 정확히 일치해야 함)"
            % (b, CYCLES, counts[b], ROUNDS)
        )


@cocotb.test()
async def test_arbiter8_no_starvation_with_dropout(dut):
    """더 현실적인 시나리오: 매 클럭 각 요청자가 独립적으로 70% 확률로만
    요청(무작위 dropout, 균일분포 아님) — 그래도 "계속 요청 중인" 요청자가
    임의로 오래 굶지 않는지 확인(연속 대기 클럭 수 상한 체크)."""
    random.seed(555)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    dut.rst.value = 1
    dut.req.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)

    N = 3000
    wait_since_grant = [0] * 8   # 각 요청자가 "요청 중인데 아직 승인 못 받은" 연속 클럭 수
    max_wait = [0] * 8

    for i in range(N):
        req_bits = [1 if random.random() < 0.7 else 0 for _ in range(8)]
        req = sum(b << k for k, b in enumerate(req_bits))
        dut.req.value = req
        await RisingEdge(dut.clk)
        gnt = int(dut.gnt.value)

        for b in range(8):
            if req_bits[b]:
                if gnt & (1 << b):
                    wait_since_grant[b] = 0
                else:
                    wait_since_grant[b] += 1
                    max_wait[b] = max(max_wait[b], wait_since_grant[b])
            else:
                wait_since_grant[b] = 0  # 요청 취소하면 대기 카운트도 리셋(굶주림 아님)

    cocotb.log.info("arbiter8 dropout(%d cycles, 요청확률70%%) 요청자별 최대 연속대기: %s" % (N, max_wait))
    # 8명이 요청확률 0.7로 경쟁하면 이론상 최악에도 수십 클럭 안쪽이어야
    # 정상(라운드로빈은 요청자가 적을수록 대기가 짧아짐) — 임의로 넉넉하게
    # 100클럭을 "무한 굶주림 의심" 기준으로 잡음.
    STARVE_THRESHOLD = 100
    for b in range(8):
        assert max_wait[b] < STARVE_THRESHOLD, (
            "요청자 %d가 계속 요청 중인데 %d클럭 연속으로 승인 못 받음(굶주림 의심, 기준 %d)"
            % (b, max_wait[b], STARVE_THRESHOLD)
        )
