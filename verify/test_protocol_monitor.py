#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cocotb 프로토콜 모니터 — particle_scorer_dgen_arb.v의 req/gnt(공유
table_mem 포트 중재)와 beam_done/particle_done(빔/파티클 완료 펄스)
핸드셰이크가 인터페이스 계약을 매 클럭 지키는지 자동 검증한다.

지금까지의 cocotb 테스트들(test_particle_scorer_dgen_arb.py 등)은
"최종 weight_o 값이 정답과 맞는가"만 봤음 — 그 값이 맞으려면 프로토콜이
사실 지켜져야 하니 간접적으로는 검증됐지만, "왜 맞는지"(타이밍 자체가
계약을 지키는지)를 직접 보여주는 건 이번이 처음. gnt를 항상 즉시 주지
않고 무작위 지연(0~3클럭)을 줘서 req가 실제로 gnt를 기다리는 상황을
만든 뒤, 매 클럭 아래 불변식을 확인:

  1. beam_done은 항상 정확히 1클럭짜리 펄스(연속 2클럭 하이 금지)
  2. particle_done도 동일(1클럭 펄스)
  3. req가 1이고 그 클럭에 gnt도 1이면, **바로 다음 클럭엔 req가 반드시
     0**이어야 함(승인받은 요청을 계속 들고 있으면 안 됨 — 중재기가
     "요청 있으면 승인"만 보고 매 클럭 재중재하므로, req가 안 내려가면
     같은 요청이 중복 승인되는 것처럼 보일 수 있음)
  4. particle_start~particle_done 한 사이클 동안 beam_done 펄스 개수가
     정확히 NUM_RAYS(60)번이어야 함(빔을 하나도 안 빼먹거나 더 세지
     않는지 — 데드락 회귀 테스트가 "weight 정확성"으로 간접 확인하던
     것을 "펄스 개수"로 직접 확인)

weight_o 정확성은 test_particle_scorer_dgen_arb.py가 이미 담당하므로
여기선 안 봄 — table_data는 프로토콜에 영향 없는 더미 상수만 흘림."""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

NUM_RAYS = 60
MAX_CYCLES = 30000


class ProtocolMonitor:
    def __init__(self, dut):
        self.dut = dut
        self.beam_done_violations = 0
        self.particle_done_violations = 0
        self.req_gnt_violations = 0
        self.beam_done_count = 0
        self._prev_beam_done = 0
        self._prev_particle_done = 0
        self._prev_req_and_gnt = 0

    def sample(self):
        beam_done = int(self.dut.beam_done.value)
        particle_done = int(self.dut.particle_done.value)
        req = int(self.dut.req.value)
        gnt = int(self.dut.gnt.value)

        if beam_done and self._prev_beam_done:
            self.beam_done_violations += 1
            cocotb.log.error("beam_done이 2클럭 연속 하이(펄스 규칙 위반)")
        if particle_done and self._prev_particle_done:
            self.particle_done_violations += 1
            cocotb.log.error("particle_done이 2클럭 연속 하이(펄스 규칙 위반)")
        if self._prev_req_and_gnt and req:
            self.req_gnt_violations += 1
            cocotb.log.error("gnt 받은 다음 클럭에도 req가 여전히 1(승인된 요청을 안 내림)")
        if beam_done:
            self.beam_done_count += 1

        self._prev_beam_done = beam_done
        self._prev_particle_done = particle_done
        self._prev_req_and_gnt = req and gnt


async def gnt_driver(dut):
    """req가 뜨면 무작위 0~3클럭 지연 후 1클럭만 gnt를 준다(진짜 중재기처럼
    "요청 즉시 승인"이 아닌 상황을 만들어 req/gnt 타이밍 계약을 실제로
    시험). 대기 중엔 gnt=0."""
    while True:
        await RisingEdge(dut.clk)
        if dut.req.value:
            for _ in range(random.randint(0, 3)):
                dut.gnt.value = 0
                await RisingEdge(dut.clk)
            dut.gnt.value = 1
            await RisingEdge(dut.clk)
            dut.gnt.value = 0
        else:
            dut.gnt.value = 0


@cocotb.test()
async def test_protocol_invariants(dut):
    random.seed(20260902)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    dut.rst_n.value = 0
    dut.particle_start.value = 0
    dut.beam_start.value = 0
    dut.x0.value = 0
    dut.y0.value = 0
    dut.theta_raw.value = 0
    dut.r_obs.value = 0
    dut.table_data.value = 100
    dut.gnt.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    mon = ProtocolMonitor(dut)
    cocotb.start_soon(gnt_driver(dut))

    async def monitor_loop():
        while True:
            await RisingEdge(dut.clk)
            mon.sample()

    cocotb.start_soon(monitor_loop())

    # 실제 changwon 트랙 내부 자유공간 좌표(200,80) — ray_march_edt가
    # 정상적으로 동작할 수 있는 위치, x0/y0/theta_raw 값 자체는 이 테스트의
    # 관심사가 아님(프로토콜만 봄, weight_o 정확성은 다른 테스트가 담당)
    dut.x0.value = 200 << 8
    dut.y0.value = 80 << 8
    dut.theta_raw.value = 0

    dut.particle_start.value = 1
    await RisingEdge(dut.clk)
    dut.particle_start.value = 0

    for i in range(NUM_RAYS):
        for _ in range(random.randint(0, 5)):
            await RisingEdge(dut.clk)
        dut.r_obs.value = 50
        dut.beam_start.value = 1
        await RisingEdge(dut.clk)
        dut.beam_start.value = 0

        cycles = 0
        while not dut.beam_done.value:
            await RisingEdge(dut.clk)
            cycles += 1
            if cycles > MAX_CYCLES:
                raise TimeoutError("beam %d: beam_done never asserted" % i)

    cycles = 0
    while not dut.particle_done.value:
        await RisingEdge(dut.clk)
        cycles += 1
        if cycles > MAX_CYCLES:
            raise TimeoutError("particle_done never asserted")
    await RisingEdge(dut.clk)

    cocotb.log.info(
        "protocol monitor: beam_done pulses=%d(기대 %d), "
        "beam_done 위반=%d, particle_done 위반=%d, req/gnt 위반=%d"
        % (mon.beam_done_count, NUM_RAYS, mon.beam_done_violations,
           mon.particle_done_violations, mon.req_gnt_violations)
    )
    assert mon.beam_done_count == NUM_RAYS, (
        "beam_done 펄스 %d개(기대 %d개) — 빔을 빼먹었거나 중복 카운트됨"
        % (mon.beam_done_count, NUM_RAYS)
    )
    assert mon.beam_done_violations == 0
    assert mon.particle_done_violations == 0
    assert mon.req_gnt_violations == 0
