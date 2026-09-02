#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ray_march_edt.v 경계조건 cocotb 테스트 실행기 — 8x8 합성 지도,
MAX_STEPS=3(이 테스트 전용, 실제 스펙 300과 다름 — max-range 경로를
작은 지도 안에서도 재현하기 위해 파라미터로 축소).
  ~/zero/.venv/bin/python3 verify/run_ray_march_edt_boundary.py
"""

import os

from cocotb_tools.runner import get_runner

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RTL_DIR = os.path.join(THIS_DIR, '..', 'rtl')


def main():
    runner = get_runner('icarus')
    runner.build(
        sources=[os.path.join(RTL_DIR, 'ray_march_edt.v')],
        hdl_toplevel='ray_march_edt',
        parameters={
            'GRID_W': 8,
            'GRID_H': 8,
            'MAX_STEPS': 3,
            'OCC_FILE': '"boundary_occ.hex"',
            'EDT_FILE': '"boundary_edt_shift.hex"',
        },
        build_dir=os.path.join(THIS_DIR, 'sim_build', 'ray_march_edt_boundary'),
        always=True,
        timescale=('1ns', '1ps'),
    )
    runner.test(
        hdl_toplevel='ray_march_edt',
        test_module='test_ray_march_edt_boundary',
        test_dir=THIS_DIR,
        results_xml='results_ray_march_edt_boundary.xml',
    )


if __name__ == '__main__':
    main()
