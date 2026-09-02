#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""direction_gen.v cocotb 테스트 실행기.
  ~/zero/.venv/bin/python3 verify/run_direction_gen.py
"""

import os

from cocotb_tools.runner import get_runner

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RTL_DIR = os.path.join(THIS_DIR, '..', 'rtl')


def main():
    runner = get_runner('icarus')
    runner.build(
        sources=[
            os.path.join(RTL_DIR, 'angle_wrap.v'),
            os.path.join(RTL_DIR, 'cordic_sincos.v'),
            os.path.join(RTL_DIR, 'cordic_sincos_full.v'),
            os.path.join(RTL_DIR, 'direction_gen.v'),
        ],
        hdl_toplevel='direction_gen',
        build_dir=os.path.join(THIS_DIR, 'sim_build', 'direction_gen'),
        always=True,
        timescale=('1ns', '1ps'),
    )
    runner.test(
        hdl_toplevel='direction_gen',
        test_module='test_direction_gen',
        test_dir=THIS_DIR,
        results_xml='results_direction_gen.xml',
    )


if __name__ == '__main__':
    main()
