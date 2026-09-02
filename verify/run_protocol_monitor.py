#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""particle_scorer_dgen_arb.v req/gnt·beam_done/particle_done 프로토콜
모니터 실행기.
  ~/zero/.venv/bin/python3 verify/run_protocol_monitor.py
"""

import os

from cocotb_tools.runner import get_runner

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RTL_DIR = os.path.join(THIS_DIR, '..', 'rtl')

SOURCES = [
    'angle_wrap.v', 'cordic_sincos.v', 'cordic_sincos_full.v',
    'direction_gen.v', 'theta_wrap.v', 'ray_march_edt.v', 'addr_gen.v',
    'sensor_pe.v', 'particle_scorer_dgen_arb.v',
]


def main():
    runner = get_runner('icarus')
    runner.build(
        sources=[os.path.join(RTL_DIR, f) for f in SOURCES],
        hdl_toplevel='particle_scorer_dgen_arb',
        build_dir=os.path.join(THIS_DIR, 'sim_build', 'protocol_monitor'),
        always=True,
        timescale=('1ns', '1ps'),
    )
    runner.test(
        hdl_toplevel='particle_scorer_dgen_arb',
        test_module='test_protocol_monitor',
        test_dir=THIS_DIR,
        results_xml='results_protocol_monitor.xml',
    )


if __name__ == '__main__':
    main()
