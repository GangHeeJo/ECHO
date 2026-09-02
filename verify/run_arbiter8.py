#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""arbiter8.v cocotb 테스트 실행기.
  ~/zero/.venv/bin/python3 verify/run_arbiter8.py
"""

import os

from cocotb_tools.runner import get_runner

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
RTL_DIR = os.path.join(THIS_DIR, '..', 'rtl')


def main():
    runner = get_runner('icarus')
    runner.build(
        sources=[os.path.join(RTL_DIR, 'arbiter8.v')],
        hdl_toplevel='arbiter8',
        build_dir=os.path.join(THIS_DIR, 'sim_build', 'arbiter8'),
        always=True,
        timescale=('1ns', '1ps'),
    )
    runner.test(
        hdl_toplevel='arbiter8',
        test_module='test_arbiter8',
        test_dir=THIS_DIR,
        results_xml='results_arbiter8.xml',
    )


if __name__ == '__main__':
    main()
