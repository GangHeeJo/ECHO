#!/usr/bin/env python3
"""ECHO 보드 호스트: 실제 ZERO 프레임(파티클 500개)을 UART로 보내고, 보드 결과를
비트 정확 파이썬 모델(cordic_logw)과 비교한다.

  python echo_host.py --port COM5            # 보드 실행
  python echo_host.py --gen-sim 16           # iverilog 테스트벤치 입력/정답 hex 생성
"""
import argparse
import json
import os
import struct
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BAUD = 921600
CLK_HZ = 70e6


def load_frame(n=None):
    d = json.load(open(os.path.join(HERE, 'frame001.json')))
    parts = d['particles'][:n] if n else d['particles']
    return d['r'], parts


def build_frame(r, parts):
    b = bytearray(b'S') + struct.pack('<H', len(parts))
    for v in r:
        b += struct.pack('<H', v)
    for x, y, th, _ in parts:
        for v in (x, y, th):
            b += (v & 0xFFFFFF).to_bytes(3, 'little')
    return bytes(b)


def s24(v):
    return v - (1 << 24) if v & 0x800000 else v


def gen_sim(n):
    r, parts = load_frame(n)
    fr = build_frame(r, parts)
    with open(os.path.join(HERE, 'sim_tx.hex'), 'w') as f:
        f.write(''.join('%02x\n' % c for c in fr))
    with open(os.path.join(HERE, 'sim_exp.hex'), 'w') as f:
        f.write(''.join('%06x\n' % (p[3] & 0xFFFFFF) for p in parts))
    print('sim: %d particles, %d bytes' % (len(parts), len(fr)))


def run_board(port, n, repeat):
    import serial
    r, parts = load_frame(n)
    fr = build_frame(r, parts)
    exp = [p[3] for p in parts]
    with serial.Serial(port, BAUD, timeout=10) as ser:
        ser.reset_input_buffer()
        for it in range(repeat):
            t0 = time.perf_counter()
            ser.write(fr)
            hdr = ser.read(5)
            body = ser.read(3 * len(parts))
            t1 = time.perf_counter()
            assert len(hdr) == 5 and hdr[0] == ord('R'), 'bad header: %r' % hdr
            assert len(body) == 3 * len(parts), 'short body: %d' % len(body)
            cyc = struct.unpack('<I', hdr[1:5])[0]
            got = [s24(int.from_bytes(body[3 * i:3 * i + 3], 'little')) for i in range(len(parts))]
            bad = [i for i in range(len(parts)) if got[i] != exp[i]]
            simf = os.path.join(HERE, 'sim_got.txt')
            if os.path.exists(simf):
                sim = [int(l) for l in open(simf)][1:]
                if len(sim) == len(got):
                    print('  vs RTL simulation: %d/%d bit-exact' % (sum(a == b for a, b in zip(got, sim)), len(got)))
            print('run %d: particles=%d  vs python model: %d/%d  compute=%d cycles = %.3f ms @70MHz  '
                  'uart round trip=%.1f ms  (tx %d B, rx %d B)'
                  % (it, len(parts), len(parts) - len(bad), len(parts), cyc, cyc / CLK_HZ * 1e3,
                     (t1 - t0) * 1e3, len(fr), 5 + len(body)))
            for i in bad[:10]:
                print('  MISMATCH p%d: board %d, expected %d' % (i, got[i], exp[i]))
        return cyc, bad, got


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('-n', type=int, default=None, help='파티클 수(기본 500)')
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--gen-sim', type=int, metavar='N')
    a = ap.parse_args()
    if a.gen_sim:
        gen_sim(a.gen_sim)
    else:
        run_board(a.port, a.n, a.repeat)
