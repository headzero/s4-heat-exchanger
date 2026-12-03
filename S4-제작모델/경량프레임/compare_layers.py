"""S4 balanced, dry counterflow and illustrative supply-path fan operating point.

Run: python3 compare_layers.py --rpm 2000 --external-pa 5 --local-k 4
External loss is a linear scenario allowance at 10 m³/h for the filter/duct;
local K sums unmeasured turns, ports and header losses using core lane velocity.
These are editable assumptions. Do not add them again to a measured total.
"""
import argparse
from bisect import bisect_right
from math import pi

# v0.4 common tray dimensions and exposed floor areas, also used for the
# opened frame if its air passage and separating membrane are preserved.
PITCH = 4.2  # mm
LANE = 43.04e-3
SPLITTER = 1.2e-3
RADIUS = (LANE + SPLITTER) / 2
BANK = RADIUS + LANE / 2
LENGTH = 5 * (.220 - 2 * BANK) + 2 * BANK + 4 * pi * RADIUS
SECTION = 158.192e-6  # m², actual straight cross-section of one tray
THIN_AREA = 39415.111e-6  # m² per exchange interface
FOOT_AREA = 3862.054e-6
RHO, CP, MU, AIR_K, PLA_K = 1.2, 1006., 1.81e-5, .026, .16

# Visually plotted ARCTIC P12 Pro LN 2000 RPM P-Q curve, sampled from PDF
# vector path at the stated CFM values. Manufacturer data for the complete fan:
# https://support.arctic.de/products/p12-pro-pst-ln/techdocs/P12%20Pro%20LN%20Series%202000RPM%20PQ%20Curve.pdf
CFM = (*range(0, 49, 4), 48.3)
MM_WATER = (3.477, 3.142, 2.806, 2.473, 2.146, 1.832, 1.572, 1.418,
            1.288, 1.053, .675, .343, .024, 0.)
CFM_TO_M3H = 1.6990108


def conductance(gap, thickness):
    h = 7.54 * AIR_K / (2 * gap)  # fully developed, uniform-temperature plates
    return 1 / (2 / h + thickness / PLA_K)


def thermal(layers, q):
    ua = (layers - 1) * (THIN_AREA * conductance(.0038, .0004)
                          + FOOT_AREA * conductance(.0036, .0006))
    capacity = RHO * CP * q / 3600  # equal supply/exhaust capacity rates
    return ua / (ua + capacity)


def losses(layers, q, external_pa, local_k):
    speed = q / 3600 / (layers / 2 * SECTION)
    gap, half_lane = .0038, (LANE - SPLITTER) / 2
    friction = 12 * MU * LENGTH * speed / (gap**2 * (1 - .63 * gap / half_lane))
    local = local_k * RHO * speed**2 / 2
    return friction, friction + local + external_pa * q / 10


def fan_pressure(q, rpm):
    ratio = rpm / 2000  # affinity-law estimate away from the published speed
    x = q / (ratio * CFM_TO_M3H)
    if x >= CFM[-1]:
        return 0.
    i = bisect_right(CFM, x) - 1
    span = (x - CFM[i]) / (CFM[i + 1] - CFM[i])
    p = MM_WATER[i] + span * (MM_WATER[i + 1] - MM_WATER[i])
    return 9.80665 * ratio**2 * p


def operating_flow(layers, rpm, external_pa, local_k):
    low, high = 0., CFM[-1] * CFM_TO_M3H * rpm / 2000
    for _ in range(60):
        mid = (low + high) / 2
        if fan_pressure(mid, rpm) > losses(layers, mid, external_pa, local_k)[1]:
            low = mid
        else:
            high = mid
    return (low + high) / 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flow', type=float, default=10., help='fixed per-stream m³/h')
    parser.add_argument('--rpm', type=float, default=2000.)
    parser.add_argument('--external-pa', type=float, default=5.)
    parser.add_argument('--local-k', type=float, default=4.)
    args = parser.parse_args()
    if not (args.flow > 0 and 450 <= args.rpm <= 2000 and
            args.external_pa >= 0 and args.local_k >= 0):
        parser.error('flow > 0, RPM 450..2000 and nonnegative loss allowances required')
    print('Per-stream Q, OAT 0°C, extract 20°C; equal thermal flow rates.')
    print(f'Fixed Q={args.flow:g} m³/h; same speed={args.rpm:g} RPM; '
          f'external={args.external_pa:g} Pa at 10 m³/h; K={args.local_k:g}')
    print('layers | stack mm | interface m² | fixed-Q eff%, Ts °C, core/total Pa '
          '| same-RPM Q, eff%, Ts °C')
    for layers in [40, 30, 28]:
        fixed = thermal(layers, args.flow)
        core, total = losses(layers, args.flow, args.external_pa, args.local_k)
        q = operating_flow(layers, args.rpm, args.external_pa, args.local_k)
        running = thermal(layers, q)
        area = (layers - 1) * (THIN_AREA + FOOT_AREA)
        print(f'{layers:6} | {layers*PITCH:8.1f} | {area:12.3f} | '
              f'{100*fixed:5.1f} {20*fixed:5.2f} {core:6.2f}/{total:.2f} | '
              f'{q:6.2f} {100*running:5.1f} {20*running:5.2f}')


if __name__ == '__main__':
    main()
