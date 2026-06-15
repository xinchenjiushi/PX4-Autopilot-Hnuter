#!/usr/bin/env python3
"""Generate the paper-consistent HNUTER jerk-level LQRI gain.

The state order follows Allenspach et al. Eq. (21)/(44):

  [position_error, position_error_integral, velocity_error,
   acceleration_error, attitude_error, attitude_error_integral,
   angular_velocity_error, angular_acceleration_error]

Each entry is three dimensional, giving a 24-state system. The virtual input is
the three linear and three angular jerk corrections. Q and R default to Table 5.
"""

import argparse
import sys

import numpy as np


STATE_BLOCKS = 8
BLOCK_SIZE = 3
STATE_SIZE = STATE_BLOCKS * BLOCK_SIZE
INPUT_SIZE = 6


def build_error_dynamics():
    """Return the Eq. (44) continuous-time A and B matrices."""
    a = np.zeros((STATE_SIZE, STATE_SIZE))
    b = np.zeros((STATE_SIZE, INPUT_SIZE))
    identity = np.eye(BLOCK_SIZE)

    a[0:3, 6:9] = identity
    a[3:6, 0:3] = identity
    a[6:9, 9:12] = identity
    a[12:15, 18:21] = identity
    a[15:18, 12:15] = identity
    a[18:21, 21:24] = identity
    b[9:12, 0:3] = identity
    b[21:24, 3:6] = identity
    return a, b


def table5_weights():
    q_diagonal = np.concatenate(
        (
            np.full(3, 200.0),
            np.full(3, 50.0),
            np.full(3, 100.0),
            np.zeros(3),
            np.full(3, 100.0),
            np.full(3, 100.0),
            np.full(3, 200.0),
            np.zeros(3),
        )
    )
    r_diagonal = np.array((1.0, 1.0, 0.2, 1.0, 1.0, 1.0))
    return np.diag(q_diagonal), np.diag(r_diagonal)


def solve_gain(a, b, q, r):
    try:
        from scipy.linalg import solve_continuous_are
    except ImportError as exc:
        raise RuntimeError("scipy is required: python3 -m pip install scipy") from exc

    p = solve_continuous_are(a, b, q, r)
    gain = np.linalg.solve(r, b.T @ p)
    poles = np.linalg.eigvals(a - b @ gain)
    return gain, poles


def print_cpp_table(gain, poles, symbol):
    print("// Generated from Allenspach et al. Eq. (44) and Table 5.")
    print("// State: [ep, ep_i, ev, ea, eR, eR_i, eomega, epsi].")
    print("// Control law: u_bar = -K * e.")
    pole_text = ", ".join(f"{pole.real:.6f}{pole.imag:+.6f}j" for pole in sorted(poles, key=lambda value: value.real))
    print(f"// Closed-loop poles: {pole_text}")
    print(f"static constexpr float {symbol}[6][24] = {{")

    for row in range(INPUT_SIZE):
        values = []

        for column in range(STATE_SIZE):
            value = float(gain[row, column])
            values.append("0.f" if abs(value) < 1e-10 else f"{value:.8f}f")

        suffix = "," if row < INPUT_SIZE - 1 else ""
        print("\t{ " + ", ".join(values) + " }" + suffix)

    print("};")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--symbol", default="PAPER_LQRI_K", help="C++ gain symbol")
    parser.add_argument("--check-only", action="store_true", help="only validate stability and print metadata")
    args = parser.parse_args()

    a, b = build_error_dynamics()
    q, r = table5_weights()

    try:
        gain, poles = solve_gain(a, b, q, r)
    except RuntimeError as error:
        print(error, file=sys.stderr)
        return 1

    stable = bool(np.all(np.real(poles) < 0.0))
    print(f"CARE stable: {stable}", file=sys.stderr)
    print(f"maximum pole real part: {np.max(np.real(poles)):.9f}", file=sys.stderr)
    print(f"gain shape: {gain.shape}", file=sys.stderr)

    if not stable:
        return 2

    if not args.check_only:
        print_cpp_table(gain, poles, args.symbol)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
