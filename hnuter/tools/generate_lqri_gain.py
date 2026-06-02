#!/usr/bin/env python3
"""Generate a conservative HNUTER jerk-level LQRI gain table.

The controller code uses the paper's 24-state error layout:

  [pos, pos_integral, vel, acc, attitude, attitude_integral, omega, angular_acc]

This script solves six independent continuous-time LQR problems for the four
state chain [error, integral(error), error_rate, error_acceleration] with jerk
as the virtual input. It prints a C++ 6x24 gain table. Without
`--care`, it prints the tuned defaults currently used by the firmware.
"""

import argparse
import sys

import numpy as np


AXES = (
    ("x", 0, (3.4, 0.20, 6.8, 4.5)),
    ("y", 1, (3.4, 0.20, 6.8, 4.5)),
    ("z", 2, (5.0, 0.35, 8.0, 4.5)),
    ("roll", 3, (24.0, 0.80, 18.0, 4.0)),
    ("pitch", 4, (24.0, 0.80, 18.0, 4.0)),
    ("yaw", 5, (16.0, 0.40, 14.0, 0.6)),
)


def solve_axis_gain(q, r):
    try:
        from scipy.linalg import solve_continuous_are
    except ImportError as exc:
        raise RuntimeError("scipy is required: python3 -m pip install scipy") from exc

    a = np.array(
        [
            [0.0, 0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0, 0.0],
        ]
    )
    b = np.array([[0.0], [0.0], [0.0], [1.0]])
    q_matrix = np.diag(q)
    r_matrix = np.array([[r]])
    p = solve_continuous_are(a, b, q_matrix, r_matrix)
    return np.linalg.solve(r_matrix, b.T @ p).reshape(4)


def default_gain_table():
    gain = np.zeros((6, 24))

    for _, row, values in AXES:
        if row < 3:
            cols = (row, row + 3, row + 6, row + 9)
        else:
            att_axis = row - 3
            cols = (att_axis + 12, att_axis + 15, att_axis + 18, att_axis + 21)

        for col, value in zip(cols, values):
            gain[row, col] = value

    return gain


def care_gain_table(args):
    gain = np.zeros((6, 24))
    q_linear = [args.q_pos, args.q_integral, args.q_vel, args.q_acc]
    q_vertical = [args.q_z_pos, args.q_z_integral, args.q_z_vel, args.q_z_acc]
    q_attitude = [args.q_att, args.q_att_integral, args.q_rate, args.q_ang_acc]

    for _, row, _ in AXES:
        if row < 2:
            values = solve_axis_gain(q_linear, args.r_linear)
            cols = (row, row + 3, row + 6, row + 9)
        elif row == 2:
            values = solve_axis_gain(q_vertical, args.r_linear)
            cols = (row, row + 3, row + 6, row + 9)
        else:
            values = solve_axis_gain(q_attitude, args.r_angular)
            att_axis = row - 3
            cols = (att_axis + 12, att_axis + 15, att_axis + 18, att_axis + 21)

        for col, value in zip(cols, values):
            gain[row, col] = value

    return gain


def print_cpp_table(gain, args):
    print(
        "// HNUTER model reference: "
        f"mass={args.mass:.3f} kg, inertia=({args.jxx:.9f}, {args.jyy:.9f}, {args.jzz:.9f}) kg*m^2"
    )
    print(f"static constexpr float {args.symbol}[6][24] = {{")

    for row in range(6):
        formatted = []

        for col in range(24):
            value = float(gain[row, col])
            formatted.append(" 0.f" if abs(value) < 1e-12 else f"{value: .6f}f")

        values = ", ".join(formatted)
        suffix = "," if row < 5 else ""
        print(f"\t{{ {values} }}{suffix}")

    print("};")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--care", action="store_true", help="solve CARE using scipy instead of printing tuned defaults")
    parser.add_argument("--symbol", default="LQRI_K", help="C++ symbol name for the generated gain table")
    parser.add_argument("--mass", type=float, default=4.5, help="HNUTER mass, emitted as reference metadata")
    parser.add_argument("--jxx", type=float, default=0.076945537, help="HNUTER roll inertia, emitted as reference metadata")
    parser.add_argument("--jyy", type=float, default=0.076945537, help="HNUTER pitch inertia, emitted as reference metadata")
    parser.add_argument("--jzz", type=float, default=0.12824256, help="HNUTER yaw inertia, emitted as reference metadata")
    parser.add_argument("--q-pos", type=float, default=6.0)
    parser.add_argument("--q-integral", type=float, default=0.08)
    parser.add_argument("--q-vel", type=float, default=5.0)
    parser.add_argument("--q-acc", type=float, default=1.0)
    parser.add_argument("--q-z-pos", type=float, default=12.0)
    parser.add_argument("--q-z-integral", type=float, default=0.20)
    parser.add_argument("--q-z-vel", type=float, default=7.0)
    parser.add_argument("--q-z-acc", type=float, default=1.4)
    parser.add_argument("--q-att", type=float, default=18.0)
    parser.add_argument("--q-att-integral", type=float, default=0.10)
    parser.add_argument("--q-rate", type=float, default=7.0)
    parser.add_argument("--q-ang-acc", type=float, default=0.8)
    parser.add_argument("--r-linear", type=float, default=1.0)
    parser.add_argument("--r-angular", type=float, default=1.0)
    args = parser.parse_args()

    try:
        gain = care_gain_table(args) if args.care else default_gain_table()
    except RuntimeError as err:
        print(err, file=sys.stderr)
        return 1

    print_cpp_table(gain, args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
