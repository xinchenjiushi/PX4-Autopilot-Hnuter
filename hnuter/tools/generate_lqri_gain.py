#!/usr/bin/env python3
"""Generate the paper-consistent HNUTER jerk-level LQRI gain.

The state order follows Allenspach et al. Eq. (21)/(44):

  [position_error, position_error_integral, velocity_error,
   acceleration_error, attitude_error, attitude_error_integral,
   angular_velocity_error, angular_acceleration_error]

Each entry is three dimensional, giving a 24-state system. The virtual input is
the three linear and three angular jerk corrections. The paper profile uses
Table 5. The hnuter-rate profile raises input costs to match the current
HNUTER actuator-rate limits more closely.
"""

import argparse
import re
import sys
from pathlib import Path

import numpy as np


STATE_BLOCKS = 8
BLOCK_SIZE = 3
STATE_SIZE = STATE_BLOCKS * BLOCK_SIZE
INPUT_SIZE = 6
DEFAULT_HEADER = Path("src/lib/hnuter/hnuter_paper_lqri_gain.hpp")
FLOAT_RE = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?f?")


LICENSE = """/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 * ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
"""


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


def apply_profile_defaults(args):
    if args.profile == "paper":
        return

    if args.profile == "hnuter-rate":
        args.r_linear_xy = 2.0 if args.r_linear_xy is None else args.r_linear_xy
        args.r_linear_z = 0.4 if args.r_linear_z is None else args.r_linear_z
        args.r_angular_roll_pitch = 2.0 if args.r_angular_roll_pitch is None else args.r_angular_roll_pitch
        args.r_angular_yaw = 3.0 if args.r_angular_yaw is None else args.r_angular_yaw
        return

    raise RuntimeError(f"unknown profile: {args.profile}")


def fill_paper_weight_defaults(args):
    args.q_position = 200.0 if args.q_position is None else args.q_position
    args.q_position_integral = 50.0 if args.q_position_integral is None else args.q_position_integral
    args.q_velocity = 100.0 if args.q_velocity is None else args.q_velocity
    args.q_acceleration = 0.0 if args.q_acceleration is None else args.q_acceleration
    args.q_attitude = 100.0 if args.q_attitude is None else args.q_attitude
    args.q_attitude_integral = 100.0 if args.q_attitude_integral is None else args.q_attitude_integral
    args.q_angular_velocity = 200.0 if args.q_angular_velocity is None else args.q_angular_velocity
    args.q_angular_acceleration = 0.0 if args.q_angular_acceleration is None else args.q_angular_acceleration
    args.r_linear_xy = 1.0 if args.r_linear_xy is None else args.r_linear_xy
    args.r_linear_z = 0.2 if args.r_linear_z is None else args.r_linear_z
    args.r_angular_roll_pitch = 1.0 if args.r_angular_roll_pitch is None else args.r_angular_roll_pitch
    args.r_angular_yaw = 1.0 if args.r_angular_yaw is None else args.r_angular_yaw


def build_weights(args):
    q_diagonal = np.concatenate(
        (
            np.full(3, args.q_position),
            np.full(3, args.q_position_integral),
            np.full(3, args.q_velocity),
            np.full(3, args.q_acceleration),
            np.full(3, args.q_attitude),
            np.full(3, args.q_attitude_integral),
            np.full(3, args.q_angular_velocity),
            np.full(3, args.q_angular_acceleration),
        )
    )
    r_diagonal = np.array(
        (
            args.r_linear_xy,
            args.r_linear_xy,
            args.r_linear_z,
            args.r_angular_roll_pitch,
            args.r_angular_roll_pitch,
            args.r_angular_yaw,
        )
    )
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


def format_gain_value(value):
    return "0.f" if abs(value) < 1e-10 else f"{float(value):.8f}f"


def gain_table(gain, symbol):
    lines = [f"static constexpr float {symbol}[6][24] = {{"]

    for row in range(INPUT_SIZE):
        values = [format_gain_value(gain[row, column]) for column in range(STATE_SIZE)]
        first_half = ", ".join(values[:12])
        second_half = ", ".join(values[12:])

        suffix = "," if row < INPUT_SIZE - 1 else ""
        lines.append("\t{ " + first_half + ",")
        lines.append("\t  " + second_half + " }" + suffix)

    lines.append("};")
    return "\n".join(lines)


def weights_metadata(args):
    q = (
        args.q_position,
        args.q_position_integral,
        args.q_velocity,
        args.q_acceleration,
        args.q_attitude,
        args.q_attitude_integral,
        args.q_angular_velocity,
        args.q_angular_acceleration,
    )
    r = (
        args.r_linear_xy,
        args.r_linear_xy,
        args.r_linear_z,
        args.r_angular_roll_pitch,
        args.r_angular_roll_pitch,
        args.r_angular_yaw,
    )
    return q, r


def pole_lines(poles, poles_per_line=3):
    formatted = [
        f"{pole.real:.6f}{pole.imag:+.6f}j"
        for pole in sorted(poles, key=lambda value: (value.real, value.imag))
    ]
    lines = []

    for start in range(0, len(formatted), poles_per_line):
        lines.append("//   " + ", ".join(formatted[start:start + poles_per_line]))

    return lines


def header_text(gain, poles, symbol, args):
    q, r = weights_metadata(args)
    lines = [
        LICENSE.rstrip(),
        "",
        "/**",
        " * @file hnuter_paper_lqri_gain.hpp",
        " *",
        " * Generated HNUTER paper-mode jerk-level LQRI gain table.",
        " */",
        "",
        "#pragma once",
        "",
        "namespace hnuter::paper",
        "{",
        "",
        "// Generated by hnuter/tools/generate_lqri_gain.py.",
        "// Dynamics: Allenspach et al. Eq. (44).",
        f"// Profile: {args.profile}.",
        "// State: [ep, ep_i, ev, ea, eR, eR_i, eomega, epsi].",
        "// Control law: u_bar = -K * e.",
        "// Q block weights: " + ", ".join(f"{value:g}" for value in q) + ".",
        "// R diagonal weights: " + ", ".join(f"{value:g}" for value in r) + ".",
        f"// Closed-loop maximum pole real part: {np.max(np.real(poles)):.9f}.",
        "// Closed-loop poles:",
    ]
    lines.extend(pole_lines(poles))
    lines.append(gain_table(gain, symbol))
    lines.extend(["", "} // namespace hnuter::paper", ""])
    return "\n".join(lines)


def print_cpp_table(gain, poles, symbol):
    print("// Generated from Allenspach et al. Eq. (44).")
    print("// State: [ep, ep_i, ev, ea, eR, eR_i, eomega, epsi].")
    print("// Control law: u_bar = -K * e.")
    print(f"// Closed-loop maximum pole real part: {np.max(np.real(poles)):.9f}.")
    print("// Closed-loop poles:")
    print("\n".join(pole_lines(poles)))
    print(gain_table(gain, symbol))


def strip_cpp_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    return re.sub(r"//.*", "", text)


def parse_gain_from_header(path, symbol):
    text = Path(path).read_text(encoding="utf-8")
    pattern = (
        rf"static\s+constexpr\s+float\s+{re.escape(symbol)}\s*"
        r"\[\s*6\s*\]\s*\[\s*24\s*\]\s*=\s*\{(?P<body>.*?)\};"
    )
    match = re.search(pattern, text, flags=re.DOTALL)

    if not match:
        raise RuntimeError(f"could not find {symbol}[6][24] in {path}")

    body = strip_cpp_comments(match.group("body"))
    values = []

    for token in FLOAT_RE.findall(body):
        values.append(float(token.rstrip("f")))

    if len(values) != INPUT_SIZE * STATE_SIZE:
        raise RuntimeError(f"expected 144 gain values in {path}, found {len(values)}")

    return np.array(values).reshape((INPUT_SIZE, STATE_SIZE))


def compare_header_gain(path, gain, symbol, tolerance):
    existing = parse_gain_from_header(path, symbol)
    delta = existing - gain
    max_abs = float(np.max(np.abs(delta)))
    print(f"header: {path}", file=sys.stderr)
    print(f"maximum gain delta: {max_abs:.9g}", file=sys.stderr)
    return max_abs <= tolerance



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--symbol", default="PAPER_LQRI_K", help="C++ gain symbol")
    parser.add_argument(
        "--profile",
        choices=("paper", "hnuter-rate"),
        default="paper",
        help="weight profile: paper uses Table 5; hnuter-rate raises input costs for current actuator limits",
    )
    parser.add_argument("--check-only", action="store_true", help="only validate stability and print metadata")
    parser.add_argument("--write-header", metavar="PATH", help=f"write full C++ header, e.g. {DEFAULT_HEADER}")
    parser.add_argument("--compare-header", metavar="PATH", help="compare generated gain with an existing C++ header")
    parser.add_argument("--tolerance", type=float, default=5e-7, help="comparison tolerance for --compare-header")

    parser.add_argument("--q-position", type=float)
    parser.add_argument("--q-position-integral", type=float)
    parser.add_argument("--q-velocity", type=float)
    parser.add_argument("--q-acceleration", type=float)
    parser.add_argument("--q-attitude", type=float)
    parser.add_argument("--q-attitude-integral", type=float)
    parser.add_argument("--q-angular-velocity", type=float)
    parser.add_argument("--q-angular-acceleration", type=float)
    parser.add_argument("--r-linear-xy", type=float)
    parser.add_argument("--r-linear-z", type=float)
    parser.add_argument("--r-angular-roll-pitch", type=float)
    parser.add_argument("--r-angular-yaw", type=float)
    args = parser.parse_args()
    apply_profile_defaults(args)
    fill_paper_weight_defaults(args)

    a, b = build_error_dynamics()
    q, r = build_weights(args)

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

    if args.compare_header:
        if not compare_header_gain(args.compare_header, gain, args.symbol, args.tolerance):
            return 3

    if args.write_header:
        path = Path(args.write_header)
        path.write_text(header_text(gain, poles, args.symbol, args), encoding="utf-8")
        print(f"wrote {path}", file=sys.stderr)

    if not args.check_only and not args.write_header:
        print_cpp_table(gain, poles, args.symbol)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
