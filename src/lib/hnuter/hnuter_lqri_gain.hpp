/****************************************************************************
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

/**
 * @file hnuter_lqri_gain.hpp
 *
 * Tuned HNUTER jerk-level LQRI gain table.
 */

#pragma once

namespace hnuter
{

// State layout: [pos, pos_integral, vel, acc, attitude, attitude_integral, omega, angular_acc].
static constexpr float LQRI_K[6][24] = {
	{ 3.4f,  0.f,   0.f,   0.20f,  0.f,   0.f,  6.8f,  0.f,   0.f,  4.5f,  0.f,   0.f,
	  0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f },
	{ 0.f,   3.4f,  0.f,   0.f,    0.20f, 0.f,   0.f,  6.8f,  0.f,   0.f,  4.5f,  0.f,
	  0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f },
	{ 0.f,   0.f,   5.0f,  0.f,    0.f,   0.35f, 0.f,   0.f,  8.0f,  0.f,   0.f,  4.5f,
	  0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f,   0.f },
	{ 0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,  0.f,   0.f,   0.f,  0.f,   0.f,
	  24.0f, 0.f,   0.f,   0.8f,   0.f,   0.f,  18.0f, 0.f,   0.f,   4.0f, 0.f,   0.f },
	{ 0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,  0.f,   0.f,   0.f,  0.f,   0.f,
	  0.f,   24.0f, 0.f,   0.f,    0.8f,  0.f,   0.f,  18.0f, 0.f,   0.f,  4.0f, 0.f },
	{ 0.f,   0.f,   0.f,   0.f,    0.f,   0.f,   0.f,  0.f,   0.f,   0.f,  0.f,   0.f,
	  0.f,   0.f,   16.0f, 0.f,    0.f,   0.4f,  0.f,  0.f,   14.0f, 0.f,  0.f,  0.6f }
};

} // namespace hnuter
