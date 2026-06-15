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

#pragma once

namespace hnuter::paper
{

// Generated from Allenspach et al. Eq. (44) and Table 5.
// State: [ep, ep_i, ev, ea, eR, eR_i, eomega, epsi].
// Control law: u_bar = -K * e.
static constexpr float PAPER_LQRI_K[6][24] = {
	{21.54834474f, 0.f, 0.f, 7.07106781f, 0.f, 0.f, 18.69103565f, 0.f, 0.f, 6.11408794f, 0.f, 0.f,
	 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f},
	{0.f, 21.54834474f, 0.f, 0.f, 7.07106781f, 0.f, 0.f, 18.69103565f, 0.f, 0.f, 6.11408794f, 0.f,
	 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f},
	{0.f, 0.f, 45.97341511f, 0.f, 0.f, 15.81138830f, 0.f, 0.f, 35.21369773f, 0.f, 0.f, 8.39210316f,
	 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f},
	{0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
	 23.29651951f, 0.f, 0.f, 10.f, 0.f, 0.f, 22.13639107f, 0.f, 0.f, 6.65377954f, 0.f, 0.f},
	{0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
	 0.f, 23.29651951f, 0.f, 0.f, 10.f, 0.f, 0.f, 22.13639107f, 0.f, 0.f, 6.65377954f, 0.f},
	{0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
	 0.f, 0.f, 23.29651951f, 0.f, 0.f, 10.f, 0.f, 0.f, 22.13639107f, 0.f, 0.f, 6.65377954f}
};

} // namespace hnuter::paper
