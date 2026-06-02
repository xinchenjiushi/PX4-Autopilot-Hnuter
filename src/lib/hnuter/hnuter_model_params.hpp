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
 * @file hnuter_model_params.hpp
 *
 * Shared HNUTER model constants used by the controller and actuator allocator.
 */

#pragma once

#include <matrix/matrix/math.hpp>

namespace hnuter
{

struct ModelParams {
	float mass;
	matrix::Vector3f inertia;
	float gravity;
	float l1;
	float l2;
	float r_x;
	float r_z;
	float max_front_thrust;
	float max_tail_thrust;
	float max_allocated_front_thrust;
	float max_allocated_tail_thrust;
	float max_tilt_angle_rad;
	float servo_rate_limit_rad_s;
	float front_thrust_rate_limit_n_s;
	float tail_thrust_rate_limit_n_s;
	float differential_allocation_damping;
	float differential_allocation_gain;
};

inline ModelParams modelParams()
{
	ModelParams model{};
	model.mass = 4.5f;
	model.inertia = matrix::Vector3f{0.076945537f, 0.076945537f, 0.12824256f};
	model.gravity = 9.81f;
	model.l1 = 0.33f;
	model.l2 = 0.664f;
	model.r_x = 0.105f;
	model.r_z = -0.013f;
	model.max_front_thrust = 85.48f * 2.0f;
	model.max_tail_thrust = 85.48f;
	model.max_allocated_front_thrust = 50.0f;
	model.max_allocated_tail_thrust = 50.0f;
	model.max_tilt_angle_rad = 1.57079632679f;
	model.servo_rate_limit_rad_s = 50.0f;
	model.front_thrust_rate_limit_n_s = 1000.0f;
	model.tail_thrust_rate_limit_n_s = 800.0f;
	model.differential_allocation_damping = 0.04f;
	model.differential_allocation_gain = 1.4f;
	return model;
}

} // namespace hnuter
