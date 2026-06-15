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
 * @file hnuter_paper_model.hpp
 *
 * Articulated HNUTER model used by the paper-consistent LQRI and differential
 * allocation path. Coordinates are the Gazebo body FLU convention used
 * internally by ActuatorEffectivenessHnuter.
 */

#pragma once

#include <mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>

#include <cmath>

namespace hnuter::paper
{

static constexpr int kNumRotors = 5;
static constexpr int kNumServos = 4;
static constexpr int kNumActuators = kNumRotors + kNumServos;

static constexpr float kMass = 4.5f;
static constexpr float kGravity = 9.81f;
static constexpr float kMotorConstant = 8.54858e-05f;
static constexpr float kMomentConstant = 0.016f;
static constexpr float kMinRotorVelocity = 10.f;
static constexpr float kMaxRotorVelocity = 1000.f;
static constexpr float kMaxServoAngle = 1.57f;
static constexpr float kMaxServoRate = 2.7f;
static constexpr float kMaxRotorAcceleration = 250.f;
static constexpr float kAllocationServoWeight = 1000.f;
static constexpr float kUnwindServoRate = 1.f;
static constexpr float kUnwindRotorAcceleration = 250.f;

struct Transform {
	matrix::Matrix3f rotation{matrix::eye<float, 3>()};
	matrix::Vector3f position{};
};

struct RigidBodyState {
	float mass{kMass};
	matrix::Vector3f center_of_mass{};
	matrix::Matrix3f inertia{};
};

struct RotorGeometry {
	matrix::Vector3f position{};
	matrix::Vector3f axis{};
	float reaction_sign{};
};

struct ModelState {
	RigidBodyState rigid_body{};
	RotorGeometry rotors[kNumRotors] {};
};

struct RigidPart {
	float mass{};
	matrix::Vector3f local_center_of_mass{};
	matrix::Matrix3f local_inertia{};
};

inline matrix::Matrix3f inertiaMatrix(float ixx, float iyy, float izz, float ixy, float ixz, float iyz)
{
	matrix::Matrix3f inertia{};
	inertia(0, 0) = ixx;
	inertia(0, 1) = ixy;
	inertia(0, 2) = ixz;
	inertia(1, 0) = ixy;
	inertia(1, 1) = iyy;
	inertia(1, 2) = iyz;
	inertia(2, 0) = ixz;
	inertia(2, 1) = iyz;
	inertia(2, 2) = izz;
	return inertia;
}

inline matrix::Matrix3f outerProduct(const matrix::Vector3f &left, const matrix::Vector3f &right)
{
	matrix::Matrix3f result{};

	for (int row = 0; row < 3; row++) {
		for (int column = 0; column < 3; column++) {
			result(row, column) = left(row) * right(column);
		}
	}

	return result;
}

inline Transform compose(const Transform &parent, const Transform &child)
{
	Transform result{};
	result.rotation = parent.rotation * child.rotation;
	result.position = parent.position + parent.rotation * child.position;
	return result;
}

inline matrix::Matrix3f axisAngle(const matrix::Vector3f &axis, float angle)
{
	const matrix::Vector3f unit_axis = axis.normalized();
	const float x = unit_axis(0);
	const float y = unit_axis(1);
	const float z = unit_axis(2);
	const float c = cosf(angle);
	const float s = sinf(angle);
	const float one_minus_c = 1.f - c;
	matrix::Matrix3f rotation{};
	rotation(0, 0) = c + x * x * one_minus_c;
	rotation(0, 1) = x * y * one_minus_c - z * s;
	rotation(0, 2) = x * z * one_minus_c + y * s;
	rotation(1, 0) = y * x * one_minus_c + z * s;
	rotation(1, 1) = c + y * y * one_minus_c;
	rotation(1, 2) = y * z * one_minus_c - x * s;
	rotation(2, 0) = z * x * one_minus_c - y * s;
	rotation(2, 1) = z * y * one_minus_c + x * s;
	rotation(2, 2) = c + z * z * one_minus_c;
	return rotation;
}

inline Transform pose(float x, float y, float z, float roll, float pitch, float yaw)
{
	Transform transform{};
	transform.rotation = matrix::Dcmf{matrix::Eulerf{roll, pitch, yaw}};
	transform.position = matrix::Vector3f{x, y, z};
	return transform;
}

inline Transform revoluteChild(const Transform &parent, const Transform &joint_pose,
			       const matrix::Vector3f &joint_axis, float joint_angle,
			       const Transform &child_pose = Transform{})
{
	Transform rotation{};
	rotation.rotation = axisAngle(joint_axis, joint_angle);
	return compose(compose(compose(parent, joint_pose), rotation), child_pose);
}

inline void addRigidPart(const Transform &link_transform, const RigidPart &part,
			 float &total_mass, matrix::Vector3f &first_moment,
			 matrix::Matrix3f &inertia_about_origin)
{
	const matrix::Vector3f center = link_transform.position + link_transform.rotation * part.local_center_of_mass;
	const matrix::Matrix3f rotated_inertia =
		link_transform.rotation * part.local_inertia * link_transform.rotation.transpose();
	const matrix::Matrix3f parallel_axis =
		matrix::eye<float, 3>() * center.dot(center) - outerProduct(center, center);

	total_mass += part.mass;
	first_moment += center * part.mass;
	inertia_about_origin += rotated_inertia + parallel_axis * part.mass;
}

inline RigidBodyState rawRigidBodyState(const matrix::Vector<float, kNumServos> &servo_position)
{
	static constexpr float half_pi = 1.5707963267948966f;
	const matrix::Vector3f negative_z{0.f, 0.f, -1.f};

	const Transform base{};
	const Transform right_outer = revoluteChild(
					      base,
					      pose(0.f, -0.0855000083f, -0.0128750150f, half_pi, half_pi, 0.f),
					      negative_z, servo_position(0));
	const Transform right_inner = revoluteChild(
					      right_outer,
					      pose(0.f, -0.2447000037f, 0.3244999979f, half_pi, -half_pi, 0.f),
					      negative_z, servo_position(2));
	const Transform left_outer = revoluteChild(
					     base,
					     pose(0.f, 0.0855000000f, -0.0128750000f, half_pi, half_pi, 0.f),
					     negative_z, servo_position(1));
	const Transform left_inner = revoluteChild(
					     left_outer,
					     pose(0.f, 0.2446999996f, -0.3245000000f, half_pi, -half_pi, 0.f),
					     negative_z, servo_position(3));

	const Transform rotor_links[kNumRotors] {
		compose(right_inner, pose(0.f, 0.0450000117f, -0.2446999896f, -half_pi, 0.f, 0.f)),
		compose(right_inner, pose(0.f, -0.0449999883f, -0.2446999896f, half_pi, 0.f, 0.f)),
		compose(left_inner, pose(0.0026727691f, -0.0449205557f, 0.2446999988f,
					half_pi, 0.f, 0.0594298662f)),
		compose(left_inner, pose(-0.0026727708f, 0.0449205552f, 0.2446999988f,
					-half_pi, 0.f, 0.0594298662f)),
		pose(-0.768f, 0.f, 0.014875f, 0.f, 0.f, -half_pi)
	};

	const RigidPart base_part {
		3.0552478f,
		matrix::Vector3f{-0.15f, 0.f, 0.f},
		inertiaMatrix(0.076945537f, 0.076945537f, 0.12824256f, 0.f, 0.f, 0.f)
	};
	const RigidPart left_outer_part {
		0.44303614f,
		matrix::Vector3f{0.0000675249f, 0.0326712514f, -0.1653205547f},
		inertiaMatrix(0.0051297025f, 0.0051297025f, 0.0051297025f, 0.f, 0.f, 0.f)
	};
	const RigidPart left_inner_part {
		0.24820493f,
		matrix::Vector3f{-0.0000934016f, 0.0000014149f, 0.2234343067f},
		inertiaMatrix(0.0051297025f, 0.0051297025f, 0.0051297025f, 0.f, 0.f, 0.f)
	};
	const RigidPart right_outer_part {
		0.430734f,
		matrix::Vector3f{0.0000714504f, -0.0392313627f, 0.1607729841f},
		inertiaMatrix(0.0051297025f, 0.0051297025f, 0.0051297025f, 0.f, 0.f, 0.f)
	};
	const RigidPart right_inner_part {
		0.24847547f,
		matrix::Vector3f{0.0000930467f, 0.0000223498f, -0.2234438446f},
		inertiaMatrix(0.0051297025f, 0.0051297025f, 0.0051297025f, 0.f, 0.f, 0.f)
	};
	const RigidPart rotor_parts[kNumRotors] {
		{0.014860459f, matrix::Vector3f{0.0000004016f, -0.0000010368f, 0.0006932075f},
		 inertiaMatrix(0.0001649699f, 0.0000023660f, 0.0001672251f, -0.0000108678f, -0.0000000025f,
			       -0.0000000002f)},
		{0.014860459f, matrix::Vector3f{-0.0000008474f, 0.0000007118f, 0.0006932234f},
		 inertiaMatrix(0.0001361981f, 0.0000311378f, 0.0001672251f, 0.0000629976f, 0.0000000021f,
			       0.0000000014f)},
		{0.014860135f, matrix::Vector3f{-0.0000002952f, -0.0000000682f, 0.0006932337f},
		 inertiaMatrix(0.0000819057f, 0.0000854266f, 0.0001672214f, -0.0000820047f, -0.0000000019f,
			       0.0000000018f)},
		{0.014860128f, matrix::Vector3f{-0.0000003351f, -0.0000001099f, 0.0006932350f},
		 inertiaMatrix(0.0000757403f, 0.0000915919f, 0.0001672214f, -0.0000816397f, -0.0000000018f,
			       0.0000000018f)},
		{0.014860459f, matrix::Vector3f{0.0000011006f, 0.0000001879f, 0.0007088026f},
		 inertiaMatrix(0.0000126299f, 0.0001547060f, 0.0001672251f, 0.0000410087f, -0.0000000003f,
			       -0.0000000025f)}
	};

	float total_mass = 0.f;
	matrix::Vector3f first_moment{};
	matrix::Matrix3f inertia_about_origin{};
	addRigidPart(base, base_part, total_mass, first_moment, inertia_about_origin);
	addRigidPart(left_outer, left_outer_part, total_mass, first_moment, inertia_about_origin);
	addRigidPart(left_inner, left_inner_part, total_mass, first_moment, inertia_about_origin);
	addRigidPart(right_outer, right_outer_part, total_mass, first_moment, inertia_about_origin);
	addRigidPart(right_inner, right_inner_part, total_mass, first_moment, inertia_about_origin);

	for (int i = 0; i < kNumRotors; i++) {
		addRigidPart(rotor_links[i], rotor_parts[i], total_mass, first_moment, inertia_about_origin);
	}

	RigidBodyState result{};
	result.mass = total_mass;
	result.center_of_mass = first_moment / total_mass;
	result.inertia = inertia_about_origin
			 - (matrix::eye<float, 3>() * result.center_of_mass.dot(result.center_of_mass)
			    - outerProduct(result.center_of_mass, result.center_of_mass)) * total_mass;
	return result;
}

inline ModelState modelState(const matrix::Vector<float, kNumServos> &servo_position)
{
	static constexpr float half_pi = 1.5707963267948966f;
	const matrix::Vector3f negative_z{0.f, 0.f, -1.f};
	const matrix::Vector3f positive_z{0.f, 0.f, 1.f};

	const Transform base{};
	const Transform right_outer = revoluteChild(
					      base,
					      pose(0.f, -0.0855000083f, -0.0128750150f, half_pi, half_pi, 0.f),
					      negative_z, servo_position(0));
	const Transform right_inner = revoluteChild(
					      right_outer,
					      pose(0.f, -0.2447000037f, 0.3244999979f, half_pi, -half_pi, 0.f),
					      negative_z, servo_position(2));
	const Transform left_outer = revoluteChild(
					     base,
					     pose(0.f, 0.0855000000f, -0.0128750000f, half_pi, half_pi, 0.f),
					     negative_z, servo_position(1));
	const Transform left_inner = revoluteChild(
					     left_outer,
					     pose(0.f, 0.2446999996f, -0.3245000000f, half_pi, -half_pi, 0.f),
					     negative_z, servo_position(3));

	const Transform rotor_joints[kNumRotors] {
		compose(right_inner, pose(0.f, 0.0450000117f, -0.2446999896f, -half_pi, 0.f, 0.f)),
		compose(right_inner, pose(0.f, -0.0449999883f, -0.2446999896f, half_pi, 0.f, 0.f)),
		compose(left_inner, pose(0.0026727691f, -0.0449205557f, 0.2446999988f,
					half_pi, 0.f, 0.0594298662f)),
		compose(left_inner, pose(-0.0026727708f, 0.0449205552f, 0.2446999988f,
					-half_pi, 0.f, 0.0594298662f)),
		pose(-0.768f, 0.f, 0.014875f, 0.f, 0.f, -half_pi)
	};
	const matrix::Vector3f rotor_joint_axes[kNumRotors] {
		positive_z, negative_z, negative_z, positive_z, positive_z
	};
	const float reaction_sign[kNumRotors] {-1.f, 1.f, -1.f, 1.f, -1.f};

	ModelState result{};
	const matrix::Vector<float, kNumServos> neutral_servo{};
	const RigidBodyState raw = rawRigidBodyState(servo_position);
	const RigidBodyState raw_neutral = rawRigidBodyState(neutral_servo);
	const matrix::Vector3f calibrated_neutral_com{-0.10182812f, -0.00053730f, -0.00089886f};
	const matrix::Matrix3f calibrated_neutral_inertia =
		inertiaMatrix(0.14710568f, 0.16794765f, 0.17281477f,
			      0.00021394f, 0.00042222f, 0.00511307f);

	result.rigid_body.mass = kMass;
	result.rigid_body.center_of_mass = calibrated_neutral_com
					   + raw.center_of_mass - raw_neutral.center_of_mass;
	result.rigid_body.inertia = calibrated_neutral_inertia + raw.inertia - raw_neutral.inertia;

	for (int i = 0; i < kNumRotors; i++) {
		result.rotors[i].position = rotor_joints[i].position;
		result.rotors[i].axis = matrix::Vector3f{rotor_joints[i].rotation * rotor_joint_axes[i]};
		result.rotors[i].axis /= fmaxf(result.rotors[i].axis.norm(), 1e-6f);
		result.rotors[i].reaction_sign = reaction_sign[i];
	}

	return result;
}

inline matrix::Vector<float, 6> actuatorStateToWrench(
	const matrix::Vector<float, kNumActuators> &actuator_state,
	const ModelState &model)
{
	matrix::Vector<float, 6> wrench{};

	for (int i = 0; i < kNumRotors; i++) {
		const float omega = actuator_state(i);
		const float thrust = (i < 4) ? kMotorConstant * omega * omega
				     : kMotorConstant * omega * fabsf(omega);
		const matrix::Vector3f force = model.rotors[i].axis * thrust;
		const matrix::Vector3f arm = model.rotors[i].position - model.rigid_body.center_of_mass;
		const matrix::Vector3f torque =
			arm.cross(force) + model.rotors[i].axis * (model.rotors[i].reaction_sign * kMomentConstant * thrust);

		for (int axis = 0; axis < 3; axis++) {
			wrench(axis) += force(axis);
			wrench(axis + 3) += torque(axis);
		}
	}

	return wrench;
}

inline void constrainActuatorState(matrix::Vector<float, kNumActuators> &state)
{
	for (int i = 0; i < 4; i++) {
		state(i) = math::constrain(state(i), 0.f, kMaxRotorVelocity);
	}

	state(4) = math::constrain(state(4), -kMaxRotorVelocity, kMaxRotorVelocity);

	for (int i = kNumRotors; i < kNumActuators; i++) {
		state(i) = math::constrain(state(i), -kMaxServoAngle, kMaxServoAngle);
	}
}

inline void constrainActuatorRate(matrix::Vector<float, kNumActuators> &state_rate)
{
	for (int i = 0; i < kNumRotors; i++) {
		state_rate(i) = math::constrain(state_rate(i), -kMaxRotorAcceleration, kMaxRotorAcceleration);
	}

	for (int i = kNumRotors; i < kNumActuators; i++) {
		state_rate(i) = math::constrain(state_rate(i), -kMaxServoRate, kMaxServoRate);
	}
}

inline matrix::Matrix<float, 6, kNumActuators> allocationJacobian(
	const matrix::Vector<float, kNumActuators> &actuator_state)
{
	matrix::Matrix<float, 6, kNumActuators> jacobian{};

	for (int column = 0; column < kNumActuators; column++) {
		const float step = (column < kNumRotors) ? 1.f : 0.001f;
		matrix::Vector<float, kNumActuators> plus = actuator_state;
		matrix::Vector<float, kNumActuators> minus = actuator_state;
		plus(column) += step;
		minus(column) -= step;
		constrainActuatorState(plus);
		constrainActuatorState(minus);
		const float actual_step = plus(column) - minus(column);

		if (fabsf(actual_step) <= 1e-6f) {
			continue;
		}

		matrix::Vector<float, kNumServos> plus_servo{};
		matrix::Vector<float, kNumServos> minus_servo{};

		for (int i = 0; i < kNumServos; i++) {
			plus_servo(i) = plus(kNumRotors + i);
			minus_servo(i) = minus(kNumRotors + i);
		}

		const matrix::Vector<float, 6> wrench_plus = actuatorStateToWrench(plus, modelState(plus_servo));
		const matrix::Vector<float, 6> wrench_minus = actuatorStateToWrench(minus, modelState(minus_servo));
		const matrix::Vector<float, 6> derivative = (wrench_plus - wrench_minus) / actual_step;

		for (int row = 0; row < 6; row++) {
			jacobian(row, column) = derivative(row);
		}
	}

	return jacobian;
}

} // namespace hnuter::paper
