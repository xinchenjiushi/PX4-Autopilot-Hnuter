/****************************************************************************
 *
 *   Copyright (c) 2013-2019 PX4 Development Team. All rights reserved.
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
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "MulticopterRateControl.hpp"

#include <lib/hnuter/hnuter_lqri_gain.hpp>
#include <lib/hnuter/hnuter_paper_lqri_gain.hpp>
#include <drivers/drv_hrt.h>
#include <circuit_breaker/circuit_breaker.h>
#include <mathlib/math/Limits.hpp>
#include <mathlib/math/Functions.hpp>
#include <px4_platform_common/events.h>

using namespace matrix;
using namespace time_literals;
using math::radians;

namespace
{
void fillHnuterTrajectorySetpoint(const trajectory_setpoint_s &traj_sp, const Vector3f &pos,
				  Vector3f &pos_sp, Vector3f &vel_sp, Vector3f &acc_ff)
{
	pos_sp = pos;
	vel_sp.setZero();
	acc_ff.setZero();

	for (int i = 0; i < 3; i++) {
		if (PX4_ISFINITE(traj_sp.position[i])) {
			pos_sp(i) = traj_sp.position[i];
		}

		if (PX4_ISFINITE(traj_sp.velocity[i])) {
			vel_sp(i) = traj_sp.velocity[i];
		}

		if (PX4_ISFINITE(traj_sp.acceleration[i])) {
			acc_ff(i) = traj_sp.acceleration[i];
		}
	}
}

void constrainVector3f(Vector3f &v, const Vector3f &limit)
{
	for (int i = 0; i < 3; i++) {
		v(i) = math::constrain(v(i), -limit(i), limit(i));
	}
}

void suppressDerivativeAwayFromLimit(const Vector3f &value, const Vector3f &limit, Vector3f &derivative)
{
	for (int i = 0; i < 3; i++) {
		const float axis_limit = fabsf(limit(i));

		if (axis_limit <= 1e-6f) {
			derivative(i) = 0.f;
			continue;
		}

		const bool at_positive_limit = value(i) >= axis_limit - 1e-3f;
		const bool at_negative_limit = value(i) <= -axis_limit + 1e-3f;

		if ((at_positive_limit && derivative(i) > 0.f) || (at_negative_limit && derivative(i) < 0.f)) {
			derivative(i) = 0.f;
		}
	}
}

void updateVectorLowPass(Vector3f &state, const Vector3f &input, float dt, float time_constant)
{
	const float tc = math::max(time_constant, 0.f);

	if (tc <= 1e-4f || dt <= 0.f) {
		state = input;
		return;
	}

	const float alpha = math::constrain(dt / (tc + dt), 0.f, 1.f);
	state += (input - state) * alpha;
}

Matrix3f fluInertiaToFrd(const Matrix3f &inertia_flu)
{
	const Vector3f sign{1.f, -1.f, -1.f};
	Matrix3f inertia_frd{};

	for (int row = 0; row < 3; row++) {
		for (int column = 0; column < 3; column++) {
			inertia_frd(row, column) = sign(row) * inertia_flu(row, column) * sign(column);
		}
	}

	return inertia_frd;
}

Vector3f fluVectorToFrd(const Vector3f &vector_flu)
{
	return Vector3f{vector_flu(0), -vector_flu(1), -vector_flu(2)};
}
}

MulticopterRateControl::MulticopterRateControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_vehicle_thrust_setpoint_pub(vtol ? ORB_ID(vehicle_thrust_setpoint_virtual_mc) : ORB_ID(vehicle_thrust_setpoint)),
	_vehicle_torque_setpoint_pub(vtol ? ORB_ID(vehicle_torque_setpoint_virtual_mc) : ORB_ID(vehicle_torque_setpoint)),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	_vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	_param_ca_airframe = param_find("CA_AIRFRAME");

	parameters_updated();
	_controller_status_pub.advertise();
}

MulticopterRateControl::~MulticopterRateControl()
{
	perf_free(_loop_perf);
}

bool
MulticopterRateControl::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void
MulticopterRateControl::parameters_updated()
{
	if (_param_ca_airframe != PARAM_INVALID) {
		param_get(_param_ca_airframe, &_ca_airframe);
	}

	// rate control parameters
	// The controller gain K is used to convert the parallel (P + I/s + sD) form
	// to the ideal (K * [1 + 1/sTi + sTd]) form
	const Vector3f rate_k = Vector3f(_param_mc_rollrate_k.get(), _param_mc_pitchrate_k.get(), _param_mc_yawrate_k.get());

	_rate_control.setPidGains(
		rate_k.emult(Vector3f(_param_mc_rollrate_p.get(), _param_mc_pitchrate_p.get(), _param_mc_yawrate_p.get())),
		rate_k.emult(Vector3f(_param_mc_rollrate_i.get(), _param_mc_pitchrate_i.get(), _param_mc_yawrate_i.get())),
		rate_k.emult(Vector3f(_param_mc_rollrate_d.get(), _param_mc_pitchrate_d.get(), _param_mc_yawrate_d.get())));

	_rate_control.setIntegratorLimit(
		Vector3f(_param_mc_rr_int_lim.get(), _param_mc_pr_int_lim.get(), _param_mc_yr_int_lim.get()));

	_rate_control.setFeedForwardGain(
		Vector3f(_param_mc_rollrate_ff.get(), _param_mc_pitchrate_ff.get(), _param_mc_yawrate_ff.get()));


	// manual rate control acro mode rate limits
	_acro_rate_max = Vector3f(radians(_param_mc_acro_r_max.get()), radians(_param_mc_acro_p_max.get()),
				  radians(_param_mc_acro_y_max.get()));

	_output_lpf_yaw.setCutoffFreq(_param_mc_yaw_tq_cutoff.get());
}

void
MulticopterRateControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	// Check if parameters have changed
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams();
		parameters_updated();
	}

	/* run controller on gyro changes */
	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {

		const hrt_abstime now = angular_velocity.timestamp_sample;

		// Guard against too small (< 0.125ms) and too large (> 20ms) dt's.
		const float dt = math::constrain(((now - _last_run) * 1e-6f), 0.000125f, 0.02f);
		_last_run = now;

		const Vector3f rates{angular_velocity.xyz};
		const Vector3f angular_accel{angular_velocity.xyz_derivative};

		/* check for updates in other topics */
		_vehicle_control_mode_sub.update(&_vehicle_control_mode);

		if (_vehicle_land_detected_sub.updated()) {
			vehicle_land_detected_s vehicle_land_detected;

			if (_vehicle_land_detected_sub.copy(&vehicle_land_detected)) {
				_landed = vehicle_land_detected.landed;
				_maybe_landed = vehicle_land_detected.maybe_landed;
			}
		}

		_vehicle_status_sub.update(&_vehicle_status);

		if (_ca_airframe == 16 && _vehicle_control_mode.flag_control_rates_enabled
		    && (_vehicle_control_mode.flag_control_position_enabled
			|| _vehicle_control_mode.flag_control_offboard_enabled)) {
			if (runHnuterControl(angular_velocity, dt, rates)) {
				perf_end(_loop_perf);
				return;
			}
		}

		// use rates setpoint topic
		vehicle_rates_setpoint_s vehicle_rates_setpoint{};

		if (_vehicle_control_mode.flag_control_manual_enabled && !_vehicle_control_mode.flag_control_attitude_enabled) {
			// generate the rate setpoint from sticks
			manual_control_setpoint_s manual_control_setpoint;

			if (_manual_control_setpoint_sub.update(&manual_control_setpoint)) {
				// manual rates control - ACRO mode
				const Vector3f man_rate_sp{
					math::superexpo(manual_control_setpoint.roll, _param_mc_acro_expo.get(), _param_mc_acro_supexpo.get()),
					math::superexpo(-manual_control_setpoint.pitch, _param_mc_acro_expo.get(), _param_mc_acro_supexpo.get()),
					math::superexpo(manual_control_setpoint.yaw, _param_mc_acro_expo_y.get(), _param_mc_acro_supexpoy.get())};

				_rates_setpoint = man_rate_sp.emult(_acro_rate_max);
				_thrust_setpoint(2) = -(manual_control_setpoint.throttle + 1.f) * .5f;
				_thrust_setpoint(0) = _thrust_setpoint(1) = 0.f;

				// publish rate setpoint
				vehicle_rates_setpoint.roll = _rates_setpoint(0);
				vehicle_rates_setpoint.pitch = _rates_setpoint(1);
				vehicle_rates_setpoint.yaw = _rates_setpoint(2);
				_thrust_setpoint.copyTo(vehicle_rates_setpoint.thrust_body);
				vehicle_rates_setpoint.timestamp = hrt_absolute_time();

				_vehicle_rates_setpoint_pub.publish(vehicle_rates_setpoint);
			}

		} else if (_vehicle_rates_setpoint_sub.update(&vehicle_rates_setpoint)) {
			if (_vehicle_rates_setpoint_sub.copy(&vehicle_rates_setpoint)) {
				_rates_setpoint(0) = PX4_ISFINITE(vehicle_rates_setpoint.roll)  ? vehicle_rates_setpoint.roll  : rates(0);
				_rates_setpoint(1) = PX4_ISFINITE(vehicle_rates_setpoint.pitch) ? vehicle_rates_setpoint.pitch : rates(1);
				_rates_setpoint(2) = PX4_ISFINITE(vehicle_rates_setpoint.yaw)   ? vehicle_rates_setpoint.yaw   : rates(2);
				_thrust_setpoint = Vector3f(vehicle_rates_setpoint.thrust_body);
			}
		}

		// run the rate controller
		if (_vehicle_control_mode.flag_control_rates_enabled) {

			// reset integral if disarmed
			if (!_vehicle_control_mode.flag_armed || _vehicle_status.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
				_rate_control.resetIntegral();
			}

			// update saturation status from control allocation feedback
			control_allocator_status_s control_allocator_status;

			if (_control_allocator_status_sub.update(&control_allocator_status)) {
				Vector<bool, 3> saturation_positive;
				Vector<bool, 3> saturation_negative;

				if (!control_allocator_status.torque_setpoint_achieved) {
					for (size_t i = 0; i < 3; i++) {
						if (control_allocator_status.unallocated_torque[i] > FLT_EPSILON) {
							saturation_positive(i) = true;

						} else if (control_allocator_status.unallocated_torque[i] < -FLT_EPSILON) {
							saturation_negative(i) = true;
						}
					}
				}

				// TODO: send the unallocated value directly for better anti-windup
				_rate_control.setSaturationStatus(saturation_positive, saturation_negative);
			}

			// run rate controller
			Vector3f torque_setpoint =
				_rate_control.update(rates, _rates_setpoint, angular_accel, dt, _maybe_landed || _landed);

			// apply low-pass filtering on yaw axis to reduce high frequency torque caused by rotor acceleration
			torque_setpoint(2) = _output_lpf_yaw.update(torque_setpoint(2), dt);

			// publish rate controller status
			rate_ctrl_status_s rate_ctrl_status{};
			_rate_control.getRateControlStatus(rate_ctrl_status);
			rate_ctrl_status.timestamp = hrt_absolute_time();
			_controller_status_pub.publish(rate_ctrl_status);

			// publish thrust and torque setpoints
			vehicle_thrust_setpoint_s vehicle_thrust_setpoint{};
			vehicle_torque_setpoint_s vehicle_torque_setpoint{};

			_thrust_setpoint.copyTo(vehicle_thrust_setpoint.xyz);
			vehicle_torque_setpoint.xyz[0] = PX4_ISFINITE(torque_setpoint(0)) ? torque_setpoint(0) : 0.f;
			vehicle_torque_setpoint.xyz[1] = PX4_ISFINITE(torque_setpoint(1)) ? torque_setpoint(1) : 0.f;
			vehicle_torque_setpoint.xyz[2] = PX4_ISFINITE(torque_setpoint(2)) ? torque_setpoint(2) : 0.f;

			// scale setpoints by battery status if enabled
			if (_param_mc_bat_scale_en.get()) {
				if (_battery_status_sub.updated()) {
					battery_status_s battery_status;

					if (_battery_status_sub.copy(&battery_status) && battery_status.connected && battery_status.scale > 0.f) {
						_battery_status_scale = battery_status.scale;
					}
				}

				if (_battery_status_scale > 0.f) {
					for (int i = 0; i < 3; i++) {
						vehicle_thrust_setpoint.xyz[i] = math::constrain(vehicle_thrust_setpoint.xyz[i] * _battery_status_scale, -1.f, 1.f);
						vehicle_torque_setpoint.xyz[i] = math::constrain(vehicle_torque_setpoint.xyz[i] * _battery_status_scale, -1.f, 1.f);
					}
				}
			}

			vehicle_thrust_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
			_vehicle_thrust_setpoint_pub.publish(vehicle_thrust_setpoint);

			vehicle_torque_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_torque_setpoint.timestamp = hrt_absolute_time();
			_vehicle_torque_setpoint_pub.publish(vehicle_torque_setpoint);

			updateActuatorControlsStatus(vehicle_torque_setpoint, dt);

		}
	}

	perf_end(_loop_perf);
}

bool MulticopterRateControl::runHnuterControl(const vehicle_angular_velocity_s &angular_velocity, float dt,
		const matrix::Vector3f &rates)
{
	if (_ca_airframe != 16) {
		return false;
	}

	const hrt_abstime now = angular_velocity.timestamp_sample;

	vehicle_odometry_s odom{};
	vehicle_attitude_s att{};
	trajectory_setpoint_s traj_sp{};
	vehicle_attitude_setpoint_s att_sp{};
	vehicle_acceleration_s accel{};
	hnuter_actuator_feedback_s actuator_feedback{};

	const bool have_odom = _vehicle_odometry_sub.copy(&odom);
	const bool have_att = _vehicle_attitude_sub.copy(&att);
	const bool have_traj = _trajectory_setpoint_sub.copy(&traj_sp);
	const bool have_att_sp = _vehicle_attitude_setpoint_sub.copy(&att_sp);
	const bool have_accel = _vehicle_acceleration_sub.copy(&accel);
	const bool have_actuator_feedback = _hnuter_actuator_feedback_sub.copy(&actuator_feedback)
					    && actuator_feedback.rotor_valid_mask == 0x1f
					    && actuator_feedback.servo_valid_mask == 0x0f
					    && actuator_feedback.timestamp != 0
					    && now >= actuator_feedback.timestamp
					    && now - actuator_feedback.timestamp < 100000;

	if (!_vehicle_control_mode.flag_armed || !have_odom || !have_att || !have_traj) {
		resetHnuterControllerState();
		_hnuter_prev_armed = false;
		_hnuter_prev_landed = _landed;
		_hnuter_armed_time = 0;

		vehicle_thrust_setpoint_s vehicle_thrust_setpoint{};
		vehicle_torque_setpoint_s vehicle_torque_setpoint{};

		vehicle_thrust_setpoint.xyz[0] = 0.f;
		vehicle_thrust_setpoint.xyz[1] = 0.f;
		vehicle_thrust_setpoint.xyz[2] = 0.f;
		vehicle_torque_setpoint.xyz[0] = 0.f;
		vehicle_torque_setpoint.xyz[1] = 0.f;
		vehicle_torque_setpoint.xyz[2] = 0.f;

		vehicle_thrust_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
		vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
		_vehicle_thrust_setpoint_pub.publish(vehicle_thrust_setpoint);

		vehicle_torque_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
		vehicle_torque_setpoint.timestamp = vehicle_thrust_setpoint.timestamp;
		_vehicle_torque_setpoint_pub.publish(vehicle_torque_setpoint);

		updateActuatorControlsStatus(vehicle_torque_setpoint, dt);
		return true;
	}

	if (_vehicle_control_mode.flag_armed && !_hnuter_prev_armed) {
		_hnuter_armed_time = now;
		resetHnuterControllerState();
	}

	if (_hnuter_armed_time == 0) {
		_hnuter_armed_time = now;
	}

	_hnuter_prev_armed = _vehicle_control_mode.flag_armed;
	_hnuter_prev_landed = _landed;

	matrix::Vector3f f_body{};
	matrix::Vector3f tau_c{};
	matrix::Vector3f force_derivative_body{};
	matrix::Vector3f torque_derivative_body{};
	matrix::Vector3f body_jerk{};
	matrix::Vector3f angular_jerk{};
	const int32_t hn_ctrl_mode = _param_hn_ctrl_mode.get();
	bool control_ok = false;
	bool publish_wrench_rate = false;

	if (hn_ctrl_mode == 0) {
		_hnuter_lqri_fallback_warned = false;
		control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
						 f_body, tau_c);

	} else if (hn_ctrl_mode == 1 && have_accel) {
		_hnuter_lqri_fallback_warned = false;
		matrix::Vector3f f_pid{};
		matrix::Vector3f tau_pid{};
		matrix::Vector3f f_lqri{};
		matrix::Vector3f tau_lqri{};
		const float force_blend = math::constrain(_param_hn_lqri_f_blend.get(), 0.f, 1.f);
		const float torque_blend = math::constrain(_param_hn_lqri_t_blend.get(), 0.f, 1.f);

		const bool pid_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
				    f_pid, tau_pid);
		const bool lqri_ok = runHnuterLqriControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, accel, have_att_sp,
				     torque_blend, f_lqri, tau_lqri);

		if (pid_ok && lqri_ok) {
			f_body = f_pid * (1.f - force_blend) + f_lqri * force_blend;
			tau_c = tau_pid * (1.f - torque_blend) + tau_lqri * torque_blend;
			control_ok = true;

			if (_param_hn_lqri_debug.get() > 0 && now - _hnuter_lqri_blend_debug_time > 1_s) {
				PX4_INFO("HN LQRI blend f=%.2f t=%.2f | fz pid/lqri/final %.2f %.2f %.2f",
					 (double)force_blend, (double)torque_blend,
					 (double)f_pid(2), (double)f_lqri(2), (double)f_body(2));
				PX4_INFO("HN LQRI tau pid %.3f %.3f %.3f",
					 (double)tau_pid(0), (double)tau_pid(1), (double)tau_pid(2));
				PX4_INFO("HN LQRI tau lqri %.3f %.3f %.3f | final %.3f %.3f %.3f",
					 (double)tau_lqri(0), (double)tau_lqri(1), (double)tau_lqri(2),
					 (double)tau_c(0), (double)tau_c(1), (double)tau_c(2));
				_hnuter_lqri_blend_debug_time = now;
			}

		} else if (pid_ok) {
			if (!_hnuter_lqri_fallback_warned) {
				PX4_WARN("HN_CTRL_MODE 1 LQRI failed, falling back to PID");
				_hnuter_lqri_fallback_warned = true;
			}

			f_body = f_pid;
			tau_c = tau_pid;
			control_ok = true;
		}

	} else if (hn_ctrl_mode == 1) {
		if (!_hnuter_lqri_fallback_warned) {
			PX4_WARN("HN_CTRL_MODE 1 needs vehicle_acceleration, falling back to PID");
			_hnuter_lqri_fallback_warned = true;
		}

		control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
						 f_body, tau_c);

	} else if (hn_ctrl_mode == 2 && have_accel) {
		_hnuter_lqri_fallback_warned = false;
		control_ok = runHnuterLqriControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, accel, have_att_sp,
						  1.f, f_body, tau_c);

	} else if (hn_ctrl_mode == 2) {
		if (!_hnuter_lqri_fallback_warned) {
			PX4_WARN("HN_CTRL_MODE 2 needs vehicle_acceleration, falling back to PID");
			_hnuter_lqri_fallback_warned = true;
		}

		control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
						 f_body, tau_c);

	} else if ((hn_ctrl_mode == 3 || hn_ctrl_mode == 4) && have_accel) {
		_hnuter_lqri_fallback_warned = false;
		control_ok = runHnuterLqriControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, accel, have_att_sp,
						  1.f, f_body, tau_c, &force_derivative_body, &torque_derivative_body,
						  &body_jerk, &angular_jerk);
		publish_wrench_rate = control_ok;

	} else if (hn_ctrl_mode == 3 || hn_ctrl_mode == 4) {
		if (!_hnuter_lqri_fallback_warned) {
			PX4_WARN("HN_CTRL_MODE %d needs vehicle_acceleration, falling back to PID", (int)hn_ctrl_mode);
			_hnuter_lqri_fallback_warned = true;
		}

		control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
						 f_body, tau_c);

	} else if (hn_ctrl_mode == 5 && have_accel && have_actuator_feedback) {
		_hnuter_lqri_fallback_warned = false;
		control_ok = runHnuterPaperLqriControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, accel,
						      actuator_feedback, have_att_sp, f_body, tau_c,
						      force_derivative_body, torque_derivative_body,
						      body_jerk, angular_jerk);
		publish_wrench_rate = control_ok;

	} else if (hn_ctrl_mode == 5) {
		if (!_hnuter_lqri_fallback_warned) {
			PX4_WARN("HN_CTRL_MODE 5 feedback unavailable, using mode 4 safety control");
			_hnuter_lqri_fallback_warned = true;
		}

		if (have_accel) {
			control_ok = runHnuterLqriControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, accel,
							  have_att_sp, 1.f, f_body, tau_c,
							  &force_derivative_body, &torque_derivative_body,
							  &body_jerk, &angular_jerk);
			publish_wrench_rate = control_ok;

		} else {
			control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp,
							 have_att_sp, f_body, tau_c);
		}

	} else {
		if (!_hnuter_lqri_fallback_warned) {
			PX4_WARN("Unsupported HN_CTRL_MODE, falling back to PID");
			_hnuter_lqri_fallback_warned = true;
		}

		control_ok = runHnuterPidControl(angular_velocity, dt, rates, odom, att, traj_sp, att_sp, have_att_sp,
						 f_body, tau_c);
	}

	if (!control_ok) {
		return true;
	}

	vehicle_thrust_setpoint_s vehicle_thrust_setpoint{};
	vehicle_torque_setpoint_s vehicle_torque_setpoint{};

	const hnuter::ModelParams model = hnuter::modelParams();
	applyHnuterYawExcitation(angular_velocity, hn_ctrl_mode, model, tau_c);
	const hrt_abstime publish_time = hrt_absolute_time();

	if (publish_wrench_rate) {
		_hnuter_mode3_prev_force_body = f_body;
		_hnuter_mode3_prev_tau = tau_c;
		_hnuter_mode3_prev_wrench_time = publish_time;
		_hnuter_mode3_wrench_rate_initialized = true;

	} else {
		_hnuter_mode3_wrench_rate_initialized = false;
		_hnuter_mode3_prev_wrench_time = 0;
	}

	vehicle_thrust_setpoint.xyz[0] = f_body(0) / model.max_front_thrust;
	vehicle_thrust_setpoint.xyz[1] = f_body(1) / model.max_front_thrust;
	vehicle_thrust_setpoint.xyz[2] = f_body(2) / (model.mass * model.gravity * 2.0f);
	vehicle_torque_setpoint.xyz[0] = tau_c(0) / (model.max_front_thrust * model.l1);
	vehicle_torque_setpoint.xyz[1] = -tau_c(1) / (model.max_tail_thrust * model.l2);
	vehicle_torque_setpoint.xyz[2] = tau_c(2) / (model.max_front_thrust * model.l1);

	vehicle_thrust_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
	vehicle_thrust_setpoint.timestamp = publish_time;
	_vehicle_thrust_setpoint_pub.publish(vehicle_thrust_setpoint);

	vehicle_torque_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
	vehicle_torque_setpoint.timestamp = vehicle_thrust_setpoint.timestamp;
	_vehicle_torque_setpoint_pub.publish(vehicle_torque_setpoint);

	if (publish_wrench_rate) {
		hnuter_wrench_rate_setpoint_s wrench_rate_setpoint{};
		wrench_rate_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
		wrench_rate_setpoint.timestamp = vehicle_thrust_setpoint.timestamp;

		for (int i = 0; i < 3; i++) {
			wrench_rate_setpoint.force_derivative[i] = force_derivative_body(i);
			wrench_rate_setpoint.torque_derivative[i] = torque_derivative_body(i);
			wrench_rate_setpoint.body_jerk[i] = body_jerk(i);
			wrench_rate_setpoint.angular_jerk[i] = angular_jerk(i);
		}

		_hnuter_wrench_rate_setpoint_pub.publish(wrench_rate_setpoint);
	}

	updateActuatorControlsStatus(vehicle_torque_setpoint, dt);
	return true;
}

bool MulticopterRateControl::runHnuterPidControl(const vehicle_angular_velocity_s &angular_velocity, float dt,
		const matrix::Vector3f &rates, const vehicle_odometry_s &odom, const vehicle_attitude_s &att,
		const trajectory_setpoint_s &traj_sp, const vehicle_attitude_setpoint_s &att_sp, bool have_att_sp,
		matrix::Vector3f &f_body, matrix::Vector3f &tau_c)
{
	const hrt_abstime now = angular_velocity.timestamp_sample;
	const hnuter::ModelParams model = hnuter::modelParams();

	const matrix::Vector3f pos{odom.position};
	const matrix::Vector3f vel{odom.velocity};

	matrix::Vector3f pos_sp{};
	matrix::Vector3f vel_sp{};
	matrix::Vector3f acc_ff{};
	fillHnuterTrajectorySetpoint(traj_sp, pos, pos_sp, vel_sp, acc_ff);

	const float takeoff_tilt_suppress_time_s = 1.f;
	const float takeoff_xy_lock_time_s = 3.f;
	const float xy_lock_kp_scale = 0.8f;
	const float max_acc_xy_default = 20.f;
	const float max_acc_z = 20.f;
	const float xy_lock_max_acc_xy = 3.f;
	const float takeoff_tilt_limit_rad = math::radians(20.f);
	const float xy_lock_tilt_limit_rad = math::radians(30.f);
	const float default_tilt_limit_rad = math::radians(45.f);

	const float time_since_armed_s = (_hnuter_armed_time != 0) ? math::constrain(((now - _hnuter_armed_time) * 1e-6f), 0.f,
					    100.f) : 100.f;

	const bool tilt_suppress_active = time_since_armed_s < takeoff_tilt_suppress_time_s;
	const bool xy_lock_active = (time_since_armed_s >= takeoff_tilt_suppress_time_s) && (time_since_armed_s < takeoff_xy_lock_time_s);

	if (xy_lock_active) {
		if (!_hnuter_xy_lock_initialized) {
			_hnuter_xy_lock_position = pos.xy();
			_hnuter_xy_lock_initialized = true;
		}

		pos_sp(0) = _hnuter_xy_lock_position(0);
		pos_sp(1) = _hnuter_xy_lock_position(1);
	}

	const matrix::Vector3f pos_error = pos_sp - pos;
	const matrix::Vector3f vel_error = vel_sp - vel;

	_hnuter_integral_pos_error += pos_error * dt;
	_hnuter_integral_pos_error(0) = math::constrain(_hnuter_integral_pos_error(0), -1.f, 1.f);
	_hnuter_integral_pos_error(1) = math::constrain(_hnuter_integral_pos_error(1), -1.f, 1.f);
	_hnuter_integral_pos_error(2) = math::constrain(_hnuter_integral_pos_error(2), -2.f, 2.f);

	matrix::SquareMatrix<float, 3> Kp;
	Kp.setZero();
	Kp(0, 0) = 2.5f;
	Kp(1, 1) = 2.5f;
	Kp(2, 2) = 8.f;

	if (xy_lock_active) {
		Kp(0, 0) *= xy_lock_kp_scale;
		Kp(1, 1) *= xy_lock_kp_scale;
	}

	matrix::SquareMatrix<float, 3> Dp;
	Dp.setZero();
	Dp(0, 0) = 1.8f;
	Dp(1, 1) = 1.8f;
	Dp(2, 2) = 4.f;

	const matrix::Vector3f K_pos_I{0.f, 0.f, 3.f};

	matrix::Vector3f acc_des = acc_ff + Kp * pos_error + Dp * vel_error + K_pos_I.emult(_hnuter_integral_pos_error);

	const float max_acc_xy = xy_lock_active ? xy_lock_max_acc_xy : max_acc_xy_default;
	acc_des(0) = math::constrain(acc_des(0), -max_acc_xy, max_acc_xy);
	acc_des(1) = math::constrain(acc_des(1), -max_acc_xy, max_acc_xy);
	acc_des(2) = math::constrain(acc_des(2), -max_acc_z, max_acc_z);

	const Dcmf R{Quatf(att.q)};
	const matrix::Vector3f gravity_vec{0.f, 0.f, model.gravity};
	const matrix::Vector3f f_world = model.mass * (acc_des - gravity_vec);
	f_body = R.transpose() * f_world;

	if (tilt_suppress_active) {
		f_body(0) = 0.f;
		f_body(1) = 0.f;
	}

	const float tilt_limit = tilt_suppress_active ? takeoff_tilt_limit_rad : (xy_lock_active ? xy_lock_tilt_limit_rad : default_tilt_limit_rad);
	const float fz_abs = fabsf(f_body(2));

	if (fz_abs > 1e-3f) {
		const float max_xy = fz_abs * tanf(tilt_limit);
		const float fxy_norm = f_body.xy().norm();

		if (fxy_norm > max_xy && fxy_norm > 1e-5f) {
			f_body(0) *= max_xy / fxy_norm;
			f_body(1) *= max_xy / fxy_norm;
		}

	} else {
		f_body(0) = 0.f;
		f_body(1) = 0.f;
	}

	Dcmf R_des{};
	bool r_des_valid = false;
	float yaw_rate_sp = 0.f;

	const bool use_external_attitude_sp = _vehicle_control_mode.flag_control_offboard_enabled
					      && !_vehicle_control_mode.flag_control_position_enabled
					      && !_vehicle_control_mode.flag_control_velocity_enabled
					      && !_vehicle_control_mode.flag_control_altitude_enabled;

	if (have_att_sp && use_external_attitude_sp) {
		const Quatf q_d{att_sp.q_d};

		if (q_d.isAllFinite()) {
			R_des = Dcmf{q_d};
			r_des_valid = true;
		}

		if (PX4_ISFINITE(att_sp.yaw_sp_move_rate)) {
			yaw_rate_sp = att_sp.yaw_sp_move_rate;
		}
	}

	if (!r_des_valid) {
		const Eulerf euler_cur{R};
		float yaw_sp = euler_cur.psi();

		if (PX4_ISFINITE(traj_sp.yaw)) {
			yaw_sp = traj_sp.yaw;
		}

		R_des = Dcmf{Eulerf{0.f, 0.f, yaw_sp}};
		r_des_valid = true;

		if (PX4_ISFINITE(traj_sp.yawspeed)) {
			yaw_rate_sp = traj_sp.yawspeed;
		}
	}

	const matrix::Matrix3f e_rm = 0.5f * (R_des.transpose() * R - R.transpose() * R_des);
	const matrix::Vector3f e_R{e_rm(2, 1), e_rm(0, 2), e_rm(1, 0)};

	_hnuter_integral_e_R += e_R * dt;
	_hnuter_integral_e_R(0) = math::constrain(_hnuter_integral_e_R(0), -1.5f, 1.5f);
	_hnuter_integral_e_R(1) = math::constrain(_hnuter_integral_e_R(1), -1.5f, 1.5f);
	_hnuter_integral_e_R(2) = math::constrain(_hnuter_integral_e_R(2), -1.5f, 1.5f);

	const matrix::Vector3f KR{1.5f, 1.5f, 1.5f};
	const matrix::Vector3f Domega{1.2f, 1.2f, 1.2f};
	const matrix::Vector3f KI{0.f, 0.f, 0.f};

	const matrix::Vector3f target_attitude_rate{0.f, 0.f, yaw_rate_sp};
	const matrix::Vector3f omega_error = rates - R.transpose() * R_des * target_attitude_rate;

	tau_c = -KR.emult(e_R) - KI.emult(_hnuter_integral_e_R) - Domega.emult(omega_error);
	const float yaw_torque_limit = math::constrain(_param_hn_yaw_torque_limit.get(), 0.05f, 10.f);
	tau_c(2) = math::constrain(tau_c(2), -yaw_torque_limit, yaw_torque_limit);
	return true;
}

void MulticopterRateControl::applyHnuterYawExcitation(const vehicle_angular_velocity_s &angular_velocity,
		int32_t hn_ctrl_mode, const hnuter::ModelParams &model, matrix::Vector3f &tau_c)
{
	const int32_t excitation_mode = _param_hn_yaw_excitation_enable.get();
	const float yaw_torque_limit = math::constrain(_param_hn_yaw_torque_limit.get(), 0.05f, 10.f);
	const float excitation_torque = math::constrain(fabsf(_param_hn_yaw_excitation_torque.get()), 0.f,
				 yaw_torque_limit);

	if (excitation_mode <= 0 || excitation_torque <= 1e-4f || _hnuter_armed_time == 0) {
		return;
	}

	const hrt_abstime now = angular_velocity.timestamp_sample;
	const float excitation_period_s = math::constrain(_param_hn_yaw_excitation_period.get(), 0.5f, 20.f);
	const float time_since_armed_s = math::constrain((now - _hnuter_armed_time) * 1e-6f, 0.f, 1000.f);
	const float phase_s = fmodf(time_since_armed_s, excitation_period_s);
	const float phase = phase_s / excitation_period_s;
	const float injected_torque = (phase < 0.5f ? 1.f : -1.f) * excitation_torque;
	const float base_torque = tau_c(2);

	if (excitation_mode == 2) {
		tau_c(2) = injected_torque;

	} else {
		tau_c(2) += injected_torque;
	}

	tau_c(2) = math::constrain(tau_c(2), -yaw_torque_limit, yaw_torque_limit);

	if (_param_hn_lqri_debug.get() > 0 && now - _hnuter_yaw_excitation_debug_time > 1_s) {
		const float predicted_yaw_accel = tau_c(2) / math::max(model.inertia(2), 1e-4f);

		PX4_INFO("HN YAW EXC mode %d ctrl %d | tq base/inj/final %.3f %.3f %.3f",
			 (int)excitation_mode, (int)hn_ctrl_mode,
			 (double)base_torque, (double)injected_torque, (double)tau_c(2));
		PX4_INFO("HN YAW EXC rate/acc %.3f %.3f | pred acc %.2f | phase/per %.2f %.2f",
			 (double)angular_velocity.xyz[2], (double)angular_velocity.xyz_derivative[2],
			 (double)predicted_yaw_accel, (double)phase, (double)excitation_period_s);
		_hnuter_yaw_excitation_debug_time = now;
	}
}

void MulticopterRateControl::resetHnuterControllerState()
{
	_hnuter_integral_pos_error.setZero();
	_hnuter_integral_e_R.setZero();
	_hnuter_lqri_integral_pos_error.setZero();
	_hnuter_lqri_integral_e_R.setZero();
	_hnuter_lqri_acc_des.setZero();
	_hnuter_lqri_ang_acc_des.setZero();
	_hnuter_lqri_accel_world_filt.setZero();
	_hnuter_lqri_ang_accel_filt.setZero();
	_hnuter_mode3_prev_force_body.setZero();
	_hnuter_mode3_prev_tau.setZero();
	_hnuter_paper_integral_pos_error.setZero();
	_hnuter_paper_integral_attitude_error.setZero();
	_hnuter_paper_accel_world_filt.setZero();
	_hnuter_paper_ang_accel_filt.setZero();
	_hnuter_paper_yaw_reference = 0.f;
	_hnuter_xy_lock_initialized = false;
	_hnuter_lqri_initialized = false;
	_hnuter_mode3_wrench_rate_initialized = false;
	_hnuter_paper_initialized = false;
	_hnuter_paper_yaw_reference_initialized = false;
	_hnuter_mode3_prev_wrench_time = 0;
	_hnuter_lqri_debug_time = 0;
	_hnuter_lqri_blend_debug_time = 0;
	_hnuter_yaw_excitation_debug_time = 0;
}

bool MulticopterRateControl::runHnuterLqriControl(const vehicle_angular_velocity_s &angular_velocity, float dt,
		const matrix::Vector3f &rates, const vehicle_odometry_s &odom, const vehicle_attitude_s &att,
		const trajectory_setpoint_s &traj_sp, const vehicle_attitude_setpoint_s &att_sp,
		const vehicle_acceleration_s &accel, bool have_att_sp, float torque_blend,
		matrix::Vector3f &f_body, matrix::Vector3f &tau_c,
		matrix::Vector3f *force_derivative_body, matrix::Vector3f *torque_derivative_body,
		matrix::Vector3f *body_jerk, matrix::Vector3f *angular_jerk)
{
	const hrt_abstime now = angular_velocity.timestamp_sample;
	const hnuter::ModelParams model = hnuter::modelParams();

	const matrix::Vector3f pos{odom.position};
	const matrix::Vector3f vel{odom.velocity};

	matrix::Vector3f pos_sp{};
	matrix::Vector3f vel_sp{};
	matrix::Vector3f acc_ff{};
	fillHnuterTrajectorySetpoint(traj_sp, pos, pos_sp, vel_sp, acc_ff);

	const float takeoff_tilt_suppress_time_s = 1.f;
	const float takeoff_xy_lock_time_s = 3.f;
	const float xy_lock_kp_scale = 0.8f;
	const float takeoff_tilt_limit_rad = math::radians(20.f);
	const float xy_lock_tilt_limit_rad = math::radians(30.f);
	const float default_tilt_limit_rad = math::radians(45.f);

	const float time_since_armed_s = (_hnuter_armed_time != 0) ? math::constrain(((now - _hnuter_armed_time) * 1e-6f), 0.f,
					    100.f) : 100.f;

	const bool tilt_suppress_active = time_since_armed_s < takeoff_tilt_suppress_time_s;
	const bool xy_lock_active = (time_since_armed_s >= takeoff_tilt_suppress_time_s) && (time_since_armed_s < takeoff_xy_lock_time_s);

	if (xy_lock_active) {
		if (!_hnuter_xy_lock_initialized) {
			_hnuter_xy_lock_position = pos.xy();
			_hnuter_xy_lock_initialized = true;
		}

		pos_sp(0) = _hnuter_xy_lock_position(0);
		pos_sp(1) = _hnuter_xy_lock_position(1);
	}

	const Dcmf R{Quatf(att.q)};
	const matrix::Vector3f gravity_vec{0.f, 0.f, model.gravity};
	const matrix::Vector3f measured_acc_body{accel.xyz};
	const matrix::Vector3f measured_acc_world_raw = R * measured_acc_body + gravity_vec;
	const matrix::Vector3f angular_accel_raw{angular_velocity.xyz_derivative};
	const float derivative_filter_tc = math::constrain(_param_hn_lqri_der_tc.get(), 0.f, 0.5f);
	const float acc_xy_limit = math::max(_param_hn_lqri_acc_xy.get(), 0.1f);
	const float acc_z_limit = math::max(_param_hn_lqri_acc_z.get(), 0.1f);

	if (!_hnuter_lqri_initialized) {
		_hnuter_lqri_acc_des = acc_ff;
		_hnuter_lqri_ang_acc_des.setZero();
		_hnuter_lqri_accel_world_filt = measured_acc_world_raw;
		_hnuter_lqri_ang_accel_filt.setZero();
		_hnuter_lqri_initialized = true;
	}

	updateVectorLowPass(_hnuter_lqri_accel_world_filt, measured_acc_world_raw, dt, derivative_filter_tc);
	updateVectorLowPass(_hnuter_lqri_ang_accel_filt, angular_accel_raw, dt, derivative_filter_tc);

	const matrix::Vector3f pos_error = pos_sp - pos;
	const matrix::Vector3f vel_error = vel_sp - vel;
	const matrix::Vector3f command_acc_error = acc_ff - _hnuter_lqri_acc_des;
	matrix::Vector3f measured_acc_error = _hnuter_lqri_acc_des - _hnuter_lqri_accel_world_filt;
	constrainVector3f(measured_acc_error, Vector3f{acc_xy_limit, acc_xy_limit, acc_z_limit});

	const float measured_acc_feedback_ramp = math::constrain((time_since_armed_s - takeoff_xy_lock_time_s) / 3.f, 0.f, 1.f);
	const float measured_acc_feedback = math::constrain(_param_hn_lqri_acc_fb.get(), 0.f, 1.f) * measured_acc_feedback_ramp;
	const matrix::Vector3f acc_error = command_acc_error * (1.f - measured_acc_feedback)
					   + measured_acc_error * measured_acc_feedback;

	_hnuter_lqri_integral_pos_error += pos_error * dt;
	_hnuter_lqri_integral_pos_error(0) = math::constrain(_hnuter_lqri_integral_pos_error(0), -1.f, 1.f);
	_hnuter_lqri_integral_pos_error(1) = math::constrain(_hnuter_lqri_integral_pos_error(1), -1.f, 1.f);
	_hnuter_lqri_integral_pos_error(2) = math::constrain(_hnuter_lqri_integral_pos_error(2), -2.f, 2.f);

	Dcmf R_des{};
	bool r_des_valid = false;
	float yaw_rate_sp = 0.f;

	const bool use_external_attitude_sp = _vehicle_control_mode.flag_control_offboard_enabled
					      && !_vehicle_control_mode.flag_control_position_enabled
					      && !_vehicle_control_mode.flag_control_velocity_enabled
					      && !_vehicle_control_mode.flag_control_altitude_enabled;

	if (have_att_sp && use_external_attitude_sp) {
		const Quatf q_d{att_sp.q_d};

		if (q_d.isAllFinite()) {
			R_des = Dcmf{q_d};
			r_des_valid = true;
		}

		if (PX4_ISFINITE(att_sp.yaw_sp_move_rate)) {
			yaw_rate_sp = att_sp.yaw_sp_move_rate;
		}
	}

	if (!r_des_valid) {
		const Eulerf euler_cur{R};
		float yaw_sp = euler_cur.psi();

		if (PX4_ISFINITE(traj_sp.yaw)) {
			yaw_sp = traj_sp.yaw;
		}

		R_des = Dcmf{Eulerf{0.f, 0.f, yaw_sp}};
		r_des_valid = true;

		if (PX4_ISFINITE(traj_sp.yawspeed)) {
			yaw_rate_sp = traj_sp.yawspeed;
		}
	}

	const matrix::Matrix3f e_rm = 0.5f * (R_des.transpose() * R - R.transpose() * R_des);
	const matrix::Vector3f e_R{e_rm(2, 1), e_rm(0, 2), e_rm(1, 0)};
	const bool attitude_recovery_active = fabsf(e_R(0)) > 0.35f || fabsf(e_R(1)) > 0.35f;

	_hnuter_lqri_integral_e_R += e_R * dt;
	_hnuter_lqri_integral_e_R(0) = math::constrain(_hnuter_lqri_integral_e_R(0), -1.5f, 1.5f);
	_hnuter_lqri_integral_e_R(1) = math::constrain(_hnuter_lqri_integral_e_R(1), -1.5f, 1.5f);
	_hnuter_lqri_integral_e_R(2) = math::constrain(_hnuter_lqri_integral_e_R(2), -1.5f, 1.5f);

	const matrix::Vector3f target_attitude_rate{0.f, 0.f, yaw_rate_sp};
	const matrix::Vector3f omega_sp = R.transpose() * R_des * target_attitude_rate;
	const matrix::Vector3f omega_error = rates - omega_sp;
	const matrix::Vector3f angular_accel = _hnuter_lqri_ang_accel_filt;
	const float torque_blend_for_state = math::constrain(torque_blend, 0.f, 1.f);

	if (torque_blend_for_state <= 0.001f) {
		_hnuter_lqri_ang_acc_des = angular_accel;
	}

	// The LQRI state uses measured angular acceleration relative to the trajectory reference.
	// PX4 has no angular-acceleration trajectory field, so the hover/reference value is zero.
	const matrix::Vector3f angular_accel_error = angular_accel;

	const float xy_scale = math::constrain(_param_hn_lqri_xy_scl.get(), 0.f, 2.f);
	const float z_scale = math::constrain(_param_hn_lqri_z_scl.get(), 0.f, 2.f);
	const float att_scale = math::constrain(_param_hn_lqri_att_scl.get(), 0.f, 2.f);
	const float rate_scale = math::constrain(_param_hn_lqri_rate_scl.get(), 0.f, 2.f);

	float error[24] {};

	for (int i = 0; i < 3; i++) {
		const float linear_scale = (i < 2) ? xy_scale : z_scale;

		error[i] = pos_error(i) * linear_scale;
		error[i + 3] = _hnuter_lqri_integral_pos_error(i) * linear_scale;
		error[i + 6] = vel_error(i) * linear_scale;
		error[i + 9] = acc_error(i) * linear_scale;
		error[i + 12] = e_R(i) * att_scale;
		error[i + 15] = _hnuter_lqri_integral_e_R(i) * att_scale;
		error[i + 18] = omega_error(i) * rate_scale;
		error[i + 21] = angular_accel_error(i) * rate_scale;
	}

	matrix::Vector3f jerk_des{};
	matrix::Vector3f angular_jerk_des{};

	for (int row = 0; row < 6; row++) {
		float u = 0.f;

		for (int col = 0; col < 24; col++) {
			if (row < 3) {
				u += hnuter::LQRI_K[row][col] * error[col];

			} else {
				u -= hnuter::LQRI_K[row][col] * error[col];
			}
		}

		if (row < 3) {
			jerk_des(row) = u;

		} else {
			angular_jerk_des(row - 3) = u;
		}
	}

	if (xy_lock_active) {
		jerk_des(0) *= xy_lock_kp_scale;
		jerk_des(1) *= xy_lock_kp_scale;
	}

	const float jerk_limit = math::max(_param_hn_lqri_jerk_lim.get(), 0.1f);
	const float angular_jerk_limit = math::max(_param_hn_lqri_aj_lim.get(), 0.1f);
	const float acc_leak = math::constrain(_param_hn_lqri_leak.get(), 0.f, 5.f);
	const float angular_acc_rp_limit = math::max(_param_hn_lqri_aa_rp.get(), 0.1f);
	const float angular_acc_y_limit = math::max(_param_hn_lqri_aa_y.get(), 0.1f);
	const float angular_acc_leak = math::constrain(_param_hn_lqri_aa_leak.get(), 0.f, 10.f);
	const float angular_acc_tracking = math::constrain(_param_hn_lqri_aa_track.get(), 0.f, 30.f);

	constrainVector3f(jerk_des, Vector3f{jerk_limit, jerk_limit, jerk_limit});
	constrainVector3f(angular_jerk_des, Vector3f{angular_jerk_limit, angular_jerk_limit, angular_jerk_limit});

	matrix::Vector3f angular_acc_target{
		-18.f * e_R(0) - 9.f * omega_error(0) - 0.8f * _hnuter_lqri_integral_e_R(0),
		-18.f * e_R(1) - 9.f * omega_error(1) - 0.8f * _hnuter_lqri_integral_e_R(1),
		-8.f * e_R(2) - 4.f * omega_error(2) - 0.4f * _hnuter_lqri_integral_e_R(2)
	};

	constrainVector3f(angular_acc_target,
			  Vector3f{angular_acc_rp_limit, angular_acc_rp_limit, angular_acc_y_limit});

	const matrix::Vector3f previous_acc_des = _hnuter_lqri_acc_des;
	const matrix::Vector3f previous_angular_acc_des = _hnuter_lqri_ang_acc_des;
	matrix::Vector3f acc_offset = _hnuter_lqri_acc_des - acc_ff;
	acc_offset *= math::constrain(1.f - acc_leak * dt, 0.f, 1.f);
	_hnuter_lqri_acc_des = acc_ff + acc_offset + jerk_des * dt;

	if (torque_blend_for_state > 0.001f) {
		_hnuter_lqri_ang_acc_des *= math::constrain(1.f - angular_acc_leak * dt, 0.f, 1.f);
		_hnuter_lqri_ang_acc_des += angular_jerk_des * dt;
		_hnuter_lqri_ang_acc_des += (angular_acc_target - _hnuter_lqri_ang_acc_des)
					     * math::constrain(angular_acc_tracking * dt, 0.f, 1.f);

	} else {
		_hnuter_lqri_ang_acc_des = angular_accel;
	}

	for (int i = 0; i < 3; i++) {
		const float limit = (i < 2) ? acc_xy_limit : acc_z_limit;
		_hnuter_lqri_acc_des(i) = math::constrain(_hnuter_lqri_acc_des(i), acc_ff(i) - limit, acc_ff(i) + limit);
	}

	constrainVector3f(_hnuter_lqri_ang_acc_des,
			  Vector3f{angular_acc_rp_limit, angular_acc_rp_limit, angular_acc_y_limit});

	matrix::Vector3f effective_jerk_des = jerk_des;
	matrix::Vector3f effective_angular_jerk_des = angular_jerk_des;

	if (dt > 1e-4f) {
		effective_jerk_des = (_hnuter_lqri_acc_des - previous_acc_des) / dt;
		effective_angular_jerk_des = (_hnuter_lqri_ang_acc_des - previous_angular_acc_des) / dt;
	}

	const matrix::Vector3f f_world = model.mass * (_hnuter_lqri_acc_des - gravity_vec);
	f_body = R.transpose() * f_world;

	if (tilt_suppress_active || attitude_recovery_active) {
		f_body(0) = 0.f;
		f_body(1) = 0.f;
	}

	const float tilt_limit = tilt_suppress_active ? takeoff_tilt_limit_rad : (xy_lock_active ? xy_lock_tilt_limit_rad : default_tilt_limit_rad);
	const float fz_abs = fabsf(f_body(2));

	if (fz_abs > 1e-3f) {
		const float max_xy = fz_abs * tanf(tilt_limit);
		const float fxy_norm = f_body.xy().norm();

		if (fxy_norm > max_xy && fxy_norm > 1e-5f) {
			f_body(0) *= max_xy / fxy_norm;
			f_body(1) *= max_xy / fxy_norm;
		}

	} else {
		f_body(0) = 0.f;
		f_body(1) = 0.f;
	}

	const matrix::Vector3f inertia = model.inertia;
	const matrix::Vector3f angular_momentum{inertia(0) * rates(0), inertia(1) * rates(1), inertia(2) * rates(2)};
	const matrix::Vector3f angular_acc_momentum{inertia(0) * _hnuter_lqri_ang_acc_des(0),
			inertia(1) * _hnuter_lqri_ang_acc_des(1),
			inertia(2) * _hnuter_lqri_ang_acc_des(2)};
	tau_c = angular_acc_momentum + rates.cross(angular_momentum);

	const Vector3f force_limits{model.max_front_thrust, model.max_front_thrust, model.mass * model.gravity * 2.f};
	const float yaw_torque_limit = math::constrain(_param_hn_yaw_torque_limit.get(), 0.05f, 10.f);
	const Vector3f torque_limits{model.max_front_thrust * model.l1, model.max_tail_thrust * model.l2, yaw_torque_limit};
	constrainVector3f(f_body, force_limits);
	constrainVector3f(tau_c, torque_limits);

	if (force_derivative_body != nullptr || torque_derivative_body != nullptr || body_jerk != nullptr || angular_jerk != nullptr) {
		matrix::Vector3f body_jerk_cmd = R.transpose() * effective_jerk_des;
		matrix::Vector3f force_derivative_cmd = R.transpose() * (model.mass * effective_jerk_des) - rates.cross(f_body);
		matrix::Vector3f torque_derivative_cmd =
			Vector3f{inertia(0) * effective_angular_jerk_des(0), inertia(1) * effective_angular_jerk_des(1),
			inertia(2) * effective_angular_jerk_des(2)}
			+ _hnuter_lqri_ang_acc_des.cross(angular_momentum)
			+ rates.cross(angular_acc_momentum);

		if (tilt_suppress_active || attitude_recovery_active) {
			body_jerk_cmd(0) = 0.f;
			body_jerk_cmd(1) = 0.f;
			force_derivative_cmd(0) = 0.f;
			force_derivative_cmd(1) = 0.f;
		}

		suppressDerivativeAwayFromLimit(f_body, force_limits, force_derivative_cmd);
		suppressDerivativeAwayFromLimit(tau_c, torque_limits, torque_derivative_cmd);

		if (force_derivative_body != nullptr) {
			*force_derivative_body = force_derivative_cmd;
		}

		if (torque_derivative_body != nullptr) {
			*torque_derivative_body = torque_derivative_cmd;
		}

		if (body_jerk != nullptr) {
			*body_jerk = body_jerk_cmd;
		}

		if (angular_jerk != nullptr) {
			*angular_jerk = effective_angular_jerk_des;
		}
	}

	if (_param_hn_lqri_debug.get() > 0 && now - _hnuter_lqri_debug_time > 1_s) {
		PX4_INFO("HN LQRI err p %.2f %.2f %.2f | v %.2f %.2f %.2f | aerr %.2f %.2f %.2f",
			 (double)pos_error(0), (double)pos_error(1), (double)pos_error(2),
			 (double)vel_error(0), (double)vel_error(1), (double)vel_error(2),
			 (double)acc_error(0), (double)acc_error(1), (double)acc_error(2));
		PX4_INFO("HN LQRI acc cmd err %.2f %.2f %.2f | meas err %.2f %.2f %.2f | fb/tc %.2f %.2f",
			 (double)command_acc_error(0), (double)command_acc_error(1), (double)command_acc_error(2),
			 (double)measured_acc_error(0), (double)measured_acc_error(1), (double)measured_acc_error(2),
			 (double)measured_acc_feedback, (double)derivative_filter_tc);
		PX4_INFO("HN LQRI cmd jerk %.2f %.2f %.2f | acc %.2f %.2f %.2f | ff %.2f %.2f %.2f",
			 (double)jerk_des(0), (double)jerk_des(1), (double)jerk_des(2),
			 (double)_hnuter_lqri_acc_des(0), (double)_hnuter_lqri_acc_des(1), (double)_hnuter_lqri_acc_des(2),
			 (double)acc_ff(0), (double)acc_ff(1), (double)acc_ff(2));
		PX4_INFO("HN LQRI effective jerk %.2f %.2f %.2f | angular %.2f %.2f %.2f",
			 (double)effective_jerk_des(0), (double)effective_jerk_des(1), (double)effective_jerk_des(2),
			 (double)effective_angular_jerk_des(0), (double)effective_angular_jerk_des(1),
			 (double)effective_angular_jerk_des(2));
		PX4_INFO("HN LQRI force %.2f %.2f %.2f | acc lim xy/z %.1f %.1f | leak %.2f",
			 (double)f_body(0), (double)f_body(1), (double)f_body(2),
			 (double)acc_xy_limit, (double)acc_z_limit, (double)acc_leak);
		PX4_INFO("HN LQRI att eR %.3f %.3f %.3f | werr %.3f %.3f %.3f | ajerk %.2f %.2f %.2f",
			 (double)e_R(0), (double)e_R(1), (double)e_R(2),
			 (double)omega_error(0), (double)omega_error(1), (double)omega_error(2),
			 (double)angular_jerk_des(0), (double)angular_jerk_des(1), (double)angular_jerk_des(2));
		PX4_INFO("HN LQRI angular acc state meas-ref %.2f %.2f %.2f",
			 (double)angular_accel_error(0), (double)angular_accel_error(1), (double)angular_accel_error(2));
		PX4_INFO("HN LQRI ang acc %.2f %.2f %.2f | target %.2f %.2f %.2f | trk %.1f rec %d",
			 (double)_hnuter_lqri_ang_acc_des(0), (double)_hnuter_lqri_ang_acc_des(1), (double)_hnuter_lqri_ang_acc_des(2),
			 (double)angular_acc_target(0), (double)angular_acc_target(1), (double)angular_acc_target(2),
			 (double)angular_acc_tracking, (int)attitude_recovery_active);
		PX4_INFO("HN LQRI torque %.3f %.3f %.3f | alim rp/y %.1f %.1f | tq_y %.2f | leak %.2f",
			 (double)tau_c(0), (double)tau_c(1), (double)tau_c(2),
			 (double)angular_acc_rp_limit, (double)angular_acc_y_limit,
			 (double)yaw_torque_limit, (double)angular_acc_leak);
		_hnuter_lqri_debug_time = now;
	}

	return true;
}

bool MulticopterRateControl::runHnuterPaperLqriControl(
	const vehicle_angular_velocity_s &angular_velocity, float dt, const matrix::Vector3f &rates,
	const vehicle_odometry_s &odom, const vehicle_attitude_s &att, const trajectory_setpoint_s &traj_sp,
	const vehicle_attitude_setpoint_s &att_sp, const vehicle_acceleration_s &accel,
	const hnuter_actuator_feedback_s &actuator_feedback, bool have_att_sp,
	matrix::Vector3f &f_body, matrix::Vector3f &tau_c,
	matrix::Vector3f &force_derivative_body, matrix::Vector3f &torque_derivative_body,
	matrix::Vector3f &body_jerk, matrix::Vector3f &angular_jerk)
{
	const hrt_abstime now = angular_velocity.timestamp_sample;
	const Vector3f position{odom.position};
	const Vector3f velocity{odom.velocity};
	Vector3f position_reference{};
	Vector3f velocity_reference{};
	Vector3f acceleration_reference{};
	fillHnuterTrajectorySetpoint(traj_sp, position, position_reference, velocity_reference, acceleration_reference);
	Vector3f acceleration_jerk_reference{};

	for (int i = 0; i < 3; i++) {
		if (PX4_ISFINITE(traj_sp.jerk[i])) {
			acceleration_jerk_reference(i) = traj_sp.jerk[i];
		}
	}

	const Dcmf rotation_world_from_body{Quatf(att.q)};
	const Vector3f gravity_world{0.f, 0.f, hnuter::paper::kGravity};
	const Vector3f measured_acceleration_body{accel.xyz};
	const Vector3f measured_acceleration_world =
		rotation_world_from_body * measured_acceleration_body + gravity_world;
	const Vector3f measured_angular_acceleration{angular_velocity.xyz_derivative};
	const float derivative_filter_tc = math::constrain(_param_hn_lqri_der_tc.get(), 0.f, 0.5f);

	if (!_hnuter_paper_initialized) {
		_hnuter_paper_accel_world_filt = measured_acceleration_world;
		_hnuter_paper_ang_accel_filt = measured_angular_acceleration;
		_hnuter_paper_initialized = true;
	}

	updateVectorLowPass(_hnuter_paper_accel_world_filt, measured_acceleration_world, dt, derivative_filter_tc);
	updateVectorLowPass(_hnuter_paper_ang_accel_filt, measured_angular_acceleration, dt, derivative_filter_tc);

	const Vector3f position_error = position - position_reference;
	const Vector3f velocity_error = velocity - velocity_reference;
	const Vector3f acceleration_error = _hnuter_paper_accel_world_filt - acceleration_reference;
	_hnuter_paper_integral_pos_error += position_error * dt;

	for (int i = 0; i < 3; i++) {
		_hnuter_paper_integral_pos_error(i) =
			math::constrain(_hnuter_paper_integral_pos_error(i), -2.f, 2.f);
	}

	Dcmf desired_rotation{};
	bool desired_rotation_valid = false;
	float yaw_rate_reference = 0.f;
	const bool use_external_attitude_sp = _vehicle_control_mode.flag_control_offboard_enabled
					      && !_vehicle_control_mode.flag_control_position_enabled
					      && !_vehicle_control_mode.flag_control_velocity_enabled
					      && !_vehicle_control_mode.flag_control_altitude_enabled;

	if (have_att_sp && use_external_attitude_sp) {
		const Quatf desired_quaternion{att_sp.q_d};

		if (desired_quaternion.isAllFinite()) {
			desired_rotation = Dcmf{desired_quaternion};
			desired_rotation_valid = true;
		}

		if (PX4_ISFINITE(att_sp.yaw_sp_move_rate)) {
			yaw_rate_reference = att_sp.yaw_sp_move_rate;
		}
	}

	if (!desired_rotation_valid) {
		const Eulerf current_euler{rotation_world_from_body};

		if (!_hnuter_paper_yaw_reference_initialized) {
			_hnuter_paper_yaw_reference = current_euler.psi();
			_hnuter_paper_yaw_reference_initialized = true;
		}

		if (PX4_ISFINITE(traj_sp.yaw)) {
			_hnuter_paper_yaw_reference = traj_sp.yaw;

		} else if (PX4_ISFINITE(traj_sp.yawspeed)) {
			_hnuter_paper_yaw_reference =
				matrix::wrap_pi(_hnuter_paper_yaw_reference + traj_sp.yawspeed * dt);
		}

		desired_rotation = Dcmf{Eulerf{0.f, 0.f, _hnuter_paper_yaw_reference}};

		if (PX4_ISFINITE(traj_sp.yawspeed)) {
			yaw_rate_reference = traj_sp.yawspeed;
		}
	}

	const Matrix3f attitude_error_matrix =
		0.5f * (desired_rotation.transpose() * rotation_world_from_body
			- rotation_world_from_body.transpose() * desired_rotation);
	const Vector3f attitude_error{
		attitude_error_matrix(2, 1),
		attitude_error_matrix(0, 2),
		attitude_error_matrix(1, 0)
	};
	_hnuter_paper_integral_attitude_error += attitude_error * dt;

	for (int i = 0; i < 3; i++) {
		_hnuter_paper_integral_attitude_error(i) =
			math::constrain(_hnuter_paper_integral_attitude_error(i), -1.5f, 1.5f);
	}

	const Vector3f desired_angular_velocity_frame{0.f, 0.f, yaw_rate_reference};
	const Vector3f angular_velocity_reference{
		rotation_world_from_body.transpose() * desired_rotation * desired_angular_velocity_frame
	};
	const Vector3f angular_velocity_error = rates - angular_velocity_reference;
	const Vector3f angular_acceleration_error = _hnuter_paper_ang_accel_filt;

	float error[24] {};

	for (int i = 0; i < 3; i++) {
		error[i] = position_error(i);
		error[i + 3] = _hnuter_paper_integral_pos_error(i);
		error[i + 6] = velocity_error(i);
		error[i + 9] = acceleration_error(i);
		error[i + 12] = attitude_error(i);
		error[i + 15] = _hnuter_paper_integral_attitude_error(i);
		error[i + 18] = angular_velocity_error(i);
		error[i + 21] = angular_acceleration_error(i);
	}

	Vector3f virtual_linear_jerk{};
	Vector3f virtual_angular_jerk{};

	for (int row = 0; row < 6; row++) {
		float command = 0.f;

		for (int column = 0; column < 24; column++) {
			command -= hnuter::paper::PAPER_LQRI_K[row][column] * error[column];
		}

		if (row < 3) {
			virtual_linear_jerk(row) = command;

		} else {
			virtual_angular_jerk(row - 3) = command;
		}
	}

	const float linear_jerk_limit = math::constrain(_param_hn_lqri_jerk_lim.get(), 0.1f, 50.f);
	const float angular_jerk_limit = math::constrain(_param_hn_lqri_aj_lim.get(), 0.1f, 50.f);

	for (int i = 0; i < 3; i++) {
		virtual_linear_jerk(i) =
			math::constrain(virtual_linear_jerk(i), -linear_jerk_limit, linear_jerk_limit);
		virtual_angular_jerk(i) =
			math::constrain(virtual_angular_jerk(i), -angular_jerk_limit, angular_jerk_limit);
	}

	Vector<float, hnuter::paper::kNumServos> servo_position{};

	for (int i = 0; i < hnuter::paper::kNumServos; i++) {
		servo_position(i) = actuator_feedback.servo_position[i];
	}

	const hnuter::paper::ModelState articulated_model = hnuter::paper::modelState(servo_position);
	const Vector3f center_of_mass_body = fluVectorToFrd(articulated_model.rigid_body.center_of_mass);
	const Matrix3f inertia_body = fluInertiaToFrd(articulated_model.rigid_body.inertia);
	const Vector3f gravity_force_body{
		rotation_world_from_body.transpose() * (gravity_world * hnuter::paper::kMass)
	};
	// Allenspach et al. Eq. (23).
	force_derivative_body =
		rates.cross(gravity_force_body)
		+ Vector3f{rotation_world_from_body.transpose()
			   * ((acceleration_jerk_reference + virtual_linear_jerk) * hnuter::paper::kMass)};

	const Vector3f angular_acceleration = _hnuter_paper_ang_accel_filt;
	const Vector3f angular_momentum{inertia_body * rates};
	const Vector3f angular_acceleration_momentum{inertia_body * angular_acceleration};
	const Vector3f angular_reference_terms =
		-rates.cross(angular_acceleration)
		-angular_acceleration.cross(angular_velocity_reference)
		+ rates.cross(rates.cross(angular_velocity_reference))
		+ virtual_angular_jerk;

	// The paper allocation model below computes actuator torques about the
	// instantaneous CoM. Keep the wrench-rate torque in the same coordinates;
	// adding CoM cross-force terms here would double-count pitch balance.
	torque_derivative_body =
		2.f * rates.cross(angular_acceleration_momentum)
		+ angular_acceleration.cross(angular_momentum)
		+ rates.cross(rates.cross(angular_momentum))
		+ Vector3f{inertia_body * angular_reference_terms};

	body_jerk = Vector3f{rotation_world_from_body.transpose() * virtual_linear_jerk};
	angular_jerk = virtual_angular_jerk;

	// Absolute wrench is published for telemetry and the Eq. (36) null-space preference only.
	// Mode 5 tracking is driven solely by the derivative setpoint above.
	f_body = Vector3f{
		rotation_world_from_body.transpose()
		* ((acceleration_reference - gravity_world) * hnuter::paper::kMass)
	};
	tau_c = rates.cross(angular_momentum);

	if (_param_hn_lqri_debug.get() > 0 && now - _hnuter_lqri_debug_time > 1_s) {
		PX4_INFO("HN MODE5 e p %.2f %.2f %.2f | v %.2f %.2f %.2f | a %.2f %.2f %.2f",
			 (double)position_error(0), (double)position_error(1), (double)position_error(2),
			 (double)velocity_error(0), (double)velocity_error(1), (double)velocity_error(2),
			 (double)acceleration_error(0), (double)acceleration_error(1), (double)acceleration_error(2));
		PX4_INFO("HN MODE5 eR %.3f %.3f %.3f | ew %.3f %.3f %.3f | epsi %.2f %.2f %.2f",
			 (double)attitude_error(0), (double)attitude_error(1), (double)attitude_error(2),
			 (double)angular_velocity_error(0), (double)angular_velocity_error(1),
			 (double)angular_velocity_error(2), (double)angular_acceleration_error(0),
			 (double)angular_acceleration_error(1), (double)angular_acceleration_error(2));
		PX4_INFO("HN MODE5 ubar j %.2f %.2f %.2f | zeta %.2f %.2f %.2f",
			 (double)virtual_linear_jerk(0), (double)virtual_linear_jerk(1),
			 (double)virtual_linear_jerk(2), (double)virtual_angular_jerk(0),
			 (double)virtual_angular_jerk(1), (double)virtual_angular_jerk(2));
		PX4_INFO("HN MODE5 Wdot f %.2f %.2f %.2f | t %.2f %.2f %.2f",
			 (double)force_derivative_body(0), (double)force_derivative_body(1),
			 (double)force_derivative_body(2), (double)torque_derivative_body(0),
			 (double)torque_derivative_body(1), (double)torque_derivative_body(2));
		PX4_INFO("HN MODE5 com %.3f %.3f %.3f | Jdiag %.4f %.4f %.4f",
			 (double)center_of_mass_body(0), (double)center_of_mass_body(1),
			 (double)center_of_mass_body(2), (double)inertia_body(0, 0),
			 (double)inertia_body(1, 1), (double)inertia_body(2, 2));
		_hnuter_lqri_debug_time = now;
	}

	return force_derivative_body.isAllFinite() && torque_derivative_body.isAllFinite();
}

void MulticopterRateControl::updateActuatorControlsStatus(const vehicle_torque_setpoint_s &vehicle_torque_setpoint,
		float dt)
{
	for (int i = 0; i < 3; i++) {
		_control_energy[i] += vehicle_torque_setpoint.xyz[i] * vehicle_torque_setpoint.xyz[i] * dt;
	}

	_energy_integration_time += dt;

	if (_energy_integration_time > 500e-3f) {

		actuator_controls_status_s status;
		status.timestamp = vehicle_torque_setpoint.timestamp;

		for (int i = 0; i < 3; i++) {
			status.control_power[i] = _control_energy[i] / _energy_integration_time;
			_control_energy[i] = 0.f;
		}

		_actuator_controls_status_pub.publish(status);
		_energy_integration_time = 0.f;
	}
}

int MulticopterRateControl::task_spawn(int argc, char *argv[])
{
	bool vtol = false;

	if (argc > 1) {
		if (strcmp(argv[1], "vtol") == 0) {
			vtol = true;
		}
	}

	MulticopterRateControl *instance = new MulticopterRateControl(vtol);

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int MulticopterRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MulticopterRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
This implements the multicopter rate controller. It takes rate setpoints (in acro mode
via `manual_control_setpoint` topic) as inputs and outputs actuator control messages.

The controller has a PID loop for angular rate error.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int mc_rate_control_main(int argc, char *argv[])
{
	return MulticopterRateControl::main(argc, argv);
}
