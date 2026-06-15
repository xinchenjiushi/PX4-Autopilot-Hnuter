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

/**
 * @file mc_rate_control_params.c
 *
 * Parameters for multicopter rate controller
 */

/**
 * Roll rate P gain
 *
 * Roll rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.01
 * @max 0.5
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_P, 0.15f);

/**
 * Roll rate I gain
 *
 * Roll rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_I, 0.2f);

/**
 * Roll rate integrator limit
 *
 * Roll rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large roll moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_RR_INT_LIM, 0.30f);

/**
 * Roll rate D gain
 *
 * Roll rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @max 0.01
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_D, 0.003f);

/**
 * Roll rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_FF, 0.0f);

/**
 * Roll rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_ROLLRATE_K * (MC_ROLLRATE_P * error
 * 			     + MC_ROLLRATE_I * error_integral
 * 			     + MC_ROLLRATE_D * error_derivative)
 * Set MC_ROLLRATE_P=1 to implement a PID in the ideal form.
 * Set MC_ROLLRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_ROLLRATE_K, 1.0f);

/**
 * Pitch rate P gain
 *
 * Pitch rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.01
 * @max 0.6
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_P, 0.15f);

/**
 * Pitch rate I gain
 *
 * Pitch rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_I, 0.2f);

/**
 * Pitch rate integrator limit
 *
 * Pitch rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large pitch moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PR_INT_LIM, 0.30f);

/**
 * Pitch rate D gain
 *
 * Pitch rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_D, 0.003f);

/**
 * Pitch rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_FF, 0.0f);

/**
 * Pitch rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_PITCHRATE_K * (MC_PITCHRATE_P * error
 * 			     + MC_PITCHRATE_I * error_integral
 * 			     + MC_PITCHRATE_D * error_derivative)
 * Set MC_PITCHRATE_P=1 to implement a PID in the ideal form.
 * Set MC_PITCHRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_PITCHRATE_K, 1.0f);

/**
 * Yaw rate P gain
 *
 * Yaw rate proportional gain, i.e. control output for angular speed error 1 rad/s.
 *
 * @min 0.0
 * @max 0.6
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_P, 0.2f);

/**
 * Yaw rate I gain
 *
 * Yaw rate integral gain. Can be set to compensate static thrust difference or gravity center offset.
 *
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_I, 0.1f);

/**
 * Yaw rate integrator limit
 *
 * Yaw rate integrator limit. Can be set to increase the amount of integrator available to counteract disturbances or reduced to improve settling time after large yaw moment trim changes.
 *
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YR_INT_LIM, 0.30f);

/**
 * Yaw rate D gain
 *
 * Yaw rate differential gain. Small values help reduce fast oscillations. If value is too big oscillations will appear again.
 *
 * @min 0.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_D, 0.0f);

/**
 * Yaw rate feedforward
 *
 * Improves tracking performance.
 *
 * @min 0.0
 * @decimal 4
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_FF, 0.0f);

/**
 * Yaw rate controller gain
 *
 * Global gain of the controller.
 *
 * This gain scales the P, I and D terms of the controller:
 * output = MC_YAWRATE_K * (MC_YAWRATE_P * error
 * 			     + MC_YAWRATE_I * error_integral
 * 			     + MC_YAWRATE_D * error_derivative)
 * Set MC_YAWRATE_P=1 to implement a PID in the ideal form.
 * Set MC_YAWRATE_K=1 to implement a PID in the parallel form.
 *
 * @min 0.01
 * @max 5.0
 * @decimal 4
 * @increment 0.0005
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAWRATE_K, 1.0f);

/**
 * Battery power level scaler
 *
 * This compensates for voltage drop of the battery over time by attempting to
 * normalize performance across the operating range of the battery. The copter
 * should constantly behave as if it was fully charged with reduced max acceleration
 * at lower battery percentages. i.e. if hover is at 0.5 throttle at 100% battery,
 * it will still be 0.5 at 60% battery.
 *
 * @boolean
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(MC_BAT_SCALE_EN, 0);

/**
 * Low pass filter cutoff frequency for yaw torque setpoint
 *
 * Reduces vibrations by lowering high frequency torque caused by rotor acceleration.
 * 0 disables the filter
 *
 * @min 0
 * @max 10
 * @unit Hz
 * @decimal 3
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(MC_YAW_TQ_CUTOFF, 2.f);

/**
 * HNUTER controller mode
 *
 * Selects the HNUTER internal controller implementation. PID keeps the current
 * integrated controller behavior. LQRI force/torque replaces the PID force and
 * torque calculation while reusing the current HNUTER allocator. Differential
 * allocation uses the LQRI force/torque controller with actuator-state
 * integration in the HNUTER allocator. Wrench-rate allocation consumes the
 * jerk-derived force/torque derivatives and uses a tilt-servo lag estimate to
 * integrate actuator rates ahead of the physical servo response. Pure
 * differential allocation uses the same jerk-derived wrench-rate interface,
 * but computes actuator rates directly from the local allocation Jacobian and
 * the tilt-servo first-order model. Paper LQRI uses the Eq. (44) CARE gain,
 * Eq. (23)/(43) feedback linearization, and a 5-rotor/4-servo differential
 * allocation path based on measured actuator state.
 *
 * @value 0 PID force/torque controller
 * @value 1 LQRI force/torque controller
 * @value 2 LQRI differential allocation (experimental)
 * @value 3 LQRI servo-delay-aware wrench-rate allocation (experimental)
 * @value 4 LQRI pure differential allocation (experimental)
 * @value 5 Paper LQRI and 6x9 differential allocation (experimental)
 * @min 0
 * @max 5
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(HN_CTRL_MODE, 0);

/**
 * HNUTER LQRI horizontal gain scale
 *
 * Scales the offline LQRI gains used for horizontal position, velocity,
 * acceleration, and jerk commands.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_XY_SCL, 1.0f);

/**
 * HNUTER LQRI vertical gain scale
 *
 * Scales the offline LQRI gains used for vertical position, velocity,
 * acceleration, and jerk commands.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_Z_SCL, 1.0f);

/**
 * HNUTER LQRI attitude gain scale
 *
 * Scales the offline LQRI attitude error gains.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_ATT_SCL, 1.0f);

/**
 * HNUTER LQRI angular-rate gain scale
 *
 * Scales the offline LQRI angular-rate and angular-acceleration gains.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_RATE_SCL, 1.0f);

/**
 * HNUTER LQRI linear jerk limit
 *
 * Maximum absolute linear jerk command generated by the LQRI controller.
 *
 * @min 0.1
 * @max 50.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_JERK_LIM, 1.5f);

/**
 * HNUTER LQRI angular jerk limit
 *
 * Maximum absolute angular jerk command generated by the LQRI controller.
 *
 * @min 0.1
 * @max 50.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_AJ_LIM, 20.0f);

/**
 * HNUTER LQRI horizontal acceleration offset limit
 *
 * Maximum horizontal acceleration correction that can be accumulated by
 * integrating the LQRI jerk command around the trajectory feed-forward
 * acceleration.
 *
 * @min 0.1
 * @max 20.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_ACC_XY, 1.5f);

/**
 * HNUTER LQRI vertical acceleration offset limit
 *
 * Maximum vertical acceleration correction that can be accumulated by
 * integrating the LQRI jerk command around the trajectory feed-forward
 * acceleration.
 *
 * @min 0.1
 * @max 20.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_ACC_Z, 2.0f);

/**
 * HNUTER LQRI acceleration offset leak
 *
 * Pulls the jerk-integrated acceleration correction back toward the trajectory
 * feed-forward acceleration. This limits long-term drift when testing high
 * LQRI force blend values.
 *
 * @min 0.0
 * @max 5.0
 * @unit 1/s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_LEAK, 1.0f);

/**
 * HNUTER LQRI acceleration feedback blend
 *
 * Blends filtered measured acceleration error into the LQRI acceleration state.
 * 0 uses the internal jerk-integrated acceleration command error only, while 1
 * uses filtered measured acceleration error as in the full LQRI state.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_ACC_FB, 0.15f);

/**
 * HNUTER LQRI derivative filter time constant
 *
 * First-order low-pass time constant for measured linear acceleration and
 * angular acceleration before they enter the LQRI high-order error state.
 *
 * @min 0.0
 * @max 0.5
 * @unit s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_DER_TC, 0.08f);

/**
 * HNUTER LQRI roll/pitch angular acceleration limit
 *
 * Maximum roll and pitch angular acceleration command that can be accumulated
 * by integrating the LQRI angular jerk command.
 *
 * @min 0.1
 * @max 50.0
 * @unit rad/s^2
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_AA_RP, 35.0f);

/**
 * HNUTER LQRI yaw angular acceleration limit
 *
 * Maximum yaw angular acceleration command that can be accumulated by
 * integrating the LQRI angular jerk command.
 *
 * @min 0.1
 * @max 50.0
 * @unit rad/s^2
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_AA_Y, 8.0f);

/**
 * HNUTER LQRI angular acceleration leak
 *
 * Pulls the jerk-integrated angular acceleration command back toward zero.
 * This limits long-term drift while increasing the LQRI torque blend.
 *
 * @min 0.0
 * @max 10.0
 * @unit 1/s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_AA_LEAK, 1.2f);

/**
 * HNUTER LQRI angular acceleration tracking rate
 *
 * Pulls the jerk-integrated angular acceleration command toward the direct
 * LQRI attitude/rate target. This keeps full LQRI torque responsive during
 * takeoff and large attitude transients without using the PID torque output.
 *
 * @min 0.0
 * @max 30.0
 * @unit 1/s
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_AA_TRK, 8.0f);

/**
 * HNUTER yaw torque limit
 *
 * Maximum body yaw torque command used by the HNUTER PID and LQRI controllers.
 * This is exposed so yaw authority can be calibrated separately from the LQRI
 * gain structure and the mode 2/3 allocator.
 *
 * @min 0.05
 * @max 10.0
 * @unit Nm
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_YAW_TQ_LIM, 0.5f);

/**
 * HNUTER yaw excitation mode
 *
 * Enables a square-wave yaw torque excitation for calibrating HNUTER yaw
 * effectiveness. This is a diagnostic input and should only be used in low
 * altitude SITL tests. Mode 1 adds the excitation to the controller yaw torque.
 * Mode 2 replaces the controller yaw torque with the excitation.
 *
 * @value 0 Disabled
 * @value 1 Additive yaw torque excitation
 * @value 2 Override yaw torque excitation
 * @min 0
 * @max 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(HN_YAW_EXC_EN, 0);

/**
 * HNUTER yaw excitation torque
 *
 * Body yaw torque amplitude used by the HNUTER yaw excitation diagnostic.
 * The command is still constrained by HN_YAW_TQ_LIM.
 *
 * @min 0.0
 * @max 2.0
 * @unit Nm
 * @decimal 3
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_YAW_EXC_TQ, 0.0f);

/**
 * HNUTER yaw excitation period
 *
 * Period of the square-wave yaw torque excitation.
 *
 * @min 0.5
 * @max 20.0
 * @unit s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_YAW_EXC_PER, 4.0f);

/**
 * HNUTER LQRI force blend
 *
 * Blends LQRI force with the PID baseline in HN_CTRL_MODE=1. 0 keeps PID force,
 * 1 uses pure LQRI force. The default uses pure LQRI force after the first
 * stable low-altitude SITL check.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_F_BLEND, 1.0f);

/**
 * HNUTER LQRI torque blend
 *
 * Blends LQRI torque with the PID baseline in HN_CTRL_MODE=1. 0 keeps PID
 * torque, 1 uses pure LQRI torque. The default uses pure LQRI torque after the
 * low-altitude SITL checks with the stabilized angular acceleration state.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_LQRI_T_BLEND, 1.0f);

/**
 * HNUTER LQRI debug output
 *
 * Enables one-second throttled PX4 console prints for LQRI errors, commands,
 * force/torque, and PID/LQRI blending in HN_CTRL_MODE=1.
 *
 * @boolean
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_INT32(HN_LQRI_DEBUG, 0);

/**
 * HNUTER servo response time constant
 *
 * First-order time constant used by the HNUTER mode 3 allocator to estimate
 * the physical tilt-servo angle behind the commanded angle. This models the
 * servo lag that the wrench-rate differential allocation compensates.
 *
 * @min 0.01
 * @max 0.50
 * @unit s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_SERVO_TC, 0.12f);

/**
 * HNUTER servo feedback observer time constant
 *
 * Low-pass correction time constant used to fuse measured tilt-joint position
 * into the mode 3/4 servo state observer. A nonzero time constant prevents
 * simulation or sensor jitter from being injected directly into the
 * differential allocation Jacobian while still correcting model drift.
 *
 * @min 0.01
 * @max 0.50
 * @unit s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_SERVO_FB_TC, 0.08f);

/**
 * HNUTER servo rate limit
 *
 * Maximum tilt-servo angular speed used by the HNUTER mode 3 delay model,
 * actuator-rate allocation, and command integration. Mode 3 may still command
 * ahead of the estimate through HN_SERVO_LEAD, bounded by HN_SERVO_LAG_MAX.
 *
 * @min 0.5
 * @max 50.0
 * @unit rad/s
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_SERVO_RATE, 2.7f);

/**
 * HNUTER servo lead time
 *
 * Forward prediction time used by the HNUTER mode 3 allocator when converting
 * the allocated servo-rate command into a commanded tilt angle.
 *
 * @min 0.0
 * @max 0.50
 * @unit s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_SERVO_LEAD, 0.05f);

/**
 * HNUTER maximum servo command lead
 *
 * Maximum allowed difference between the commanded tilt angle and the estimated
 * physical tilt angle in HNUTER mode 3. This bounds the servo-delay
 * compensation so the allocator cannot command unrealistically far ahead of
 * the simulated or physical servo.
 *
 * @min 0.0
 * @max 1.57
 * @unit rad
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_SERVO_LAG_MAX, 0.20f);

/**
 * HNUTER wrench-rate feed-forward scale
 *
 * Scales the LQRI jerk-derived wrench-rate command before the HNUTER mode 3
 * allocator maps it into actuator rates.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_WRATE_FF, 0.05f);

/**
 * HNUTER wrench-rate feedback scale
 *
 * Scales the slow static wrench-error correction used by HNUTER mode 3.
 * Lower values make mode 3 rely more on the jerk-derived wrench-rate
 * integration path and less on the mode 2 static differential allocation
 * correction.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_WRATE_FB, 0.45f);

/**
 * HNUTER front thrust rate limit
 *
 * Maximum front-rotor thrust-state rate used by the HNUTER mode 3
 * actuator-rate integration. This keeps wrench-rate allocation from injecting
 * high-frequency differential thrust into the front rotors.
 *
 * @min 10.0
 * @max 1000.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_FTHR_RATE, 120.0f);

/**
 * HNUTER tail thrust rate limit
 *
 * Maximum tail-motor thrust-state rate used by the HNUTER mode 3 actuator-rate
 * integration.
 *
 * @min 10.0
 * @max 1000.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_TTHR_RATE, 80.0f);

/**
 * HNUTER pure differential wrench-rate scale
 *
 * Scales the LQRI-derived wrench-rate input used by HN_CTRL_MODE=4 before it
 * is mapped into actuator rates. The default follows the paper's differential
 * allocation path and uses the full wrench-rate command.
 *
 * @min 0.0
 * @max 1.5
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_FF, 1.0f);

/**
 * HNUTER pure differential wrench error feedback
 *
 * Converts residual wrench error into an additional wrench-rate request in
 * HN_CTRL_MODE=4. This corrects integration and model drift while keeping the
 * actuator command path differential rather than returning to a static
 * allocator.
 *
 * @min 0.0
 * @max 5.0
 * @unit 1/s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_WERR_FB, 1.0f);

/**
 * HNUTER pure differential wrench-rate filter time
 *
 * First-order filter time constant applied to the LQRI jerk-derived wrench-rate
 * before HN_CTRL_MODE=4 solves actuator rates. This removes numerical and
 * sensor jitter above the useful actuator bandwidth without returning to static
 * allocation.
 *
 * @min 0.0
 * @max 0.20
 * @unit s
 * @decimal 3
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_WR_TC, 0.04f);

/**
 * HNUTER pure differential actuator-rate filter time
 *
 * First-order filter time constant applied to the HN_CTRL_MODE=4 pseudoinverse
 * actuator-rate command. This damps small high-frequency null-space swaps
 * between equivalent tilt solutions while preserving the differential actuator
 * integration path.
 *
 * @min 0.0
 * @max 0.20
 * @unit s
 * @decimal 3
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_AR_TC, 0.03f);

/**
 * HNUTER pure differential tilt-rate weight
 *
 * Relative weight applied to tilt-rate motion in the HN_CTRL_MODE=4 weighted
 * pseudoinverse. Larger values make the null-space solution prefer thrust-rate
 * changes over tilt-rate changes.
 *
 * @min 0.05
 * @max 20.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_TILT_W, 1.0f);

/**
 * HNUTER pure differential thrust unwind rate
 *
 * Null-space thrust-rate preference used by HN_CTRL_MODE=4 to drift toward the
 * efficient static allocation without making static allocation the primary
 * tracking path.
 *
 * @min 0.0
 * @max 500.0
 * @decimal 1
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_UNW_F, 20.0f);

/**
 * HNUTER pure differential tilt unwind rate
 *
 * Null-space tilt-rate preference used by HN_CTRL_MODE=4 to drift toward the
 * efficient static tilt configuration without overriding the wrench-rate
 * constraint.
 *
 * @min 0.0
 * @max 10.0
 * @unit rad/s
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_DA_UNW_A, 0.5f);

/**
 * HNUTER yaw allocation sign
 *
 * Maps body yaw torque into the HNUTER allocator's internal yaw wrench
 * convention. Use 1 for the current model convention and -1 only when a yaw
 * sign test shows the simulated or physical vehicle accelerates opposite to
 * the commanded yaw torque.
 *
 * @min -1.0
 * @max 1.0
 * @decimal 0
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_YAW_ALLOC_S, 1.0f);

/**
 * HNUTER yaw effectiveness scale
 *
 * Scales the yaw row of the HNUTER differential-allocation wrench model.
 * Values below 1 make the allocator treat the yaw channel as weaker, which
 * commands more actuator difference for the same requested yaw torque.
 *
 * @min 0.05
 * @max 2.0
 * @decimal 2
 * @group Multicopter Rate Control
 */
PARAM_DEFINE_FLOAT(HN_YAW_EFF_S, 1.0f);
