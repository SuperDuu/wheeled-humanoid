/*
	Author: Vu Duc Du
	Adapted for STM32G4 HAL Joint Driver - Cycloidal Actuator Project

	This file is part of the VESC firmware.
	GNU General Public License v3. See <http://www.gnu.org/licenses/>.
 */

#include "foc_math.h"
#include "vesc_utils.h"
#include "main.h"
#include <math.h>
#include <stddef.h>

#define GB8115_KV_RPM_PER_V             15.15f
#define SPEED_VQ_ABS_MAX_V              6.25f
#define SPEED_DELTA_V_CONT_MAX          1.50f
#define SPEED_DELTA_V_BREAKAWAY         2.20f
#define SPEED_DELTA_V_I_MAX             1.10f
#define SPEED_DELTA_V_P_MAX             1.30f
#define SPEED_IQ_BREAKAWAY_A            1.00f
#define SPEED_IQ_FRICTION_A             0.25f
#define SPEED_IQ_CONT_MAX_A             5.00f
#define SPEED_IQ_STALL_BOOST_A          5.00f
#define SPEED_IQ_STALL_BOOST_RATE_A_S   25.0f
#define SPEED_IQ_CMD_RATE_A_S           100.00f
#define SPEED_IQ_I_MAX_A                1.00f
#define SPEED_IQ_D_MAX_A                0.50f
#define SPEED_IQ_BRAKE_MAX_A            0.30f
#define SPEED_OVERSPEED_BAND_RPM        3.00f
#define SPEED_IQ_BRAKE_MIN_A            0.04f
#define SPEED_IQ_BRAKE_GAIN_A_PER_RPM   0.004f
#define SPEED_IQ_BRAKE_FLOOR_MAX_A      0.18f
#define SPEED_STALL_BOOST_DELAY_S       0.08f
#define SPEED_STALL_ENTER_RATIO         0.08f
#define SPEED_STALL_START_RATIO         0.05f
#define SPEED_STALL_EXIT_RATIO          0.92f
#define SPEED_STALL_MIN_HOLD_S          0.25f
#define SPEED_STALL_MOTION_WINDOW_S     0.50f
#define SPEED_STALL_MOTION_RATIO        0.08f

/**
  * @brief  VESC Flux Linkage Observer (Ortega / MxLemming)
  */
void foc_observer_update(float v_alpha, float v_beta, float i_alpha, float i_beta,
		float dt, observer_state *state, float *phase, motor_all_state_t *motor) {

	mc_configuration *conf_now = motor->m_conf;

	float R = conf_now->foc_motor_r;
	float L = conf_now->foc_motor_l;
	float lambda = conf_now->foc_motor_flux_linkage;

	float L_ia = L * i_alpha;
	float L_ib = L * i_beta;
	const float R_ia = R * i_alpha;
	const float R_ib = R * i_beta;
	const float gamma_half = conf_now->foc_observer_gain * 0.5f;

	switch (conf_now->foc_observer_type) {
	case FOC_OBSERVER_ORTEGA_ORIGINAL: {
		float err = SQ(lambda) - (SQ(state->x1 - L_ia) + SQ(state->x2 - L_ib));

		if (err > 0.0f) {
			err = 0.0f;
		}

		float x1_dot = v_alpha - R_ia + gamma_half * (state->x1 - L_ia) * err;
		float x2_dot = v_beta - R_ib + gamma_half * (state->x2 - L_ib) * err;

		state->x1 += x1_dot * dt;
		state->x2 += x2_dot * dt;
	} break;

	case FOC_OBSERVER_MXLEMMING: {
		state->x1 += (v_alpha - R_ia) * dt - L * (i_alpha - state->i_alpha_last);
		state->x2 += (v_beta - R_ib) * dt - L * (i_beta - state->i_beta_last);

		utils_truncate_number_abs(&(state->x1), lambda);
		utils_truncate_number_abs(&(state->x2), lambda);

		L_ia = 0.0f;
		L_ib = 0.0f;
	} break;

	default:
		break;
	}

	state->i_alpha_last = i_alpha;
	state->i_beta_last = i_beta;

	UTILS_NAN_ZERO(state->x1);
	UTILS_NAN_ZERO(state->x2);

	float mag = NORM2_f(state->x1, state->x2);
	if (mag < (lambda * 0.5f)) {
		state->x1 *= 1.1f;
		state->x2 *= 1.1f;
	}

	if (phase) {
		*phase = utils_fast_atan2(state->x2 - L_ib, state->x1 - L_ia);
	}
}

/**
  * @brief  Phase Locked Loop (PLL) for Speed Estimation
  */
void foc_pll_run(float phase, float dt, float *phase_var,
					float *speed_var, mc_configuration *conf) {
	if (!phase_var || !speed_var || !conf || !(dt > 0.0f)) {
		return;
	}

	UTILS_NAN_ZERO(phase);
	UTILS_NAN_ZERO(*phase_var);
	float delta_theta = phase - *phase_var;
	utils_norm_angle_rad(&delta_theta);
	UTILS_NAN_ZERO(*speed_var);
	*phase_var += (*speed_var + conf->foc_pll_kp * delta_theta) * dt;
	utils_norm_angle_rad((float*)phase_var);
	*speed_var += conf->foc_pll_ki * delta_theta * dt;
	utils_truncate_number_abs(speed_var, 10000.0f);
}

/**
  * @brief  Space Vector Modulation (SVM) - 6-Sector Algorithm
  */
void foc_svm(float alpha, float beta, float max_mod, uint32_t PWMFullDutyCycle,
				uint32_t* tAout, uint32_t* tBout, uint32_t* tCout, uint32_t *svm_sector) {
	uint32_t sector;

	if (beta >= 0.0f) {
		if (alpha >= 0.0f) {
			if (ONE_BY_SQRT3 * beta > alpha) {
				sector = 2;
			} else {
				sector = 1;
			}
		} else {
			if (-ONE_BY_SQRT3 * beta > alpha) {
				sector = 3;
			} else {
				sector = 2;
			}
		}
	} else {
		if (alpha >= 0.0f) {
			if (-ONE_BY_SQRT3 * beta > alpha) {
				sector = 5;
			} else {
				sector = 6;
			}
		} else {
			if (ONE_BY_SQRT3 * beta > alpha) {
				sector = 4;
			} else {
				sector = 5;
			}
		}
	}

	int tA, tB, tC;

	switch (sector) {
	case 1: {
		int t1 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t2 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tA = (PWMFullDutyCycle + t1 + t2) / 2;
		tB = tA - t1;
		tC = tB - t2;
		break;
	}
	case 2: {
		int t2 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t3 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tB = (PWMFullDutyCycle + t2 + t3) / 2;
		tA = tB - t3;
		tC = tA - t2;
		break;
	}
	case 3: {
		int t3 = (TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t4 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tB = (PWMFullDutyCycle + t3 + t4) / 2;
		tC = tB - t3;
		tA = tC - t4;
		break;
	}
	case 4: {
		int t4 = (-alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t5 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tC = (PWMFullDutyCycle + t4 + t5) / 2;
		tB = tC - t5;
		tA = tB - t4;
		break;
	}
	case 5: {
		int t5 = (-alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t6 = (alpha - ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tC = (PWMFullDutyCycle + t5 + t6) / 2;
		tA = tC - t5;
		tB = tA - t6;
		break;
	}
	case 6: {
		int t6 = (-TWO_BY_SQRT3 * beta) * PWMFullDutyCycle;
		int t1 = (alpha + ONE_BY_SQRT3 * beta) * PWMFullDutyCycle;
		tA = (PWMFullDutyCycle + t6 + t1) / 2;
		tC = tA - t1;
		tB = tC - t6;
		break;
	}
	}

	int t_max = PWMFullDutyCycle * (1.0f - (1.0f - max_mod) * 0.5f);
	utils_truncate_number_int(&tA, 0, t_max);
	utils_truncate_number_int(&tB, 0, t_max);
	utils_truncate_number_int(&tC, 0, t_max);

	*tAout = tA;
	*tBout = tB;
	*tCout = tC;
	*svm_sector = sector;
}

/**
  * @brief  Set Current Physical Position as Mechanical Home Zero (0.0 rad / 0.0 deg)
  */
void foc_set_home_position(motor_all_state_t *motor) {
	if (motor == NULL) return;
	__disable_irq();
	motor->m_mech_home_offset = motor->m_mech_angle_single;
	motor->m_home_calibrated = true;
	motor->m_turn_count = 0;
	motor->m_prev_mech_angle = motor->m_mech_angle_single;
	motor->m_total_mech_angle = 0.0f;
	motor->m_joint_angle = 0.0f;
	motor->m_pos_pid_set = 0.0f;
	motor->m_pos_i_term = 0.0f;
	motor->m_traj_active = false;
	__enable_irq();
}

/**
  * @brief  Start a smooth S-Curve trajectory move for the robot joint
  * @param  target_angle_rad: Target joint angle in Radians
  * @param  duration_s: Time to move from current position to target in seconds
  * @param  max_current_a: Maximum current limit for movement & holding (Amperes)
  */
/**
  * @brief  Start a smooth S-Curve trajectory move for the robot joint
  * @param  target_angle_rad: Target joint angle in Radians
  * @param  duration_s: Requested move duration in seconds (1.5s - 2.0s max)
  * @param  max_current_a: Maximum current limit for movement & holding (Amperes)
  */
void foc_start_trajectory(motor_all_state_t *motor, float target_angle_rad, float duration_s, float max_current_a) {
	if (motor == NULL || motor->m_conf == NULL) return;

	float delta_angle = fabsf(target_angle_rad - motor->m_joint_angle);
	float gear_ratio = (motor->m_conf->gear_ratio > 0.1f) ? motor->m_conf->gear_ratio : 17.0f;
	if (gear_ratio <= 1.05f) {
		if (duration_s <= 0.05f) {
			duration_s = 0.35f + delta_angle * 0.25f;
			if (duration_s > 3.0f) duration_s = 3.0f;
		} else if (delta_angle > 1.8f && duration_s < 0.90f) {
			// For 120-deg or larger bare motor direct-drive moves, ensure at least 0.90s
			// to allow clean minimum-jerk deceleration without inertia slip
			duration_s = 0.90f;
		}
	} else {
		// For 1:17 Cycloid Gearbox:
		// Natural smooth duration: ~0.8s for 30 deg, ~1.1s for 45 deg, ~1.6s for 90 deg
		if (duration_s <= 0.05f) {
			duration_s = 0.50f + delta_angle * 0.70f;
			if (duration_s > 3.5f) duration_s = 3.5f;
		} else if (duration_s > 8.0f) {
			duration_s = 8.0f;
		}
	}
	if (max_current_a < 0.5f) max_current_a = 0.5f;
	if (max_current_a > 5.0f) max_current_a = 5.0f;

	motor->m_traj_start_angle = motor->m_joint_angle;
	motor->m_traj_target_angle = target_angle_rad;
	motor->m_traj_duration = duration_s;
	motor->m_traj_time = 0.0f;
	motor->m_pos_holding_current_limit = max_current_a;
	motor->m_traj_active = true;
	motor->m_pos_pid_set = motor->m_joint_angle;
	motor->m_pos_i_term = 0.0f;

	motor->m_control_mode = CONTROL_MODE_POS;
	motor->m_state = MC_STATE_RUNNING;
}

/**
  * @brief  S-Curve Trajectory Servo Position Controller (Voltage-Mode: Output = Vq in Volts)
  *         Quintic Minimum-Jerk + Full BEMF/Friction Feedforward + Velocity-Error PD Controller
  */
void foc_run_pid_control_pos(bool index_found, float dt, motor_all_state_t *motor) {
	mc_configuration *conf_now = motor->m_conf;

	float angle_now = motor->m_joint_angle; // Controlled on Joint Output Angle

	if (motor->m_control_mode != CONTROL_MODE_POS) {
		motor->m_pos_i_term = 0.0f;
		motor->m_pos_prev_error = 0.0f;
		motor->m_pos_prev_proc = angle_now;
		motor->m_pos_d_filter = 0.0f;
		motor->m_pos_d_filter_proc = 0.0f;
		motor->m_traj_active = false;
		return;
	}

	float target_vel_rad_s = 0.0f;

	// 1. Quintic Minimum-Jerk S-Curve Trajectory (C2-continuous position, velocity, and acceleration)
	if (motor->m_traj_active) {
		motor->m_traj_time += dt;
		if (motor->m_traj_time >= motor->m_traj_duration) {
			motor->m_traj_time = motor->m_traj_duration;
			motor->m_traj_active = false; // Đến đích -> Khóa cứng vị trí (Rigid Hold)
			motor->m_pos_pid_set = motor->m_traj_target_angle;
			target_vel_rad_s = 0.0f;
		} else {
			// Minimum-Jerk Polynomial: s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
			float tau = motor->m_traj_time / motor->m_traj_duration;
			if (tau > 1.0f) tau = 1.0f;
			float tau2 = tau * tau;
			float tau3 = tau2 * tau;
			float tau4 = tau3 * tau;
			float tau5 = tau4 * tau;
			float s = 10.0f * tau3 - 15.0f * tau4 + 6.0f * tau5;
			
			// Derivative: ds/dtau = 30*tau^2 - 60*tau^3 + 30*tau^4
			float ds_dtau = 30.0f * tau2 - 60.0f * tau3 + 30.0f * tau4;
			float delta_angle = motor->m_traj_target_angle - motor->m_traj_start_angle;

			motor->m_pos_pid_set = motor->m_traj_start_angle + s * delta_angle;
			target_vel_rad_s = (ds_dtau / motor->m_traj_duration) * delta_angle;
		}
	}

	float angle_set = motor->m_pos_pid_set;

	// Clamp target within software joint limits
	utils_truncate_number(&angle_set, conf_now->joint_pos_min, conf_now->joint_pos_max);

	float error = angle_set - angle_now;
	float pole_pairs = (float)conf_now->foc_motor_pole_pairs;
	float gear_ratio = (conf_now->gear_ratio > 0.1f) ? conf_now->gear_ratio : 17.0f;

	// 2. Velocity Tracking & Damping (MIT Mini Cheetah Impedance Model)
	float actual_joint_vel = (motor->m_speed_est_fast / pole_pairs) / gear_ratio; // Output rad/s
	float vel_error = target_vel_rad_s - actual_joint_vel;

	// 3. Friction Feedforward (Zero for direct drive bare motor, 0.85A for cycloid gearbox)
	float iq_friction_ff = (gear_ratio <= 1.05f) ? 0.0f : (0.85f * tanhf(target_vel_rad_s / 0.05f));

	// 4. MIT Impedance PD Controller with bounded stiction integral
	// Direct drive bare motor: Kp = 10.5 A/rad, Kd = 0.075 A/(rad/s), Ki = 1.5 A/(rad*s)
	float p_gain, d_gain, ki_gain;
	if (gear_ratio <= 1.05f) {
		p_gain = 10.5f;
		d_gain = 0.075f;
		ki_gain = 1.5f;
	} else {
		// For 1:17 Cycloid Gearbox:
		// Active gains: Kp = 35.0 A/rad, Kd = 0.80 A/(rad/s), Ki = 15.0 A/(rad*s)
		p_gain = (conf_now->p_pid_kp > 1.0f) ? conf_now->p_pid_kp : 35.0f;
		d_gain = (conf_now->p_pid_kd > 0.01f) ? conf_now->p_pid_kd : 0.80f;
		ki_gain = (conf_now->p_pid_ki > 0.01f) ? conf_now->p_pid_ki : 15.0f;
	}
	float eff_pos_error = error;
	if (gear_ratio <= 1.05f) {
		if (fabsf(target_vel_rad_s) < 0.001f && fabsf(error) < 0.00060f) {
			eff_pos_error = 0.0f;
		}
	} else {
		// Backlash deadband filter (0.00150 rad = 0.086 deg) for cycloid pin tolerance
		if (fabsf(target_vel_rad_s) < 0.001f && fabsf(error) < 0.00150f) {
			eff_pos_error = 0.0f;
			vel_error = 0.0f;
		}
	}
	float p_term = eff_pos_error * p_gain;
	float d_term = vel_error * d_gain;
	if (ki_gain > 0.0f) {
		float max_pos_i = (gear_ratio <= 1.05f) ? 0.020f : 2.00f;
		if (gear_ratio <= 1.05f) {
			// Standard Industrial Integral Deadband (0.00100 rad = 0.057 deg)
			// Suspends integration within tolerance deadband to eliminate limit cycles and cogging hunting.
			// Max holding current = Kp*deadband (30 * 0.00100 = 0.030A) + max_pos_i (0.020A) = 0.050A << 0.080A.
			float deadband = 0.00100f;
			if (fabsf(error) > deadband && fabsf(error) < 0.17f) {
				float eff_error = (error > 0.0f) ? (error - deadband) : (error + deadband);
				motor->m_pos_i_term += ki_gain * eff_error * dt;
				utils_truncate_number_abs(&motor->m_pos_i_term, max_pos_i);
			} else if (fabsf(error) >= 0.17f) {
				motor->m_pos_i_term = 0.0f;
			}
			// Within deadband: d(m_pos_i_term)/dt = 0 (stable hold, no bleed-slip cycle).
		} else {
			// For 1:17 gearbox, allow integration up to 0.70 rad (40 deg)
			// with deadband 0.0015 rad (0.086 deg) to prevent hunting
			float deadband = 0.00150f;
			if (fabsf(error) > deadband && fabsf(error) < 0.70f) {
				float eff_error = (error > 0.0f) ? (error - deadband) : (error + deadband);
				motor->m_pos_i_term += ki_gain * eff_error * dt;
				utils_truncate_number_abs(&motor->m_pos_i_term, max_pos_i);
			} else if (fabsf(error) >= 0.70f) {
				motor->m_pos_i_term = 0.0f;
			}
		}
	} else {
		motor->m_pos_i_term = 0.0f;
	}

	float iq_cmd = p_term + d_term + motor->m_pos_i_term + iq_friction_ff;

	// 5. Holding Current Limit (Use trajectory max_current_a if specified)
	float hold_limit_a = (motor->m_pos_holding_current_limit > 0.1f)
		? motor->m_pos_holding_current_limit
		: ((conf_now->l_current_max > 0.1f) ? conf_now->l_current_max : 6.60f);
	utils_truncate_number_abs(&iq_cmd, hold_limit_a);

	motor->m_iq_set = iq_cmd; // Commanded torque current in Amperes -> 20kHz Current Loop
}

/**
  * @brief  Speed Controller Loop (Cascaded Current-Mode FOC: Output = Iq in A)
  */
void foc_run_pid_control_speed(bool index_found, float dt, motor_all_state_t *motor) {
	if (motor == NULL || motor->m_conf == NULL) {
		return;
	}
	mc_configuration *conf_now = motor->m_conf;
	float pole_pairs = (float)conf_now->foc_motor_pole_pairs;
	if (pole_pairs < 1.0f) {
		pole_pairs = 21.0f;
	}

	if (dt < 0.0001f || dt > 0.01f) {
		dt = 0.001f;
	}

	float erpm_raw = RADPS2RPM_f(motor->m_speed_est_fast);

	if (motor->m_control_mode != CONTROL_MODE_SPEED) {
		motor->m_speed_i_term = 0.0f;
		motor->m_speed_prev_error = 0.0f;
		motor->m_speed_d_filter = erpm_raw;
		motor->m_speed_d_filter_proc = erpm_raw;
		motor->m_openloop_spinup_active = false;
		motor->m_openloop_spinup_time = 0.0f;
		return;
	}

	float gear_ratio_speed = (conf_now->gear_ratio > 0.1f) ? conf_now->gear_ratio : 17.0f;
	float default_alpha = (gear_ratio_speed <= 1.05f) ? 0.08f : 0.20f;
	float speed_filter = (conf_now->s_pid_kd_filter > 0.005f) ? conf_now->s_pid_kd_filter : default_alpha;
	utils_truncate_number(&speed_filter, 0.02f, 0.50f);
	UTILS_LP_FAST(motor->m_speed_d_filter, erpm_raw, speed_filter);
	float erpm = motor->m_speed_d_filter;

	if (SIGN(motor->m_speed_command_rpm) != SIGN(motor->m_speed_pid_set_rpm)) {
		motor->m_speed_i_term = 0.0f;
	}

	/* Smooth continuous acceleration ramp from 0 to target speed */
	float default_ramp = (gear_ratio_speed <= 1.05f) ? 4200.0f : 1800.0f;
	float ramp_rate = (conf_now->s_pid_ramp_erpms_s > 100.0f && gear_ratio_speed > 1.05f) ? conf_now->s_pid_ramp_erpms_s : default_ramp;
	utils_step_towards((float*)&motor->m_speed_pid_set_rpm, motor->m_speed_command_rpm, ramp_rate * dt);

	float target_erpm = motor->m_speed_pid_set_rpm;
	float target_mech_rpm = target_erpm / pole_pairs;
	float error_erpm = target_erpm - erpm;

	/* Deadband when stopping */
	if (fabsf(target_mech_rpm) < 1.0f && fabsf(motor->m_speed_command_rpm / pole_pairs) < 1.0f) {
		motor->m_speed_i_term = 0.0f;
		motor->m_speed_prev_error = 0.0f;
		motor->m_iq_set = 0.0f;
		motor->m_openloop_spinup_active = false;
		motor->m_openloop_spinup_time = 0.0f;
		return;
	}

	/* Proportional + Damping controller with integral action */
	float speed_kp;
	float speed_ki;
	float iq_friction;
	if (gear_ratio_speed <= 1.05f) {
		speed_kp = (conf_now->s_pid_kp > 0.00001f) ? conf_now->s_pid_kp : 0.00020f;
		speed_ki = (conf_now->s_pid_ki > 0.00001f) ? conf_now->s_pid_ki : 0.00025f;
		iq_friction = 0.035f * tanhf(target_mech_rpm / 10.0f);
	} else {
		/* Geared transmission (1:17 Cycloid Gearbox)
		 * Feedforward-dominant: 0.85A overcomes cam friction smoothly,
		 * gentle Kp/Ki gains prevent resonance and limit cycling */
		speed_kp = (conf_now->s_pid_kp > 0.00001f && conf_now->s_pid_kp < 0.0020f) ? conf_now->s_pid_kp : 0.0010f;
		speed_ki = (conf_now->s_pid_ki > 0.00001f && conf_now->s_pid_ki < 0.0030f) ? conf_now->s_pid_ki : 0.0015f;
		iq_friction = 0.85f * tanhf(target_mech_rpm / 5.0f);
	}
	float p_term = speed_kp * error_erpm;

	float erpm_diff = erpm - motor->m_speed_d_filter_proc;
	motor->m_speed_d_filter_proc += 0.20f * erpm_diff;
	float kd_gain = (gear_ratio_speed <= 1.05f) ? 0.0f : conf_now->s_pid_kd;
	float d_term = -kd_gain * erpm_diff / dt;
	utils_truncate_number_abs(&d_term, SPEED_IQ_D_MAX_A);

	/* Bidirectional speed current limits */
	float iq_limit = (gear_ratio_speed <= 1.05f) ? 2.50f : conf_now->l_current_max;
	if (iq_limit < 0.2f) iq_limit = 0.2f;
	float iq_min = -iq_limit;
	float iq_max = iq_limit;

	/* Speed Integral action with anti-windup */
	float i_max = (gear_ratio_speed <= 1.05f) ? 1.50f : (conf_now->l_current_max * 0.75f);
	if (i_max > 3.00f) i_max = 3.00f;
	if (i_max < 0.20f) i_max = 0.20f;
	if (speed_ki > 0.0f) {
		motor->m_speed_i_term += speed_ki * error_erpm * dt;
		utils_truncate_number_abs(&motor->m_speed_i_term, i_max);
	} else {
		motor->m_speed_i_term = 0.0f;
	}

	float iq_cmd = iq_friction + p_term + motor->m_speed_i_term + d_term;
	utils_truncate_number(&iq_cmd, iq_min, iq_max);
	motor->m_iq_set = iq_cmd;
}

/**
  * @brief  VESC Field Weakening Controller
  */
void foc_run_fw(motor_all_state_t *motor, float dt) {
	mc_configuration *conf = motor->m_conf;
	motor_state_t *state_m = &motor->m_motor_state;

	if (conf->gear_ratio <= 1.05f || conf->foc_fw_current_max < 0.001f) {
		motor->m_i_fw_set = 0.0f;
		return;
	}

	if (motor->m_state != MC_STATE_RUNNING) {
		motor->m_i_fw_set = 0.0f;
		return;
	}

	float current_max = conf->l_current_max;
	float i_mag = NORM2_f(state_m->id, state_m->iq);

	/* Normalize duty to maximum linear SVPWM modulation depth (1/sqrt(3) * l_max_duty)
	 * state_m->duty_now is V_mag / V_bus in range [0, 1/sqrt(3) ~= 0.577].
	 * Normalization scales full modulation to 1.0 so duty_target = 0.85 triggers properly. */
	float max_mod = ONE_BY_SQRT3 * conf->l_max_duty;
	float duty = (max_mod > 0.1f) ? (state_m->duty_now / max_mod) : state_m->duty_now;
	float duty_target = conf->foc_fw_duty_start;

	if (duty > duty_target) {
		/* Only advance field weakening if total current is within limit */
		if (i_mag < current_max) {
			float duty_err = duty - duty_target;
			motor->m_i_fw_set += duty_err * conf->foc_fw_current_max * dt * 10.0f;
			if (motor->m_i_fw_set > conf->foc_fw_current_max) {
				motor->m_i_fw_set = conf->foc_fw_current_max;
			}
		}
	} else {
		/* Always allow field weakening to ramp down to zero */
		motor->m_i_fw_set -= (duty_target - duty) * conf->foc_fw_current_max * dt * 20.0f;
		if (motor->m_i_fw_set < 0.0f) {
			motor->m_i_fw_set = 0.0f;
		}
	}
}

/**
  * @brief  Pre-calculate frequent FOC constants from configuration
  */
void foc_precalc_values(motor_all_state_t *motor) {
	mc_configuration *conf_now = motor->m_conf;
	motor->p_lq = conf_now->foc_motor_l;
	motor->p_ld = conf_now->foc_motor_l;
	motor->p_duty_norm = TWO_BY_SQRT3 / conf_now->foc_overmod_factor;
	motor->p_fs = conf_now->foc_f_zv;
	motor->p_dt = 1.0f / motor->p_fs;
}

/**
  * @brief  Update Multi-turn Motor Shaft & 1:17 Cycloidal Joint Angle Accumulator from Home (0.0)
  */
void foc_update_cycloidal_joint_angle(motor_all_state_t *motor, float raw_mech_angle_rad) {
	if (motor == NULL || motor->m_conf == NULL) return;

	// Lần đầu bật nguồn: Tự động ghi nhận góc bật nguồn làm Home 0.0 nếu chưa được Set Home thủ công
	if (!motor->m_home_calibrated) {
		motor->m_mech_home_offset = raw_mech_angle_rad;
		motor->m_home_calibrated = true;
		motor->m_prev_mech_angle = raw_mech_angle_rad;
		motor->m_turn_count = 0;
	}

	motor->m_mech_angle_single = raw_mech_angle_rad;

	// Phát hiện tràn ranh giới 0 <-> 2PI
	float d_angle = motor->m_mech_angle_single - motor->m_prev_mech_angle;

	if (d_angle < -(float)M_PI) {
		motor->m_turn_count++;
	} else if (d_angle > (float)M_PI) {
		motor->m_turn_count--;
	}
	motor->m_prev_mech_angle = motor->m_mech_angle_single;

	// Góc cơ học thực tế tương đối so với vị trí Home
	float angle_rel = motor->m_mech_angle_single - motor->m_mech_home_offset;

	// Tổng góc trục động cơ (Radians) tính từ vị trí Home
	motor->m_total_mech_angle = ((float)motor->m_turn_count * 2.0f * (float)M_PI) + angle_rel;

	// Góc đầu ra của khớp sau tỉ số truyền (mặc định 1:1 cho Direct Drive hoặc 1:17 cho hộp số)
	motor->m_joint_angle = (motor->m_total_mech_angle / motor->m_conf->gear_ratio) * (float)motor->m_conf->encoder_direction;
}

/**
  * @brief  MIT Mini Cheetah Real-Time Impedance Control
  *         tau = kp * (p_des - p) + kd * (v_des - v) + t_ff
  *         Output: direct quadrature current Iq command (A)
  */
void foc_run_mit_control(motor_all_state_t *motor) {
	if (motor == NULL || motor->m_conf == NULL) {
		return;
	}
	mc_configuration *conf = motor->m_conf;
	float gear_ratio = (conf->gear_ratio > 0.1f) ? conf->gear_ratio : 1.0f;
	float pole_pairs = (float)conf->foc_motor_pole_pairs;
	if (pole_pairs < 1.0f) {
		pole_pairs = 21.0f;
	}

	float p_actual = motor->m_joint_angle; // Output joint angle (rad)
	float v_actual = (motor->m_speed_est_fast / pole_pairs) / gear_ratio; // Output joint velocity (rad/s)

	/* Real-time Impedance Control Law */
	float torque_cmd = motor->m_mit_kp * (motor->m_mit_p_des - p_actual)
	                 + motor->m_mit_kd * (motor->m_mit_v_des - v_actual)
	                 + motor->m_mit_t_ff;

	/* Joint torque to motor current conversion: Kt = 1.5 * pp * lambda * gear_ratio */
	float lambda = (conf->foc_motor_flux_linkage > 0.005f) ? conf->foc_motor_flux_linkage : 0.0300f;
	float kt_joint = 1.5f * pole_pairs * lambda * gear_ratio;
	if (kt_joint < 0.05f) {
		kt_joint = 0.6615f;
	}

	float iq_cmd = torque_cmd / kt_joint;
	utils_truncate_number_abs(&iq_cmd, conf->l_current_max);

	motor->m_iq_set = iq_cmd;
}

