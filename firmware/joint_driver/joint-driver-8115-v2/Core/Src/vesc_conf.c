/*
	Author: Vu Duc Du
	Adapted for STM32G4 HAL Joint Driver - Cycloidal Actuator Project

	This file is part of the VESC firmware.
	GNU General Public License v3. See <http://www.gnu.org/licenses/>.
 */

#include "vesc_conf.h"
#include <math.h>

/**
  * @brief Load default VESC parameters tuned for GB8115-4 Motor & 1:17 Cycloidal Joint
  */
void vesc_conf_set_defaults(mc_configuration *conf)
{
    if (conf == NULL) return;

    // Switching Frequency & Limits (36V Rated Bus, GB8115-4 Rated 340 RPM)
    conf->foc_f_zv = 20000.0f;           // 20 kHz PWM Frequency
    conf->l_max_duty = 0.95f;            // 95% max duty → 19.74V linear headroom, 2.5µs low-side window
    conf->l_min_duty = 0.005f;           // 0.5% min duty cycle

    // Controller phase-domain parameters for the assembled GB8115-4.
    // R was identified by the locked-rotor regression V=R*I+Vdrop (RMSE 0.058 V).
    // L is the per-phase value from the 3.14 mH line-to-line specification.
    // Lambda was identified from the 3 V direct-Vq run: (Vq-R*Iq)/omega_e ~= 0.030 Wb.
    conf->foc_motor_pole_pairs = 21;       // 21 Pole Pairs (42 Magnets)
    conf->foc_motor_r = 2.263f;            // Phase resistance 2.263 Ohm
    conf->foc_motor_l = 0.000100f;         // Phase inductance 100 µH
    conf->foc_motor_flux_linkage = 0.0300f;// Flux linkage 30.0 mWb (from direct identification)
    conf->foc_motor_ld_lq_diff = 0.0f;     // Surface PMSM (non-salient)

    // GB8115-4 Direct Drive Mode (36V, 340 RPM rated)
    conf->gear_ratio = 1.0f;               // 1:1 Direct Drive Motor Ratio
    conf->encoder_direction = -1;          // Inverted physical encoder direction (GB8115-4 AS5048A)
    conf->joint_pos_min = -1000000.0f;     // Unlimited continuous rotation
    conf->joint_pos_max =  1000000.0f;     // Unlimited continuous rotation

    // Current Controller (PI D/Q) - 20kHz Inner Loop (Tuned for smooth bare motor operation)
    conf->foc_current_kp = 0.25f;          // Stable, quiet bare-rotor response
    conf->foc_current_ki = 4500.0f;        // Smooth current tracking
    conf->foc_current_filter_const = 0.18f;
    conf->foc_cc_decoupling = FOC_CC_DECOUPLING_BEMF; // Bù khử ghép chéo d-q

    // Speed Controller (Feedforward + Damping + bounded Integral for zero steady-state error)
    // At 36V, 340 RPM = 7140 ERPM (119 Hz electrical fundamental)
    conf->s_pid_kp = 0.00020f;            // Load stiffness (strong load-carrying torque against disturbances)
    conf->s_pid_ki = 0.00025f;            // Bounded I-term (smooth integral load rejection)
    conf->s_pid_kd = 0.0f;                // Zero D-term
    conf->s_pid_kd_filter = 0.20f;        // ~32 Hz filter (eliminates phase lag)
    conf->s_pid_min_erpm = 10.0f;          // 10 ERPM deadband (~0.48 RPM motor)
    conf->s_pid_ramp_erpms_s = 4200.0f;    // 4200 ERPM/s (smooth continuous ramp to 340 RPM in ~1.7s)

    // Position Controller (MIT Mini Cheetah Impedance PD with near-target stiction compensation)
    conf->p_pid_kp = 12.0f;                // Kp_pos = 12.0 A/rad (~16.3 Nm/rad Joint Stiffness)
    conf->p_pid_ki = 1.0f;                 // Stiction compensation (< 5 deg, bounded to 0.5A)
    conf->p_pid_kd = 0.40f;                // Kd_pos = 0.40 A/(rad/s) (Virtual Joint Damping)
    conf->p_pid_kd_proc = 0.05f;           // Damping on measurement
    conf->p_pid_kd_filter = 0.2f;
    conf->p_pid_ang_div = 1.0f;
    conf->p_pid_gain_dec_angle = 0.0f;

    // Observer & Sensorless Configuration
    conf->foc_observer_type = FOC_OBSERVER_ORTEGA_ORIGINAL;
    // VESC Ortega scaling uses gamma * lambda^2 ~= 1000.
    conf->foc_observer_gain = 1.11e6f;
    // PLL Speed Estimator (wn=200 rad/s ~31.8Hz BW, zeta=1.0 for zero-lag critically damped tracking)
    conf->foc_pll_kp = 400.0f;             // K_pll_1 = 2 * zeta * wn = 400.0
    conf->foc_pll_ki = 40000.0f;           // K_pll_2 = wn^2 = 40000.0
    conf->foc_sl_erpm = 2000.0f;

    // Field Weakening (Active near voltage boundary to ensure 100% stability at 340 RPM under load)
    conf->foc_fw_current_max = 1.50f;      // 1.5A max field weakening for high-speed margin
    conf->foc_fw_duty_start = 0.88f;       // Start FW at 88% duty
    conf->foc_fw_ramp_time = 0.2f;         // 200ms ramp time
    conf->foc_fw_backoff = 0.5f;

    // Overmodulation & Voltage Vector Limits
    conf->foc_overmod_factor = 1.08f;      // 8% overmodulation for SVPWM voltage headroom at 340 RPM (22.45V)
    conf->foc_mag_vd_max = 0.1f;           // Max 10% voltage in Vd (prevent d-axis stealing sampling margin)

    // Protection & Safety Limits (Nominal 36V, 340 RPM Rated, Peak 4.00A)
    conf->l_current_max = 4.00f;           // 4.0A peak for dynamic acceleration & breakaway
    conf->l_current_min = -4.00f;          // -4.0A braking limit
    conf->l_in_current_max = 20.0f;        // 20A max power supply input
    conf->l_in_current_min = -10.0f;       // -10A max regen charging
    conf->l_max_erpm = 8500.0f;            // 340 RPM * 21 = 7140 ERPM (8500 ERPM ~ 405 RPM safety cutoff)
    conf->l_min_erpm = -8500.0f;
    conf->l_max_erpm_fbreak = 10000.0f;
    conf->l_max_erpm_fbreak_cc = 10000.0f;
    conf->l_voltage_max = 45.0f;           // 45.0V max bus voltage (OVP - Safe below 50V capacitor rating)
    conf->l_voltage_min = 20.0f;           // 20.0V min bus voltage (UVP for 36V system)
    conf->l_temp_fet_start = 85.0f;      // MOSFET thermal warning at 85C
    conf->l_temp_fet_end = 95.0f;        // MOSFET cutoff at 95C
    conf->l_temp_motor_start = 80.0f;    // Motor thermal warning at 80C
    conf->l_temp_motor_end = 90.0f;      // Motor cutoff at 90C

    // Sensor Mode
    conf->foc_sensor_mode = FOC_SENSOR_MODE_ENCODER; // SPI Encoder (AS5048A)
    conf->foc_encoder_inverted = false;
}
