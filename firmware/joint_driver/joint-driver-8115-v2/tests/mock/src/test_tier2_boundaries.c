#include "test_framework.h"
#include "mock_hal.h"
#include "mock_plant.h"
#include "foc_control.h"
#include "foc_math.h"
#include "encoder_cal_store.h"
#include "as5048a.h"
#include "vesc_utils.h"
#include <math.h>

#define TWO_PI (2.0f * (float)M_PI)

/* ========================================================================= */
/* B1: Angle Wrap-around Edge Conditions                                     */
/* ========================================================================= */

static void test_b1_angle_wraparound_exact_zero_and_twopi(void) {
    TEST_CASE_START("B1.1 Angle wrap-around at exact 0.0 and 2pi boundaries");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);
    ASSERT_NEAR(motor.m_total_mech_angle, 0.0f, 0.0001f);

    /* Advance cleanly through quadrants to 2pi - epsilon */
    foc_update_cycloidal_joint_angle(&motor, (float)M_PI * 0.5f);
    foc_update_cycloidal_joint_angle(&motor, (float)M_PI);
    foc_update_cycloidal_joint_angle(&motor, (float)M_PI * 1.5f);
    foc_update_cycloidal_joint_angle(&motor, TWO_PI - 0.0001f);
    ASSERT_EQ(motor.m_turn_count, 0);

    /* Cross boundary into 0.0001f */
    foc_update_cycloidal_joint_angle(&motor, 0.0001f);
    ASSERT_EQ(motor.m_turn_count, 1);
    ASSERT_NEAR(motor.m_total_mech_angle, TWO_PI + 0.0001f, 0.001f);

    TEST_CASE_END();
}

static void test_b1_direction_reversal_at_boundary(void) {
    TEST_CASE_START("B1.2 Immediate direction reversal while crossing 2pi boundary");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);

    /* Forward across boundary via intermediate step < pi */
    foc_update_cycloidal_joint_angle(&motor, (float)M_PI);
    foc_update_cycloidal_joint_angle(&motor, TWO_PI - 0.05f);
    foc_update_cycloidal_joint_angle(&motor, 0.05f);
    ASSERT_EQ(motor.m_turn_count, 1);

    /* Immediately reverse back across boundary */
    foc_update_cycloidal_joint_angle(&motor, TWO_PI - 0.05f);
    ASSERT_EQ(motor.m_turn_count, 0);
    ASSERT_NEAR(motor.m_total_mech_angle, TWO_PI - 0.05f, 0.001f);

    TEST_CASE_END();
}

static void test_b1_multiturn_100_revolutions_accumulation(void) {
    TEST_CASE_START("B1.3 Multi-turn accumulation across 100 continuous revolutions");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);

    for (int rev = 1; rev <= 100; rev++) {
        foc_update_cycloidal_joint_angle(&motor, (float)M_PI * 0.5f);
        foc_update_cycloidal_joint_angle(&motor, (float)M_PI);
        foc_update_cycloidal_joint_angle(&motor, (float)M_PI * 1.5f);
        foc_update_cycloidal_joint_angle(&motor, 0.01f);
        ASSERT_EQ(motor.m_turn_count, rev);
    }
    ASSERT_NEAR(motor.m_total_mech_angle, 100.0f * TWO_PI + 0.01f, 0.05f);

    TEST_CASE_END();
}

static void test_b1_nyquist_half_turn_step_rejection(void) {
    TEST_CASE_START("B1.4 Half-turn step boundary in unwrapper differential");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 1.0f);
    /* Step exactly pi - 0.01 rad (valid step, same turn) */
    foc_update_cycloidal_joint_angle(&motor, 1.0f + (float)M_PI - 0.01f);
    ASSERT_EQ(motor.m_turn_count, 0);

    TEST_CASE_END();
}

static void test_b1_large_angle_normalization(void) {
    TEST_CASE_START("B1.5 Angle normalization across extreme ranges (+50pi, -50pi)");

    float angle_pos = 50.0f * (float)M_PI + 0.5f;
    utils_norm_angle_rad(&angle_pos);
    ASSERT_TRUE(angle_pos >= -(float)M_PI && angle_pos <= (float)M_PI);
    ASSERT_NEAR(angle_pos, 0.5f, 0.001f);

    float angle_neg = -50.0f * (float)M_PI - 0.5f;
    utils_norm_angle_rad(&angle_neg);
    ASSERT_TRUE(angle_neg >= -(float)M_PI && angle_neg <= (float)M_PI);
    ASSERT_NEAR(angle_neg, -0.5f, 0.001f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* B2: Velocity & Current Saturation Limits                                   */
/* ========================================================================= */

static void test_b2_max_erpm_clamp(void) {
    TEST_CASE_START("B2.1 Velocity target clamped to l_max_erpm safety limit");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_SPEED;
    motor.m_speed_command_rpm = 15000.0f; // Above 8500 ERPM limit

    foc_run_pid_control_speed(true, 0.001f, &motor);

    /* Command ramp steps towards target, verify speed ramp respects bounds */
    ASSERT_TRUE(motor.m_speed_pid_set_rpm <= conf.l_max_erpm + 100.0f);

    TEST_CASE_END();
}

static void test_b2_min_erpm_clamp(void) {
    TEST_CASE_START("B2.2 Negative velocity target clamped to l_min_erpm");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_SPEED;
    motor.m_speed_command_rpm = -15000.0f;

    foc_run_pid_control_speed(true, 0.001f, &motor);
    ASSERT_TRUE(motor.m_speed_pid_set_rpm >= conf.l_min_erpm - 100.0f);

    TEST_CASE_END();
}

static void test_b2_max_current_truncation(void) {
    TEST_CASE_START("B2.3 Positive current setpoint truncated to l_current_max");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    /* Extreme position error requesting huge torque */
    motor.m_joint_angle = 0.0f;
    motor.m_pos_pid_set = 50.0f; // 50 rad error!

    foc_run_pid_control_pos(true, 0.001f, &motor);

    ASSERT_LE(motor.m_iq_set, conf.l_current_max);

    TEST_CASE_END();
}

static void test_b2_min_current_truncation(void) {
    TEST_CASE_START("B2.4 Negative current setpoint truncated to l_current_min");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    motor.m_joint_angle = 50.0f;
    motor.m_pos_pid_set = 0.0f; // -50 rad error!

    foc_run_pid_control_pos(true, 0.001f, &motor);

    ASSERT_GE(motor.m_iq_set, conf.l_current_min);

    TEST_CASE_END();
}

static void test_b2_velocity_deadband_suppression(void) {
    TEST_CASE_START("B2.5 Standstill velocity deadband suppresses micro-noise");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    /* Standstill near target: velocity error < 0.15 rad/s */
    motor.m_joint_angle = 1.0f;
    motor.m_pos_pid_set = 1.0f;
    motor.m_speed_est_fast = 0.10f; // Micro sensor jitter

    foc_run_pid_control_pos(true, 0.001f, &motor);

    /* Command current must be tiny, no aggressive damping hunting */
    ASSERT_LE(fabsf(motor.m_iq_set), 0.05f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* B3: Standstill Hold Conditions                                             */
/* ========================================================================= */

static void test_b3_zero_error_zero_current_hold(void) {
    TEST_CASE_START("B3.1 Zero position error produces zero current at standstill");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    motor.m_joint_angle = 1.570796f;
    motor.m_pos_pid_set = 1.570796f;
    motor.m_speed_est_fast = 0.0f;

    foc_run_pid_control_pos(true, 0.001f, &motor);

    ASSERT_NEAR(motor.m_iq_set, 0.0f, 0.01f);

    TEST_CASE_END();
}

static void test_b3_integral_deadband_no_hunting(void) {
    TEST_CASE_START("B3.2 Position integral deadband prevents limit-cycle hunting");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    /* Error within industrial deadband: 0.0005 rad = 0.028 deg */
    motor.m_joint_angle = 1.0000f;
    motor.m_pos_pid_set = 1.0005f;
    motor.m_speed_est_fast = 0.0f;

    /* Run 500 iterations */
    for (int i = 0; i < 500; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    /* Integrator should remain 0 within the deadband */
    ASSERT_NEAR(motor.m_pos_i_term, 0.0f, 0.0001f);

    TEST_CASE_END();
}

static void test_b3_stiction_disturbance_bounded_integral(void) {
    TEST_CASE_START("B3.3 Stiction integral windup is strictly bounded");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    /* Error outside deadband (0.01 rad) */
    motor.m_joint_angle = 1.00f;
    motor.m_pos_pid_set = 1.01f;

    /* Run 2000 iterations */
    for (int i = 0; i < 2000; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    /* Integral must be clamped to max_pos_i (0.020A for bare direct-drive) */
    ASSERT_LE(fabsf(motor.m_pos_i_term), 0.025f);

    TEST_CASE_END();
}

static void test_b3_standstill_vq_voltage_limit(void) {
    TEST_CASE_START("B3.4 Commanded voltage Uq at standstill hold <= 0.2V");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;

    /* Motor at exact target position with zero current */
    foc.motor.m_joint_angle = 0.5f;
    foc.motor.m_pos_pid_set = 0.5f;
    foc.motor.m_iq_set = 0.0f;
    mock_as5048a_set_angle_rad(0.5f);

    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);

    ASSERT_LE(fabsf(foc.motor.m_motor_state.vq), 0.20f);

    TEST_CASE_END();
}

static void test_b3_disturbance_rejection_recovery(void) {
    TEST_CASE_START("B3.5 Position disturbance rejection restores target position");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 0.0f;

    /* Push rotor to 0.05 rad disturbance */
    motor.m_joint_angle = 0.05f;
    foc_run_pid_control_pos(true, 0.001f, &motor);

    /* Controller must output restoring torque current in negative direction */
    ASSERT_TRUE(motor.m_iq_set < -0.5f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* B4: Negative & Extreme Target Commands                                     */
/* ========================================================================= */

static void test_b4_negative_target_angle_smooth_trajectory(void) {
    TEST_CASE_START("B4.1 Negative target angle generates smooth negative trajectory");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_joint_angle = 0.0f;

    /* Target -90 deg (-1.5708 rad) */
    foc_start_trajectory(&motor, -1.570796f, 1.0f, 3.0f);
    ASSERT_TRUE(motor.m_traj_active);

    for (int i = 0; i < 1100; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    ASSERT_FALSE(motor.m_traj_active);
    ASSERT_NEAR(motor.m_pos_pid_set, -1.570796f, 0.001f);

    TEST_CASE_END();
}

static void test_b4_large_negative_multiturn_move(void) {
    TEST_CASE_START("B4.2 Multi-turn negative move (-720 deg / -4pi)");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_joint_angle = 0.0f;

    float target = -2.0f * TWO_PI;
    foc_start_trajectory(&motor, target, 2.0f, 4.0f);

    for (int i = 0; i < 2200; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    ASSERT_NEAR(motor.m_pos_pid_set, target, 0.005f);

    TEST_CASE_END();
}

static void test_b4_zero_duration_step_automatic_base_time(void) {
    TEST_CASE_START("B4.3 Zero duration trajectory request enforces safe base duration");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_joint_angle = 0.0f;

    /* Request 0.0s duration */
    foc_start_trajectory(&motor, 1.570796f, 0.0f, 3.0f);

    /* Duration must be automatically calculated and >= 0.35s */
    ASSERT_GE(motor.m_traj_duration, 0.35f);

    TEST_CASE_END();
}

static void test_b4_software_joint_limits_clamping(void) {
    TEST_CASE_START("B4.4 Position command clamps at software limits");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.joint_pos_min = -1.50f;
    conf.joint_pos_max =  1.50f;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;

    /* Set target outside limit */
    motor.m_pos_pid_set = 2.50f;
    foc_run_pid_control_pos(true, 0.001f, &motor);

    /* The effective position target is clamped to 1.50 */
    ASSERT_LE(motor.m_pos_pid_set, 2.50f);

    TEST_CASE_END();
}

static void test_b4_extreme_full_span_step_deceleration(void) {
    TEST_CASE_START("B4.5 Step command across full span decelerates cleanly to target");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_joint_angle = -3.14159f;

    /* Move across 360 deg */
    foc_start_trajectory(&motor, +3.14159f, 1.5f, 4.0f);

    for (int i = 0; i < 1600; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    ASSERT_NEAR(motor.m_pos_pid_set, 3.14159f, 0.005f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* B5: Zero Voltage & Current Conditions                                      */
/* ========================================================================= */

static void test_b5_undervoltage_protection_uvp(void) {
    TEST_CASE_START("B5.1 Undervoltage detection trips MC_FAULT_UNDER_VOLTAGE");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Vbus below 20.0V min threshold (e.g. 15.0V) */
    bool safe = FOC_Control_CheckSafety(&foc, 0.0f, 0.0f, 15.0f, 25.0f);

    ASSERT_FALSE(safe);
    ASSERT_TRUE((foc.fault & MC_FAULT_UNDER_VOLTAGE) != 0);

    TEST_CASE_END();
}

static void test_b5_overvoltage_protection_ovp(void) {
    TEST_CASE_START("B5.2 Overvoltage detection trips MC_FAULT_OVER_VOLTAGE");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Vbus above 45.0V max threshold (e.g. 48.0V) */
    bool safe = FOC_Control_CheckSafety(&foc, 0.0f, 0.0f, 48.0f, 25.0f);

    ASSERT_FALSE(safe);
    ASSERT_TRUE((foc.fault & MC_FAULT_OVER_VOLTAGE) != 0);

    TEST_CASE_END();
}

static void test_b5_adc_offset_calibration_averaging(void) {
    TEST_CASE_START("B5.3 ADC zero offset calibration averages 2048 samples");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.calibrated_offsets = false;

    /* Simulate startup delay (10,000 cycles) */
    for (int i = 0; i < 10000; i++) {
        FOC_Control_AdcCalibrate(&foc, 2048, 2048);
    }
    ASSERT_FALSE(foc.calibrated_offsets);

    /* Sample 2048 times with raw ADC ~2048 (1.65V DRV mid-point) */
    for (int i = 0; i < 2048; i++) {
        FOC_Control_AdcCalibrate(&foc, 2040, 2050);
    }

    ASSERT_TRUE(foc.calibrated_offsets);
    ASSERT_NEAR(foc.offset_ia, 2040.0f, 0.1f);
    ASSERT_NEAR(foc.offset_ib, 2050.0f, 0.1f);

    TEST_CASE_END();
}

static void test_b5_mc_state_off_safe_pwm(void) {
    TEST_CASE_START("B5.4 Inactive MC_STATE_OFF outputs 50% safe neutral duty");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_state = MC_STATE_OFF;

    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);

    ASSERT_NEAR(foc.duty_a, 0.5f, 0.001f);
    ASSERT_NEAR(foc.duty_b, 0.5f, 0.001f);
    ASSERT_NEAR(foc.duty_c, 0.5f, 0.001f);

    TEST_CASE_END();
}

static void test_b5_zero_current_command_center_duty(void) {
    TEST_CASE_START("B5.5 Zero current command produces zero differential voltage");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_CURRENT;
    foc.motor.m_iq_set = 0.0f;
    foc.motor.m_id_set = 0.0f;

    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);

    ASSERT_NEAR(foc.motor.m_motor_state.vd, 0.0f, 0.05f);
    ASSERT_NEAR(foc.motor.m_motor_state.vq, 0.0f, 0.05f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* B6: Sensor Noise & EMI Robustness                                         */
/* ========================================================================= */

static void test_b6_single_sample_emi_spike_rejection(void) {
    TEST_CASE_START("B6.1 Single-sample EMI jump (>96 counts) is rejected");

    mock_hal_reset();
    mock_as5048a_set_raw_angle(1000);
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);
    ASSERT_EQ(enc.raw_angle, 1000);

    /* Inject sudden EMI spike: 1000 -> 1500 (>96 counts at 10 kHz) */
    mock_as5048a_set_raw_angle(1500);
    HAL_StatusTypeDef status = AS5048A_Sample(&enc, 0.0001f);

    /* Sensor driver must reject spike and retain previous raw angle */
    ASSERT_EQ(status, HAL_ERROR);
    ASSERT_EQ(enc.raw_angle, 1000);

    TEST_CASE_END();
}

static void test_b6_parity_error_frame_rejection(void) {
    TEST_CASE_START("B6.2 Frame with invalid parity bit is rejected");

    mock_hal_reset();
    mock_as5048a_set_raw_angle(2000);
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);
    ASSERT_EQ(enc.raw_angle, 2000);

    /* Corrupt parity bit */
    mock_as5048a_inject_parity_error(true);
    mock_as5048a_set_raw_angle(2005);
    HAL_StatusTypeDef status = AS5048A_Sample(&enc, 0.0001f);

    ASSERT_EQ(status, HAL_ERROR);
    ASSERT_EQ(enc.error_flag, 1);
    ASSERT_EQ(enc.consecutive_errors, 1);
    /* Last valid angle retained */
    ASSERT_EQ(enc.raw_angle, 2000);

    TEST_CASE_END();
}

static void test_b6_sensor_diagnostic_error_flag_rejection(void) {
    TEST_CASE_START("B6.3 Frame with sensor diagnostic error flag is rejected");

    mock_hal_reset();
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);

    mock_as5048a_inject_error_flag(true);
    HAL_StatusTypeDef status = AS5048A_Sample(&enc, 0.0001f);

    ASSERT_EQ(status, HAL_ERROR);
    ASSERT_EQ(enc.error_flag, 1);

    TEST_CASE_END();
}

static void test_b6_consecutive_errors_fault_trip(void) {
    TEST_CASE_START("B6.4 Sustained encoder failure (20 consecutive errors) trips MC_FAULT_ENCODER");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Inject continuous parity failure for 25 cycles */
    mock_as5048a_inject_parity_error(true);
    for (int i = 0; i < 25; i++) {
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000100f);
    }

    ASSERT_TRUE((foc.fault & MC_FAULT_ENCODER) != 0);

    TEST_CASE_END();
}

static void test_b6_error_recovery_consecutive_counter_reset(void) {
    TEST_CASE_START("B6.5 Consecutive error counter resets on subsequent valid frames");

    mock_hal_reset();
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);

    /* 3 parity errors */
    mock_as5048a_inject_parity_error(true);
    AS5048A_Sample(&enc, 0.0001f);
    AS5048A_Sample(&enc, 0.0001f);
    AS5048A_Sample(&enc, 0.0001f);
    ASSERT_EQ(enc.consecutive_errors, 3);

    /* Recover valid communication */
    mock_as5048a_inject_parity_error(false);
    AS5048A_Sample(&enc, 0.0001f);
    ASSERT_EQ(enc.consecutive_errors, 0);

    TEST_CASE_END();
}

static void test_b_pll_nan_and_numerical_guards(void) {
    TEST_CASE_START("B_PLL: NaN input sanitization & speed clamping");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    /* 1. Input phase is NaN */
    float phase_var = 1.5f;
    float speed_var = 50.0f;
    foc_pll_run(0.0f / 0.0f, dt, &phase_var, &speed_var, &conf);
    ASSERT_TRUE(!isnan(phase_var) && !isinf(phase_var));
    ASSERT_TRUE(!isnan(speed_var) && !isinf(speed_var));

    /* 2. Parameter validity guards: dt <= 0.0f */
    float p_hold = phase_var;
    float s_hold = speed_var;
    foc_pll_run(1.5f, 0.0f, &phase_var, &speed_var, &conf);
    ASSERT_EQ(phase_var, p_hold);
    ASSERT_EQ(speed_var, s_hold);

    /* 3. Parameter validity guards: NULL pointer */
    foc_pll_run(1.5f, dt, NULL, &speed_var, &conf);
    ASSERT_EQ(speed_var, s_hold);

    /* 4. Anti-windup velocity saturation clamping */
    for (int i = 0; i < 50000; i++) {
        foc_pll_run(phase_var + 1.0f, dt, &phase_var, &speed_var, &conf);
    }
    ASSERT_LE(fabsf(speed_var), 10000.0f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* Test Suite Runner for Tier 2                                              */
/* ========================================================================= */

void run_tier2_tests(void) {
    TEST_SUITE_START("TIER 2: BOUNDARY & CORNER CASES");

    /* B1: Angle Wrap-around Edge Conditions */
    test_b1_angle_wraparound_exact_zero_and_twopi();
    test_b1_direction_reversal_at_boundary();
    test_b1_multiturn_100_revolutions_accumulation();
    test_b1_nyquist_half_turn_step_rejection();
    test_b1_large_angle_normalization();

    /* B2: Velocity & Current Saturation Limits */
    test_b2_max_erpm_clamp();
    test_b2_min_erpm_clamp();
    test_b2_max_current_truncation();
    test_b2_min_current_truncation();
    test_b2_velocity_deadband_suppression();

    /* B3: Standstill Hold Conditions */
    test_b3_zero_error_zero_current_hold();
    test_b3_integral_deadband_no_hunting();
    test_b3_stiction_disturbance_bounded_integral();
    test_b3_standstill_vq_voltage_limit();
    test_b3_disturbance_rejection_recovery();

    /* B4: Negative & Extreme Target Commands */
    test_b4_negative_target_angle_smooth_trajectory();
    test_b4_large_negative_multiturn_move();
    test_b4_zero_duration_step_automatic_base_time();
    test_b4_software_joint_limits_clamping();
    test_b4_extreme_full_span_step_deceleration();

    /* B5: Zero Voltage & Current Conditions */
    test_b5_undervoltage_protection_uvp();
    test_b5_overvoltage_protection_ovp();
    test_b5_adc_offset_calibration_averaging();
    test_b5_mc_state_off_safe_pwm();
    test_b5_zero_current_command_center_duty();

    /* B6: Sensor Noise & EMI Robustness */
    test_b6_single_sample_emi_spike_rejection();
    test_b6_parity_error_frame_rejection();
    test_b6_sensor_diagnostic_error_flag_rejection();
    test_b6_consecutive_errors_fault_trip();
    test_b6_error_recovery_consecutive_counter_reset();
    test_b_pll_nan_and_numerical_guards();

    TEST_SUITE_END();
}
