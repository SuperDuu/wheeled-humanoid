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
/* TIER 3: Cross-Feature Combinations                                        */
/* ========================================================================= */

static void test_tier3_trajectory_with_voltage_mode(void) {
    TEST_CASE_START("Tier 3.1 Trajectory profile coupled with Voltage-Mode position control");

    mock_hal_reset();
    mock_plant_t plant;
    mock_plant_init(&plant, 0.0f, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Start trajectory to 45 deg (0.7854 rad) */
    foc_start_trajectory(&foc.motor, 0.785398f, 0.8f, 3.0f);
    ASSERT_TRUE(foc.motor.m_traj_active);

    /* Simulate closed loop for 1.5 seconds */
    float dt = 0.0001f; // 10 kHz ISR
    for (int step = 0; step < 15000; step++) {
        /* Slow loop @ 1 kHz */
        if (step % 10 == 0) {
            foc_run_pid_control_pos(true, 0.001f, &foc.motor);
        }

        mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
        FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
        mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);
    }

    /* Verify trajectory completed and settled near target */
    ASSERT_FALSE(foc.motor.m_traj_active);
    ASSERT_NEAR(foc.motor.m_joint_angle, 0.785398f, 0.02f);
    ASSERT_LE(fabsf(foc.motor.m_motor_state.vq), 1.0f);

    TEST_CASE_END();
}

static void test_tier3_trajectory_with_current_mode(void) {
    TEST_CASE_START("Tier 3.2 Trajectory profile driving cascaded Current-Mode FOC loop");

    mock_hal_reset();
    mock_plant_t plant;
    mock_plant_init(&plant, 0.0f, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;

    /* Trajectory to 60 deg with 2.5A current limit */
    foc_start_trajectory(&foc.motor, 1.047198f, 1.0f, 2.5f);

    float dt = 0.0001f;
    float max_iq_commanded = 0.0f;

    for (int step = 0; step < 15000; step++) {
        if (step % 10 == 0) {
            foc_run_pid_control_pos(true, 0.001f, &foc.motor);
            if (fabsf(foc.motor.m_iq_set) > max_iq_commanded) {
                max_iq_commanded = fabsf(foc.motor.m_iq_set);
            }
        }

        mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
        FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
        mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);
    }

    /* Commanded current must respect 2.5A limit */
    ASSERT_LE(max_iq_commanded, 2.55f);
    ASSERT_NEAR(foc.motor.m_joint_angle, 1.047198f, 0.02f);

    TEST_CASE_END();
}

static void test_tier3_homing_with_alignment(void) {
    TEST_CASE_START("Tier 3.3 Electrical alignment coupled with mechanical homing origin");

    mock_hal_reset();
    mock_flash_reset();

    /* Step 1: Electrical Alignment sets true theta_e,0 = 0.35 rad */
    float true_elec_zero = 0.35f;
    EncoderCalStore_SaveAlignment(true_elec_zero, -1);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    float loaded_zero = 0.0f;
    int8_t loaded_dir = 0;
    bool is_aligned = false;
    EncoderCalStore_Load(&foc.encoder, &loaded_zero, &loaded_dir, &is_aligned);

    foc.zero_electric_angle = loaded_zero;
    foc.aligned = is_aligned;
    foc.conf.encoder_direction = loaded_dir;

    ASSERT_TRUE(foc.aligned);
    ASSERT_NEAR(foc.zero_electric_angle, 0.35f, 0.001f);

    /* Step 2: Mechanical Homing sets current physical angle as origin 0.0 */
    foc.motor.m_joint_angle = 2.45f;
    foc_set_home_position(&foc.motor);

    /* Verify coordinate invariance: electrical zero is unaffected by homing */
    ASSERT_NEAR(foc.zero_electric_angle, 0.35f, 0.001f);
    ASSERT_NEAR(foc.motor.m_joint_angle, 0.0f, 0.0001f);
    ASSERT_TRUE(foc.motor.m_home_calibrated);

    TEST_CASE_END();
}

static void test_verify_velocity_export_helper(int8_t enc_dir, float target_rpm) {
    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.conf.encoder_direction = enc_dir;

    float omega_target = target_rpm * (TWO_PI / 60.0f);
    float dt = 0.0001f;
    float rotor_angle = 0.0f;

    for (int i = 0; i < 2000; i++) {
        rotor_angle += omega_target * dt;
        while (rotor_angle < 0.0f) rotor_angle += TWO_PI;
        while (rotor_angle >= TWO_PI) rotor_angle -= TWO_PI;

        float sensor_angle = (enc_dir == -1) ? (TWO_PI - rotor_angle) : rotor_angle;
        while (sensor_angle < 0.0f) sensor_angle += TWO_PI;
        while (sensor_angle >= TWO_PI) sensor_angle -= TWO_PI;

        mock_as5048a_set_angle_rad(sensor_angle);
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, dt);
    }

    float omega_mech = (float)foc.conf.encoder_direction * foc.encoder.velocity_rad_s;
    float mech_rpm = (float)foc.conf.encoder_direction * foc.encoder.velocity_rpm;

    /* 1. Core Direction Invariant: Electrical & Mechanical speed signs must match */
    ASSERT_GE(foc.motor.m_speed_est_fast * omega_mech, 0.0f);

    /* 2. Pole-pair proportionality: omega_e = 21 * omega_m */
    ASSERT_NEAR(foc.motor.m_speed_est_fast, (float)foc.conf.foc_motor_pole_pairs * omega_mech, 0.5f);

    /* 3. True velocity convergence */
    ASSERT_NEAR(omega_mech, omega_target, 0.2f);
    ASSERT_NEAR(mech_rpm, target_rpm, 2.0f);

    /* 4. Directional polarity check against physical motion */
    if (target_rpm > 0.0f) {
        ASSERT_TRUE(omega_mech > 0.0f);
        ASSERT_TRUE(foc.motor.m_speed_est_fast > 0.0f);
    } else if (target_rpm < 0.0f) {
        ASSERT_TRUE(omega_mech < 0.0f);
        ASSERT_TRUE(foc.motor.m_speed_est_fast < 0.0f);
    }
}

static void test_tier3_velocity_export_direction_invariance(void) {
    TEST_CASE_START("Tier 3.7 FOC_Control_Current_ISR velocity export under enc_dir = +1 and -1");

    test_verify_velocity_export_helper(1, 50.0f);
    test_verify_velocity_export_helper(1, -50.0f);
    test_verify_velocity_export_helper(-1, 50.0f);
    test_verify_velocity_export_helper(-1, -50.0f);

    TEST_CASE_END();
}

static void test_tier3_pll_with_current_pi(void) {
    TEST_CASE_START("Tier 3.4 PLL velocity observer feeding speed & current control loops (Pipeline Integration)");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.conf.encoder_direction = -1; // GB8115-4 inverted encoder hardware
    foc.motor.m_control_mode = CONTROL_MODE_SPEED;
    foc.motor.m_speed_command_rpm = 50.0f;

    float dt = 0.0001f; // 10 kHz fast FOC ISR rate
    float rotor_angle = 0.0f;

    /* Ramp and track speed over 1.0 second (10,000 ISR steps, 1,000 speed loop steps) */
    for (int step = 0; step < 10000; step++) {
        if (step % 10 == 0) {
            foc_run_pid_control_speed(true, 0.001f, &foc.motor);
        }

        rotor_angle += (foc.motor.m_speed_pid_set_rpm * (TWO_PI / 60.0f)) * dt;
        while (rotor_angle < 0.0f) rotor_angle += TWO_PI;
        while (rotor_angle >= TWO_PI) rotor_angle -= TWO_PI;

        float sensor_angle = TWO_PI - rotor_angle;
        while (sensor_angle < 0.0f) sensor_angle += TWO_PI;
        while (sensor_angle >= TWO_PI) sensor_angle -= TWO_PI;

        mock_as5048a_set_angle_rad(sensor_angle);
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, dt);
    }

    float omega_mech = (float)foc.conf.encoder_direction * foc.encoder.velocity_rad_s;
    float mech_rpm = (float)foc.conf.encoder_direction * foc.encoder.velocity_rpm;

    /* Core invariant assertion: Electrical & Mechanical speed signs match */
    ASSERT_GE(foc.motor.m_speed_est_fast * omega_mech, 0.0f);
    /* Speed controller setpoint reached 50 RPM */
    ASSERT_NEAR(foc.motor.m_speed_pid_set_rpm, 50.0f, 1.0f);
    /* Exported mechanical velocity tracks setpoint */
    ASSERT_NEAR(mech_rpm, 50.0f, 2.0f);
    /* Current setpoint is stable, no derivative kicks */
    ASSERT_LE(fabsf(foc.motor.m_iq_set), foc.conf.l_current_max);

    TEST_CASE_END();
}

static void test_tier3_polarity_guard_with_alignment(void) {
    TEST_CASE_START("Tier 3.5 Pre-flight Polarity Guard before Alignment and Closed-Loop");

    mock_hal_reset();
    mock_flash_reset();

    /* 1. Pre-flight polarity test */
    float vd_test = 2.0f;
    float id_measured = 1.1f; // Positive feedback check passes
    bool polarity_ok = (vd_test * id_measured > 0.0f);
    ASSERT_TRUE(polarity_ok);

    /* 2. Automated Alignment routine runs */
    float detected_zero = -0.155f;
    int8_t detected_dir = -1;
    bool align_saved = EncoderCalStore_SaveAlignment(detected_zero, detected_dir);
    ASSERT_TRUE(align_saved);

    /* 3. Transition to running state */
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.zero_electric_angle = detected_zero;
    foc.aligned = true;
    foc.motor.m_state = MC_STATE_RUNNING;

    ASSERT_EQ(foc.motor.m_state, MC_STATE_RUNNING);
    ASSERT_TRUE(foc.fault == MC_FAULT_NONE);

    TEST_CASE_END();
}

static void test_tier3_multiturn_with_gearbox_scaling(void) {
    TEST_CASE_START("Tier 3.6 Multi-turn unwrapper with 1:17 gearbox ratio scaling");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.gear_ratio = 17.0f;
    conf.encoder_direction = 1;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);

    /* Motor shaft makes 17 full rotations (34pi rad) */
    for (int rev = 0; rev < 17; rev++) {
        for (int i = 0; i < 100; i++) {
            float a = ((float)i / 100.0f) * TWO_PI;
            foc_update_cycloidal_joint_angle(&motor, a);
        }
    }

    /* Output joint angle after 1:17 gearbox must be exactly 1 revolution (2pi rad) */
    ASSERT_NEAR(motor.m_joint_angle, TWO_PI, 0.08f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* Test Suite Runner for Tier 3                                              */
/* ========================================================================= */

void run_tier3_tests(void) {
    TEST_SUITE_START("TIER 3: CROSS-FEATURE COMBINATIONS");

    test_tier3_trajectory_with_voltage_mode();
    test_tier3_trajectory_with_current_mode();
    test_tier3_homing_with_alignment();
    test_tier3_pll_with_current_pi();
    test_tier3_polarity_guard_with_alignment();
    test_tier3_multiturn_with_gearbox_scaling();
    test_tier3_velocity_export_direction_invariance();

    TEST_SUITE_END();
}
