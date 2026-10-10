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
/* TIER 4: REAL-WORLD APPLICATION SCENARIOS                                  */
/* ========================================================================= */

/**
 * Scenario 1: SPEED 50 Steady-State Test
 * - Commanded with SPEED 50 (50 RPM)
 * - Settles within <= 500 ms
 * - Steady-state error |e_rpm| <= 1.5 RPM
 * - No stalling or magnetic locking
 */
static void test_scenario_1_speed_50_steady_state(void) {
    TEST_CASE_START("Scenario 1: SPEED 50 steady-state test (settling <= 500ms, |e_rpm| <= 1.5 RPM)");

    mock_hal_reset();
    mock_plant_t plant;
    mock_plant_init(&plant, 0.0f, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_SPEED;
    foc.motor.m_speed_command_rpm = 50.0f * (float)foc.conf.foc_motor_pole_pairs; // 50 mech RPM = 1050 ERPM

    float dt = 0.0001f; // 10 kHz FOC loop
    float settling_time_s = -1.0f;
    float final_rpm = 0.0f;
    float target_rpm = 50.0f;

    /* Simulate 800ms (8000 steps) */
    for (int step = 0; step < 8000; step++) {
        float t = (float)step * dt;

        /* Slow speed loop @ 1 kHz */
        if (step % 10 == 0) {
            foc_run_pid_control_speed(true, 0.001f, &foc.motor);
        }

        mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
        FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
        mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);

        float current_rpm = plant.omega_mech * (60.0f / TWO_PI);
        if (fabsf(current_rpm - target_rpm) <= 1.5f && settling_time_s < 0.0f && t > 0.1f) {
            settling_time_s = t;
        }

        if (step >= 7000) {
            final_rpm = current_rpm;
        }
    }

    /* 1. Settling time within <= 500ms */
    ASSERT_TRUE(settling_time_s > 0.0f);
    ASSERT_LE(settling_time_s, 0.50f);

    /* 2. Steady-state error <= 1.5 RPM */
    float steady_state_error = fabsf(final_rpm - target_rpm);
    ASSERT_LE(steady_state_error, 1.5f);

    /* 3. No fault occurred and no magnetic locking */
    ASSERT_EQ(foc.fault, MC_FAULT_NONE);
    ASSERT_TRUE(plant.omega_mech > 4.5f); // Running steadily at ~5.2 rad/s

    TEST_CASE_END();
}

/**
 * Scenario 2: POS 90 Step Transition
 * - Commanded with 90.0 deg position step (POS 90)
 * - Trajectory transition without overshoot (M_p <= 2%)
 * - Settles with steady-state error |e_pos| <= 0.1 deg mechanical
 */
static void test_scenario_2_pos_90_step_transition(void) {
    TEST_CASE_START("Scenario 2: POS 90 step transition (overshoot <= 2%, |e_pos| <= 0.1 deg)");

    mock_hal_reset();
    mock_plant_t plant;
    mock_plant_init(&plant, 0.0f, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;

    float target_rad = 90.0f * (float)(M_PI / 180.0); // 1.570796 rad
    foc_start_trajectory(&foc.motor, target_rad, 1.0f, 3.5f);

    float dt = 0.0001f; // 10 kHz FOC loop
    float max_angle = 0.0f;

    /* Simulate 1.6 seconds (16000 steps) */
    for (int step = 0; step < 16000; step++) {
        if (step % 10 == 0) {
            foc_run_pid_control_pos(true, 0.001f, &foc.motor);
        }

        mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
        FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
        mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);

        if (plant.theta_mech > max_angle) {
            max_angle = plant.theta_mech;
        }
    }

    /* 1. Overshoot Mp <= 2% */
    /* Target = 1.570796 rad -> 2% overshoot limit = 1.6022 rad (91.8 deg) */
    float max_overshoot_rad = target_rad * 1.020f;
    ASSERT_LE(max_angle, max_overshoot_rad);

    /* 2. Steady-state error <= 0.1 deg mechanical (0.001745 rad) */
    float pos_error_rad = fabsf(plant.theta_mech - target_rad);
    float pos_error_deg = pos_error_rad * (float)(180.0 / M_PI);
    ASSERT_LE(pos_error_deg, 0.10f);

    TEST_CASE_END();
}

/**
 * Scenario 3: Standstill Hold Chattering Suppression
 * - Holding target position under zero external load
 * - Peak-to-peak chattering U_q <= 0.2 V or I_q <= 0.05 A
 * - Acoustic hum/whine completely eliminated
 */
static void test_scenario_3_standstill_hold_chattering(void) {
    TEST_CASE_START("Scenario 3: Standstill hold chattering suppression (Uq <= 0.2V, Iq <= 0.05A)");

    mock_hal_reset();
    mock_plant_t plant;
    float hold_angle = 1.047198f; // 60 deg
    mock_plant_init(&plant, hold_angle, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;
    foc.motor.m_joint_angle = hold_angle;
    foc.motor.m_pos_pid_set = hold_angle;

    float dt = 0.0001f;
    float max_uq = -100.0f;
    float min_uq =  100.0f;
    float max_iq = -100.0f;
    float min_iq =  100.0f;

    /* Monitor over 2000 ISR cycles (200ms) */
    for (int step = 0; step < 2000; step++) {
        if (step % 10 == 0) {
            foc_run_pid_control_pos(true, 0.001f, &foc.motor);
        }

        mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
        FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
        mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);

        if (step >= 500) {
            float uq = foc.motor.m_motor_state.vq;
            float iq = foc.motor.m_iq_set;

            if (uq > max_uq) max_uq = uq;
            if (uq < min_uq) min_uq = uq;
            if (iq > max_iq) max_iq = iq;
            if (iq < min_iq) min_iq = iq;
        }
    }

    float ptp_uq = max_uq - min_uq;
    float ptp_iq = max_iq - min_iq;

    /* Verify peak-to-peak chattering is suppressed */
    ASSERT_LE(ptp_uq, 0.20f);
    ASSERT_LE(ptp_iq, 0.05f);

    TEST_CASE_END();
}

/**
 * Scenario 4: Alignment Repeatability Across 5 Consecutive Runs
 * - 5 consecutive calibration runs from random initial rotor positions
 * - Zero electrical angle theta_e,0 standard deviation sigma <= 2.0 deg elec
 */
static void test_scenario_4_alignment_repeatability(void) {
    TEST_CASE_START("Scenario 4: Alignment repeatability across 5 consecutive runs (sigma <= 2.0 deg elec)");

    mock_hal_reset();
    float recorded_offsets[5];
    float initial_positions[5] = { 0.45f, 1.62f, 2.91f, 4.18f, 5.82f };

    float true_system_zero = 0.785398f; // True zero electrical angle

    for (int run = 0; run < 5; run++) {
        mock_plant_t plant;
        mock_plant_init(&plant, initial_positions[run], -1, true_system_zero);

        /* Apply 3-phase alignment lock vector (Vd = 2.5V lock + 50Hz dither for 150ms then DC settle) */
        float dt = 0.0001f;
        for (int step = 0; step < 4000; step++) {
            float t = (float)step * dt;
            float valpha = 2.5f;
            float vbeta  = (step < 1500) ? 0.5f * sinf(2.0f * (float)M_PI * 50.0f * t) : 0.0f;

            float da = 0.5f + (valpha / 36.0f) * 0.5f;
            float db = 0.5f + ((-0.5f * valpha + (float)sqrt(3)/2.0f * vbeta) / 36.0f) * 0.5f;
            float dc = 0.5f + ((-0.5f * valpha - (float)sqrt(3)/2.0f * vbeta) / 36.0f) * 0.5f;
            mock_plant_step(&plant, da, db, dc, dt);
        }

        /* Read mechanical angle */
        float enc_rad = mock_plant_get_encoder_rad(&plant);
        float elec_offset = (float)(-1 * 21) * enc_rad;
        utils_norm_angle_rad(&elec_offset);
        recorded_offsets[run] = elec_offset;
    }

    /* Calculate mean and circular standard deviation */
    float mean = 0.0f;
    for (int i = 0; i < 5; i++) mean += recorded_offsets[i];
    mean /= 5.0f;

    float sum_sq = 0.0f;
    for (int i = 0; i < 5; i++) {
        float diff = recorded_offsets[i] - mean;
        if (diff > (float)M_PI) diff -= TWO_PI;
        if (diff < -(float)M_PI) diff += TWO_PI;
        sum_sq += diff * diff;
    }
    float std_dev_rad = sqrtf(sum_sq / 4.0f);
    float std_dev_deg = std_dev_rad * (float)(180.0 / M_PI);

    ASSERT_LE(std_dev_deg, 2.0f);

    TEST_CASE_END();
}

/**
 * Scenario 5: Rapid Multi-Reversal Motion
 * - Rapid alternating position steps (+60 deg -> -60 deg -> +60 deg -> 0 deg)
 * - Trajectory bounds acceleration limits
 * - No current limit saturation trip or loss of sync
 */
static void test_scenario_5_rapid_multi_reversal(void) {
    TEST_CASE_START("Scenario 5: Rapid multi-reversal motion under trajectory acceleration limits");

    mock_hal_reset();
    mock_plant_t plant;
    mock_plant_init(&plant, 0.0f, -1, 0.0f);

    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;

    float waypoints[4] = { 1.047198f, -1.047198f, 1.047198f, 0.0f };
    float dt = 0.0001f;

    for (int wp = 0; wp < 4; wp++) {
        foc_start_trajectory(&foc.motor, waypoints[wp], 0.6f, 4.0f);

        /* Simulate 1300ms for each segment to allow reversal settling */
        for (int step = 0; step < 13000; step++) {
            if (step % 10 == 0) {
                foc_run_pid_control_pos(true, 0.001f, &foc.motor);
            }

            mock_as5048a_set_angle_rad(mock_plant_get_encoder_rad(&plant));
            FOC_Control_Current_ISR(&foc, plant.ia, plant.ib, 36.0f, 25.0f, dt);
            mock_plant_step(&plant, foc.duty_a, foc.duty_b, foc.duty_c, dt);

            /* Assert current never exceeds safety limit */
            ASSERT_LE(fabsf(plant.iq), foc.conf.l_current_max + 0.1f);
            ASSERT_EQ(foc.fault, MC_FAULT_NONE);
        }

        /* Check that waypoint was reached within 0.05 rad (circular metric modulo 2pi) */
        float expected_angle = (waypoints[wp] < 0.0f ? waypoints[wp] + TWO_PI : waypoints[wp]);
        float angle_diff = fabsf(plant.theta_mech - expected_angle);
        if (angle_diff > (float)M_PI) {
            angle_diff = TWO_PI - angle_diff;
        }
        ASSERT_LE(angle_diff, 0.05f);
    }

    TEST_CASE_END();
}

/* ========================================================================= */
/* Test Suite Runner for Tier 4                                              */
/* ========================================================================= */

void run_tier4_tests(void) {
    TEST_SUITE_START("TIER 4: REAL-WORLD APPLICATION SCENARIOS");

    test_scenario_1_speed_50_steady_state();
    test_scenario_2_pos_90_step_transition();
    test_scenario_3_standstill_hold_chattering();
    test_scenario_4_alignment_repeatability();
    test_scenario_5_rapid_multi_reversal();

    TEST_SUITE_END();
}
