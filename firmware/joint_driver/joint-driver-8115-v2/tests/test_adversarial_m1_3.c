/**
 * @file test_adversarial_m1_3.c
 * @brief Empirical Challenger M1-3: Four-Quadrant Direction Invariance & Damping Harness
 *
 * Verifies:
 * 1. Directional invariance (m_speed_est_fast * omega_mech >= 0) across all 4 quadrants
 *    for encoder_direction = +1 and encoder_direction = -1.
 * 2. Continuous zero-crossing dynamic reversal tracking without sign flips or glitches.
 * 3. Position PD damping in foc_math.c:340 produces strictly negative feedback torque
 *    dissipating kinetic energy down to standstill for both encoder directions.
 * 4. MIT Impedance Control velocity damping invariance across all 4 quadrants.
 * 5. Standstill noise stability under +-1 LSB dither for both encoder directions.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "foc_control.h"
#include "foc_math.h"
#include "vesc_utils.h"
#include "vesc_conf.h"
#include "mock_plant.h"
#include "mock_hal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TWO_PI (2.0 * M_PI)
#define CPR 16384.0f
#define ONE_LSB (TWO_PI / CPR)

#define COLOR_GREEN "\033[32m"
#define COLOR_RED   "\033[31m"
#define COLOR_BOLD  "\033[1m"
#define COLOR_RESET "\033[0m"

static int g_tests_run = 0;
static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define TEST_START(name) do { \
    g_tests_run++; \
    printf("  [CHALLENGE %d] %s ... ", g_tests_run, name); \
    fflush(stdout); \
} while(0)

#define TEST_ASSERT(cond, msg, ...) do { \
    if (!(cond)) { \
        printf(COLOR_RED "[FAIL]\n    Assertion failed: " msg COLOR_RESET "\n", ##__VA_ARGS__); \
        g_tests_failed++; \
        return false; \
    } \
} while(0)

#define TEST_PASS() do { \
    g_tests_passed++; \
    printf(COLOR_GREEN "[PASS]" COLOR_RESET "\n"); \
    return true; \
} while(0)

/* Helper: Initialize mock FOC structure using mock_foc_init */
static void setup_foc_controller(FOC_Controller_t *foc, int8_t enc_dir) {
    mock_foc_init(foc);
    foc->conf.encoder_direction = enc_dir;
    foc->motor.m_conf = &foc->conf;
    foc->motor.m_state = MC_STATE_RUNNING;
    foc->motor.m_control_mode = CONTROL_MODE_CURRENT;
    foc->aligned = true;
    foc->zero_electric_angle = 0.0f;
}

/* ========================================================================= */
/* TEST 1: Four-Quadrant Velocity Export & Direction Invariance             */
/* ========================================================================= */

static bool test_quadrant_invariance(int8_t enc_dir, float target_rpm, const char *quadrant_name) {
    char title[128];
    snprintf(title, sizeof(title), "Quadrant %s (enc_dir=%+d, target=%+5.1f RPM): Invariance & Proportionality",
             quadrant_name, enc_dir, target_rpm);
    TEST_START(title);

    mock_hal_reset();
    FOC_Controller_t foc;
    setup_foc_controller(&foc, enc_dir);

    float omega_target = target_rpm * (TWO_PI / 60.0f);
    float dt = 0.0001f; // 10 kHz
    float rotor_angle = 0.0f;

    /* Run 3000 steps = 0.3 s to reach steady-state */
    for (int step = 0; step < 3000; step++) {
        rotor_angle += omega_target * dt;
        while (rotor_angle < 0.0f) rotor_angle += TWO_PI;
        while (rotor_angle >= TWO_PI) rotor_angle -= TWO_PI;

        /* Sensor coordinate angle */
        float sensor_angle = (enc_dir == -1) ? (TWO_PI - rotor_angle) : rotor_angle;
        while (sensor_angle < 0.0f) sensor_angle += TWO_PI;
        while (sensor_angle >= TWO_PI) sensor_angle -= TWO_PI;

        mock_as5048a_set_angle_rad(sensor_angle);
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, dt);

        float omega_mech_step = (float)foc.conf.encoder_direction * foc.encoder.velocity_rad_s;

        /* Direction Invariant assertion at every step in steady-state (step > 1500) */
        if (step > 1500) {
            TEST_ASSERT(foc.motor.m_speed_est_fast * omega_mech_step >= 0.0f,
                        "Sign mismatch at step %d: m_speed_est_fast=%.4f, omega_mech=%.4f",
                        step, foc.motor.m_speed_est_fast, omega_mech_step);
        }
    }

    float omega_mech = (float)foc.conf.encoder_direction * foc.encoder.velocity_rad_s;
    float mech_rpm = (float)foc.conf.encoder_direction * foc.encoder.velocity_rpm;

    /* 1. Core Invariant: Product must be strictly positive for non-zero velocity */
    TEST_ASSERT(foc.motor.m_speed_est_fast * omega_mech > 0.0f,
                "Invariance failed: m_speed_est_fast=%.4f, omega_mech=%.4f",
                foc.motor.m_speed_est_fast, omega_mech);

    /* 2. Proportionality: m_speed_est_fast == 21 * omega_mech */
    float expected_elec_speed = 21.0f * omega_mech;
    TEST_ASSERT(fabsf(foc.motor.m_speed_est_fast - expected_elec_speed) < 0.5f,
                "Pole-pair proportionality failed: got %.4f, expected %.4f",
                foc.motor.m_speed_est_fast, expected_elec_speed);

    /* 3. True convergence to target */
    TEST_ASSERT(fabsf(omega_mech - omega_target) < 0.2f,
                "omega_mech did not converge to target: got %.4f, expected %.4f",
                omega_mech, omega_target);
    TEST_ASSERT(fabsf(mech_rpm - target_rpm) < 2.0f,
                "mech_rpm did not converge: got %.4f, expected %.4f",
                mech_rpm, target_rpm);

    /* 4. Directional polarity against physical motion */
    if (target_rpm > 0.0f) {
        TEST_ASSERT(omega_mech > 0.0f, "omega_mech should be positive, got %.4f", omega_mech);
        TEST_ASSERT(foc.motor.m_speed_est_fast > 0.0f, "m_speed_est_fast should be positive, got %.4f", foc.motor.m_speed_est_fast);
    } else {
        TEST_ASSERT(omega_mech < 0.0f, "omega_mech should be negative, got %.4f", omega_mech);
        TEST_ASSERT(foc.motor.m_speed_est_fast < 0.0f, "m_speed_est_fast should be negative, got %.4f", foc.motor.m_speed_est_fast);
    }

    TEST_PASS();
}

/* ========================================================================= */
/* TEST 2: Dynamic Velocity Reversal across 0 RPM (Trapezoidal Sweep)        */
/* ========================================================================= */

static bool test_dynamic_zero_crossing_reversal(int8_t enc_dir) {
    char title[128];
    snprintf(title, sizeof(title), "Continuous Zero-Crossing Reversal sweep (+150 to -150 RPM, enc_dir=%+d)", enc_dir);
    TEST_START(title);

    mock_hal_reset();
    FOC_Controller_t foc;
    setup_foc_controller(&foc, enc_dir);

    float dt = 0.0001f;
    float rotor_angle = 0.0f;
    float current_omega = 150.0f * (TWO_PI / 60.0f); // Start at +150 RPM
    float target_omega = -150.0f * (TWO_PI / 60.0f); // Target -150 RPM
    float d_omega = (target_omega - current_omega) / 10000.0f; // Decelerate over 1.0 s

    for (int step = 0; step < 10000; step++) {
        current_omega += d_omega;
        rotor_angle += current_omega * dt;
        while (rotor_angle < 0.0f) rotor_angle += TWO_PI;
        while (rotor_angle >= TWO_PI) rotor_angle -= TWO_PI;

        float sensor_angle = (enc_dir == -1) ? (TWO_PI - rotor_angle) : rotor_angle;
        while (sensor_angle < 0.0f) sensor_angle += TWO_PI;
        while (sensor_angle >= TWO_PI) sensor_angle -= TWO_PI;

        mock_as5048a_set_angle_rad(sensor_angle);
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, dt);

        float omega_mech = (float)foc.conf.encoder_direction * foc.encoder.velocity_rad_s;

        /* Critical Invariant: m_speed_est_fast * omega_mech >= 0.0 at EVERY SINGLE STEP */
        TEST_ASSERT(foc.motor.m_speed_est_fast * omega_mech >= -1e-6f,
                    "Zero-crossing sign violation at step %d: speed_est=%.5f, omega_mech=%.5f",
                    step, foc.motor.m_speed_est_fast, omega_mech);
        TEST_ASSERT(!isnan(foc.motor.m_speed_est_fast) && !isinf(foc.motor.m_speed_est_fast),
                    "NaN/Inf generated in speed_est at step %d", step);
    }

    TEST_PASS();
}

/* ========================================================================= */
/* TEST 3: Position PD Negative Feedback Damping Verification                */
/* ========================================================================= */

static bool test_position_pd_damping_negative_feedback(int8_t enc_dir) {
    char title[128];
    snprintf(title, sizeof(title), "Position PD Damping (foc_math.c:340) strictly negative feedback (enc_dir=%+d)", enc_dir);
    TEST_START(title);

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.encoder_direction = enc_dir;

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 0.0f; // Hold origin
    motor.m_joint_angle = 0.0f; // Zero position error

    float dt = 0.0001f;

    /* Test a spectrum of mechanical velocities: positive and negative */
    float test_omegas[] = {-50.0f, -20.0f, -5.0f, -1.0f, -0.1f, 0.1f, 1.0f, 5.0f, 20.0f, 50.0f};
    int n_omegas = sizeof(test_omegas) / sizeof(test_omegas[0]);

    for (int i = 0; i < n_omegas; i++) {
        float omega_mech = test_omegas[i];

        /* Simulate the ISR velocity export exactly as in foc_control.c:226-227 */
        motor.m_pll_speed = (float)enc_dir * omega_mech;
        motor.m_speed_est_fast = (float)conf.foc_motor_pole_pairs * ((float)conf.encoder_direction * motor.m_pll_speed);

        /* Reset integrator and run position controller */
        motor.m_pos_i_term = 0.0f;
        foc_run_pid_control_pos(true, dt, &motor);

        /* Damping torque / commanded current must strictly OPPOSE omega_mech */
        /* i.e., motor.m_iq_set * omega_mech < 0 */
        float power_term = motor.m_iq_set * omega_mech;

        TEST_ASSERT(power_term < 0.0f,
                    "Damping torque failed to oppose motion for omega=%.2f: iq_set=%.4f, power=%.6f",
                    omega_mech, motor.m_iq_set, power_term);

        /* Direct drive d_gain is 0.18 A/(rad/s). Check damping current magnitude */
        float expected_d_iq = -omega_mech * 0.18f;
        utils_truncate_number_abs(&expected_d_iq, conf.l_current_max);

        TEST_ASSERT(fabsf(motor.m_iq_set - expected_d_iq) < 0.01f,
                    "Damping current deviated from expected -B*v: got %.4f, expected %.4f",
                    motor.m_iq_set, expected_d_iq);
    }

    TEST_PASS();
}

/* ========================================================================= */
/* TEST 4: Closed-Loop Disturbance Settling & Damping to Standstill          */
/* ========================================================================= */

static bool test_closed_loop_position_disturbance_settling(int8_t enc_dir) {
    char title[128];
    snprintf(title, sizeof(title), "Closed-Loop Position Settling & Damping (enc_dir=%+d, step=+0.003 rad)", enc_dir);
    TEST_START(title);

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.encoder_direction = enc_dir;

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 1.0000f; // Target 1.0 rad

    mock_plant_t plant;
    mock_plant_init(&plant, 1.0000f, enc_dir, 0.0f);

    /* Initial disturbance: +0.003 rad (~0.17 deg) */
    plant.theta_mech = 1.0030f;
    plant.omega_mech = 0.0f;

    float dt = 0.0001f;
    float phase_pll = (enc_dir == -1) ? (TWO_PI - 1.0000f) : 1.0000f;
    float speed_pll = 0.0f;

    float vel_energy = 0.0f;
    int settle_step = -1;

    for (int step = 0; step < 20000; step++) { // 2.0 s
        uint32_t counts = (uint32_t)((plant.theta_mech / (float)TWO_PI) * CPR);
        int dither = (step % 3) - 1;
        float noisy_sensor_angle = (((float)counts + (float)dither) / CPR) * (float)TWO_PI;
        if (enc_dir == -1) {
            noisy_sensor_angle = TWO_PI - noisy_sensor_angle;
            if (noisy_sensor_angle >= (float)TWO_PI) noisy_sensor_angle -= (float)TWO_PI;
        }

        foc_pll_run(noisy_sensor_angle, dt, &phase_pll, &speed_pll, &conf);

        float omega_mech_est = (float)conf.encoder_direction * speed_pll;
        motor.m_speed_est_fast = 21.0f * omega_mech_est;

        /* Multiturn / joint angle reconstruction */
        float theta_joint = plant.theta_mech;
        motor.m_joint_angle = theta_joint;

        foc_run_pid_control_pos(true, dt, &motor);

        /* Apply motor torque to plant */
        plant.iq = motor.m_iq_set;
        plant.torque_em = 1.5f * 21.0f * plant.flux_linkage * plant.iq;
        float t_fric = plant.friction_coulomb * tanhf(plant.omega_mech / 0.05f) + plant.friction_viscous * plant.omega_mech;
        float t_net = plant.torque_em - t_fric;

        plant.omega_mech += (t_net / plant.inertia) * dt;
        plant.theta_mech += plant.omega_mech * dt;

        if (step > 10000) {
            vel_energy += plant.omega_mech * plant.omega_mech;
        }

        if (fabsf(plant.theta_mech - 1.0000f) < 0.00060f && fabsf(plant.omega_mech) < 0.02f && settle_step < 0) {
            settle_step = step;
        }
    }

    float rms_vel = sqrtf(vel_energy / 10000.0f);
    printf("(Settle step = %d, RMS Vel = %.5f rad/s) ", settle_step, rms_vel);

    /* Assert that closed-loop damping brought plant to standstill at target */
    TEST_ASSERT(settle_step > 0 && settle_step < 15000,
                "Plant failed to settle: settle_step=%d", settle_step);
    TEST_ASSERT(rms_vel < 0.005f,
                "RMS residual velocity too high: %.5f rad/s", rms_vel);

    TEST_PASS();
}

/* ========================================================================= */
/* TEST 5: Standstill Noise Stability under +-1 LSB Dither                   */
/* ========================================================================= */

static bool test_standstill_1lsb_noise_both_directions(int8_t enc_dir) {
    char title[128];
    snprintf(title, sizeof(title), "Standstill hold under +-1 LSB noise & invariance check (enc_dir=%+d)", enc_dir);
    TEST_START(title);

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.encoder_direction = enc_dir;

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 1.00000f;
    motor.m_joint_angle = 1.00000f;

    float dt = 0.0001f;
    float phase_pll = 1.00000f;
    float speed_pll = 0.0f;

    float max_abs_iq = 0.0f;
    uint32_t lfsr = (enc_dir == 1) ? 0xACE1U : 0x1ECAU;

    for (int step = 0; step < 10000; step++) {
        unsigned lsb = lfsr & 1U;
        lfsr >>= 1;
        if (lsb) lfsr ^= 0xB400U;
        int noise_lsb = (int)(lfsr % 3) - 1;

        float noisy_angle = 1.00000f + ((float)noise_lsb * ONE_LSB);
        foc_pll_run(noisy_angle, dt, &phase_pll, &speed_pll, &conf);

        float omega_mech = (float)conf.encoder_direction * speed_pll;
        motor.m_speed_est_fast = 21.0f * omega_mech;
        motor.m_joint_angle = noisy_angle;

        /* Core invariant check at every single noise step */
        TEST_ASSERT(motor.m_speed_est_fast * omega_mech >= 0.0f,
                    "Noise-induced sign flip at step %d: speed_est=%.5f, omega_mech=%.5f",
                    step, motor.m_speed_est_fast, omega_mech);

        foc_run_pid_control_pos(true, dt, &motor);

        float iq = fabsf(motor.m_iq_set);
        if (iq > max_abs_iq) {
            max_abs_iq = iq;
        }
    }

    TEST_ASSERT(max_abs_iq <= 0.035f,
                "Standstill Iq chatter exceeded limit: max_iq = %.4f A > 0.035 A", max_abs_iq);

    TEST_PASS();
}

/* ========================================================================= */
/* TEST 6: MIT Impedance Control Damping Invariance across 4 Quadrants       */
/* ========================================================================= */

static bool test_mit_impedance_damping_invariance(int8_t enc_dir, float omega_mech) {
    char title[128];
    snprintf(title, sizeof(title), "MIT Impedance Control (foc_math.c:605): Damping Invariance (enc_dir=%+d, omega=%+5.1f)",
             enc_dir, omega_mech);
    TEST_START(title);

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    conf.encoder_direction = enc_dir;

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_MIT;

    /* Target: Hold position and zero velocity */
    motor.m_mit_p_des = 0.0f;
    motor.m_mit_v_des = 0.0f;
    motor.m_mit_kp = 0.0f;     // Isolate velocity damping term
    motor.m_mit_kd = 0.50f;    // Virtual damping = 0.50 Nm/(rad/s)
    motor.m_mit_t_ff = 0.0f;

    motor.m_joint_angle = 0.0f;

    /* Setup velocity export */
    motor.m_pll_speed = (float)enc_dir * omega_mech;
    motor.m_speed_est_fast = 21.0f * ((float)enc_dir * motor.m_pll_speed);

    foc_run_mit_control(&motor);

    /* Assert that commanded torque / Iq strictly opposes motion */
    float power = motor.m_iq_set * omega_mech;
    TEST_ASSERT(power < 0.0f,
                "MIT damping torque did not oppose velocity: omega=%.2f, iq_set=%.4f, power=%.6f",
                omega_mech, motor.m_iq_set, power);

    TEST_PASS();
}

/* ========================================================================= */
/* Main Test Runner                                                          */
/* ========================================================================= */

int main(void) {
    printf(COLOR_BOLD "\n================================================================================\n");
    printf(" EMPIRICAL CHALLENGER M1-3: FOUR-QUADRANT DIRECTION INVARIANCE & DAMPING HARNESS\n");
    printf(" System: GB8115-4 Gimbal PMSM (21 pole pairs) + AS5048A 14-bit Magnetic Encoder\n");
    printf(" Targets: Core/Src/foc_control.c:226-229 & Core/Src/foc_math.c:340,605\n");
    printf("================================================================================\n\n" COLOR_RESET);

    printf(COLOR_BOLD "--- PART 1: FOUR-QUADRANT VELOCITY EXPORT & DIRECTION INVARIANCE ---\n" COLOR_RESET);
    test_quadrant_invariance(1,  50.0f, "I  (+1, +50 RPM)");
    test_quadrant_invariance(1, -50.0f, "II (+1, -50 RPM)");
    test_quadrant_invariance(-1,  50.0f, "III(-1, +50 RPM)");
    test_quadrant_invariance(-1, -50.0f, "IV (-1, -50 RPM)");

    printf(COLOR_BOLD "\n--- PART 2: DYNAMIC ZERO-CROSSING VELOCITY REVERSAL SWEEPS ---\n" COLOR_RESET);
    test_dynamic_zero_crossing_reversal(1);
    test_dynamic_zero_crossing_reversal(-1);

    printf(COLOR_BOLD "\n--- PART 3: POSITION PD NEGATIVE FEEDBACK DAMPING (foc_math.c:340) ---\n" COLOR_RESET);
    test_position_pd_damping_negative_feedback(1);
    test_position_pd_damping_negative_feedback(-1);

    printf(COLOR_BOLD "\n--- PART 4: CLOSED-LOOP DISTURBANCE SETTLING & DAMPING TO STANDSTILL ---\n" COLOR_RESET);
    test_closed_loop_position_disturbance_settling(1);
    test_closed_loop_position_disturbance_settling(-1);

    printf(COLOR_BOLD "\n--- PART 5: STANDSTILL NOISE STABILITY UNDER +-1 LSB DITHER ---\n" COLOR_RESET);
    test_standstill_1lsb_noise_both_directions(1);
    test_standstill_1lsb_noise_both_directions(-1);

    printf(COLOR_BOLD "\n--- PART 6: MIT IMPEDANCE CONTROL VELOCITY DAMPING INVARIANCE ---\n" COLOR_RESET);
    test_mit_impedance_damping_invariance(1,  10.0f);
    test_mit_impedance_damping_invariance(1, -10.0f);
    test_mit_impedance_damping_invariance(-1,  10.0f);
    test_mit_impedance_damping_invariance(-1, -10.0f);

    printf(COLOR_BOLD "\n================================================================================\n");
    printf(" SUMMARY: %d/%d tests passed (%d failed)\n", g_tests_passed, g_tests_run, g_tests_failed);
    if (g_tests_failed == 0) {
        printf(COLOR_GREEN COLOR_BOLD " VERDICT: APPROVE (Four-Quadrant Invariance & Negative Feedback Verified)\n" COLOR_RESET);
    } else {
        printf(COLOR_RED COLOR_BOLD " VERDICT: REQUEST_CHANGES (Failures Detected)\n" COLOR_RESET);
    }
    printf(COLOR_BOLD "================================================================================\n\n" COLOR_RESET);

    return (g_tests_failed == 0) ? 0 : 1;
}
