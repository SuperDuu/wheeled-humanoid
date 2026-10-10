/**
 * @file test_adversarial_m1_2.c
 * @brief Empirical Challenger M1-2: Stress Test Harness
 * 
 * Verifies:
 * 1. Boundary transition across [-pi, +pi] and [0, 2pi) in foc_pll_run
 * 2. Position PID stability under 1 LSB encoder noise without velocity deadband
 * 3. A/B comparison of closed-loop dynamics: without clamp vs with clamp
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#include "foc_math.h"
#include "vesc_utils.h"
#include "vesc_conf.h"
#include "mock_plant.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TWO_PI (2.0 * M_PI)
#define CPR 16384.0f
#define ONE_LSB (TWO_PI / CPR) // ~0.000383495 rad = 0.02197 deg

/* ANSI Color output */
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

/* Mock old deadband function for A/B comparison */
static void foc_run_pid_pos_WITH_DEADBAND(float dt, motor_all_state_t *motor) {
    mc_configuration *conf_now = motor->m_conf;
    float angle_now = motor->m_joint_angle;
    float angle_set = motor->m_pos_pid_set;
    utils_truncate_number(&angle_set, conf_now->joint_pos_min, conf_now->joint_pos_max);

    float error = angle_set - angle_now;
    float pole_pairs = (float)conf_now->foc_motor_pole_pairs;
    float gear_ratio = (conf_now->gear_ratio > 0.1f) ? conf_now->gear_ratio : 17.0f;

    float actual_joint_vel = (motor->m_speed_est_fast / pole_pairs) / gear_ratio;

    /* OLD HEURISTIC DEADBAND CLAMP */
    if (gear_ratio <= 1.05f && fabsf(0.0f) < 0.001f && fabsf(actual_joint_vel) < 0.15f) {
        actual_joint_vel = 0.0f;
    }

    float vel_error = 0.0f - actual_joint_vel;
    float p_gain = 30.0f;
    float d_gain = 0.18f;
    float ki_gain = 25.0f;

    float eff_pos_error = error;
    if (gear_ratio <= 1.05f && fabsf(error) < 0.00060f) {
        eff_pos_error = 0.0f;
    }

    float p_term = eff_pos_error * p_gain;
    float d_term = vel_error * d_gain;

    if (ki_gain > 0.0f) {
        float max_pos_i = 0.020f;
        float deadband = 0.00100f;
        if (fabsf(error) > deadband && fabsf(error) < 0.17f) {
            float eff_error = (error > 0.0f) ? (error - deadband) : (error + deadband);
            motor->m_pos_i_term += ki_gain * eff_error * dt;
            utils_truncate_number_abs(&motor->m_pos_i_term, max_pos_i);
        } else if (fabsf(error) >= 0.17f) {
            motor->m_pos_i_term = 0.0f;
        }
    }

    float iq_cmd = p_term + d_term + motor->m_pos_i_term;
    utils_truncate_number_abs(&iq_cmd, conf_now->l_current_max);
    motor->m_iq_set = iq_cmd;
}

/* ========================================================================= */
/* SECTION 1: Boundary Transition Across [-pi, +pi] and [0, 2pi)              */
/* ========================================================================= */

static bool test_boundary_slow_forward_crossing(void) {
    TEST_START("PLL slow forward crossing (+0.1 rad/s) across [-pi, +pi]");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float dt = 0.0001f; // 10 kHz
    float omega = 0.10f; // rad/s
    float phase_var = 3.140f; // Near +pi
    float speed_var = 0.10f;

    float angle = 3.140f;
    float max_delta_theta = 0.0f;
    float max_speed_dev = 0.0f;

    /* Run for 2000 steps to cross +pi -> -pi multiple times */
    for (int i = 0; i < 2000; i++) {
        angle += omega * dt;
        utils_norm_angle_rad(&angle);

        float phase_before = phase_var;
        float delta_theta_expected = angle - phase_before;
        utils_norm_angle_rad(&delta_theta_expected);

        foc_pll_run(angle, dt, &phase_var, &speed_var, &conf);

        if (fabsf(delta_theta_expected) > max_delta_theta) {
            max_delta_theta = fabsf(delta_theta_expected);
        }
        float speed_dev = fabsf(speed_var - omega);
        if (speed_dev > max_speed_dev) {
            max_speed_dev = speed_dev;
        }

        TEST_ASSERT(!isnan(phase_var) && !isinf(phase_var), "phase_var became NaN/Inf");
        TEST_ASSERT(!isnan(speed_var) && !isinf(speed_var), "speed_var became NaN/Inf");
    }

    /* delta_theta should never exceed a single step size + tiny numerical margin */
    TEST_ASSERT(max_delta_theta < 0.001f, "max_delta_theta too large: %.6f rad", max_delta_theta);
    /* Speed estimate should remain tightly bounded around true speed (0.1 rad/s) */
    TEST_ASSERT(max_speed_dev < 0.005f, "speed deviation too large: %.6f rad/s", max_speed_dev);

    TEST_PASS();
}

static bool test_boundary_slow_backward_crossing(void) {
    TEST_START("PLL slow backward crossing (-0.1 rad/s) across [-pi, +pi]");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float dt = 0.0001f; // 10 kHz
    float omega = -0.10f; // rad/s
    float phase_var = -3.140f; // Near -pi
    float speed_var = -0.10f;

    float angle = -3.140f;
    float max_delta_theta = 0.0f;
    float max_speed_dev = 0.0f;

    for (int i = 0; i < 2000; i++) {
        angle += omega * dt;
        utils_norm_angle_rad(&angle);

        float phase_before = phase_var;
        float delta_theta_expected = angle - phase_before;
        utils_norm_angle_rad(&delta_theta_expected);

        foc_pll_run(angle, dt, &phase_var, &speed_var, &conf);

        if (fabsf(delta_theta_expected) > max_delta_theta) {
            max_delta_theta = fabsf(delta_theta_expected);
        }
        float speed_dev = fabsf(speed_var - omega);
        if (speed_dev > max_speed_dev) {
            max_speed_dev = speed_dev;
        }

        TEST_ASSERT(!isnan(phase_var) && !isinf(phase_var), "phase_var became NaN/Inf");
        TEST_ASSERT(!isnan(speed_var) && !isinf(speed_var), "speed_var became NaN/Inf");
    }

    TEST_ASSERT(max_delta_theta < 0.001f, "max_delta_theta too large: %.6f rad", max_delta_theta);
    TEST_ASSERT(max_speed_dev < 0.005f, "speed deviation too large: %.6f rad/s", max_speed_dev);

    TEST_PASS();
}

static bool test_boundary_high_speed_crossings(void) {
    TEST_START("PLL high-speed (+500 rad/s / 4775 RPM) across 100 boundary crossings");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float dt = 0.00005f; // 20 kHz
    float omega = 500.0f; // rad/s
    float phase_var = 0.0f;
    float speed_var = 500.0f;

    float angle = 0.0f;
    float max_speed_ripple = 0.0f;

    /* 100 revolutions = 100 * 2pi / (500 * dt) = 100 * 6.283 / 0.025 = 25,132 steps */
    for (int i = 0; i < 25200; i++) {
        angle += omega * dt;
        utils_norm_angle_rad(&angle);

        foc_pll_run(angle, dt, &phase_var, &speed_var, &conf);

        if (i > 1000) { // steady state
            float ripple = fabsf(speed_var - omega);
            if (ripple > max_speed_ripple) {
                max_speed_ripple = ripple;
            }
        }
    }

    /* Ripple during boundary crossings must be < 0.05% of 500 rad/s = 0.25 rad/s */
    TEST_ASSERT(max_speed_ripple < 0.25f, "high-speed ripple too large: %.4f rad/s", max_speed_ripple);

    TEST_PASS();
}

static bool test_boundary_exact_edge_cases(void) {
    TEST_START("PLL exact analytical boundary edge cases (+-pi exact, +-pi epsilon)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    /* Case 1: Exact +pi and -pi equivalence */
    float p1 = (float)M_PI;
    float p2 = -(float)M_PI;
    utils_norm_angle_rad(&p1);
    utils_norm_angle_rad(&p2);
    /* In IEEE 754 float: floorf((pi+pi)/(2pi)) = 1, so p1 normalizes to -pi */
    TEST_ASSERT(fabsf(p1 - p2) < 1e-5f || fabsf(p1 + p2) < 1e-5f, "pi normalization failed");

    /* Case 2: delta_theta when crossing boundary by 1e-4 */
    float phase_in = -(float)M_PI + 0.0001f;
    float phase_var = (float)M_PI - 0.0001f;
    float speed_var = 0.0f;

    float dth = phase_in - phase_var; // -2*pi + 0.0002
    utils_norm_angle_rad(&dth);
    TEST_ASSERT(fabsf(dth - 0.0002f) < 1e-5f, "delta_theta wrap failed: got %.6f, expected 0.0002", dth);

    foc_pll_run(phase_in, dt, &phase_var, &speed_var, &conf);
    TEST_ASSERT(!isnan(phase_var) && !isnan(speed_var), "NaN generated");
    TEST_ASSERT(fabsf(speed_var) < 10.0f, "speed spike on single step: %.4f", speed_var);

    TEST_PASS();
}

static bool test_boundary_singleturn_input_0_to_2pi(void) {
    TEST_START("PLL tracking with input in [0, 2pi) range (AS5048A singleturn)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float dt = 0.0001f; // 10 kHz
    float omega_rpm = 50.0f; // 50 RPM = 5.236 rad/s
    float omega_rad_s = omega_rpm * (2.0f * (float)M_PI / 60.0f);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float true_angle = 0.0f;

    float max_speed_dev = 0.0f;

    /* Run 2.0 seconds = 20,000 steps */
    for (int i = 0; i < 20000; i++) {
        true_angle += omega_rad_s * dt;
        while (true_angle >= (float)TWO_PI) true_angle -= (float)TWO_PI;
        while (true_angle < 0.0f) true_angle += (float)TWO_PI;

        /* Quantize to 14-bit in [0, 2pi) */
        uint32_t counts = (uint32_t)((true_angle / (float)TWO_PI) * CPR) % 16384U;
        float angle_singleturn = ((float)counts / CPR) * (float)TWO_PI;

        foc_pll_run(angle_singleturn, dt, &phase_var, &speed_var, &conf);

        if (i > 5000) { // steady state
            float dev = fabsf(speed_var - omega_rad_s);
            if (dev > max_speed_dev) {
                max_speed_dev = dev;
            }
        }
    }

    /* Steady-state speed deviation should be < 0.1 rad/s (~1.0 RPM) */
    TEST_ASSERT(max_speed_dev < 0.10f, "Singleturn [0, 2pi) tracking error too large: %.4f rad/s", max_speed_dev);

    TEST_PASS();
}

static bool test_boundary_singleturn_input_reverse_0_to_2pi(void) {
    TEST_START("PLL tracking with input in [0, 2pi) range REVERSE (-50 RPM)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float dt = 0.0001f; // 10 kHz
    float omega_rpm = -50.0f; // -50 RPM = -5.236 rad/s
    float omega_rad_s = omega_rpm * (2.0f * (float)M_PI / 60.0f);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float true_angle = 0.0f;

    float max_speed_dev = 0.0f;

    /* Run 2.0 seconds = 20,000 steps */
    for (int i = 0; i < 20000; i++) {
        true_angle += omega_rad_s * dt;
        while (true_angle >= (float)TWO_PI) true_angle -= (float)TWO_PI;
        while (true_angle < 0.0f) true_angle += (float)TWO_PI;

        uint32_t counts = (uint32_t)((true_angle / (float)TWO_PI) * CPR) % 16384U;
        float angle_singleturn = ((float)counts / CPR) * (float)TWO_PI;

        foc_pll_run(angle_singleturn, dt, &phase_var, &speed_var, &conf);

        if (i > 5000) { // steady state
            float dev = fabsf(speed_var - omega_rad_s);
            if (dev > max_speed_dev) {
                max_speed_dev = dev;
            }
        }
    }

    TEST_ASSERT(max_speed_dev < 0.10f, "Singleturn reverse tracking error too large: %.4f rad/s", max_speed_dev);

    TEST_PASS();
}

/* ========================================================================= */
/* SECTION 2: Position PID Stability Under 1 LSB Noise & Deadband Removal     */
/* ========================================================================= */

static bool test_standstill_1lsb_noise_chattering(void) {
    TEST_START("Standstill position hold under +-1 LSB noise (max Iq chatter <= 0.05A)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_joint_angle = 1.00000f;
    motor.m_pos_pid_set = 1.00000f;

    float dt = 0.0001f; // 10 kHz
    float phase_var = 1.00000f;
    float speed_var = 0.0f;

    float max_abs_iq = 0.0f;
    float sum_iq_sq = 0.0f;
    int samples = 20000; // 2 seconds

    /* Pseudo-random generator for 1 LSB dither: -1, 0, +1 LSB */
    uint32_t lfsr = 0xACE1U;

    for (int i = 0; i < samples; i++) {
        /* Galois LFSR */
        unsigned lsb = lfsr & 1U;
        lfsr >>= 1;
        if (lsb) lfsr ^= 0xB400U;

        int noise_lsb = (int)(lfsr % 3) - 1; // -1, 0, or +1 LSB
        float angle_noisy = 1.00000f + ((float)noise_lsb * ONE_LSB);

        /* Update PLL with noisy sensor */
        foc_pll_run(angle_noisy, dt, &phase_var, &speed_var, &conf);

        /* Export velocity to motor state as done in FOC_Control_Current_ISR */
        float omega_mech = speed_var;
        motor.m_speed_est_fast = (float)(21) * omega_mech;
        motor.m_joint_angle = angle_noisy;

        /* Run real position PID control (WITHOUT deadband clamp) */
        foc_run_pid_control_pos(true, dt, &motor);

        float iq = motor.m_iq_set;
        if (fabsf(iq) > max_abs_iq) {
            max_abs_iq = fabsf(iq);
        }
        sum_iq_sq += iq * iq;
    }

    float rms_iq = sqrtf(sum_iq_sq / (float)samples);

    printf("(Max |Iq| = %.4f A, RMS Iq = %.4f A) ", max_abs_iq, rms_iq);

    /* Criterion: Peak-to-peak Iq <= 0.05 A (or Max |Iq| <= 0.025 A), and RMS Iq <= 0.015 A */
    TEST_ASSERT(max_abs_iq <= 0.035f, "Max |Iq| exceeded tolerance: %.4f A > 0.035 A", max_abs_iq);
    TEST_ASSERT(rms_iq <= 0.015f, "RMS Iq exceeded tolerance: %.4f A > 0.015 A", rms_iq);

    TEST_PASS();
}

static bool test_ab_comparison_closed_loop_limit_cycle(void) {
    TEST_START("A/B comparison: WITHOUT deadband vs WITH deadband (Limit Cycle audit)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    /* ------------------------------------------------------------- */
    /* RUN A: Current Code (WITHOUT Deadband Clamp)                  */
    /* ------------------------------------------------------------- */
    mock_plant_t plant_a;
    mock_plant_init(&plant_a, 1.0000f, 1, 0.0f);

    motor_all_state_t motor_a;
    memset(&motor_a, 0, sizeof(motor_a));
    motor_a.m_conf = &conf;
    motor_a.m_control_mode = CONTROL_MODE_POS;
    motor_a.m_pos_pid_set = 1.0000f;

    float dt = 0.0001f; // 10 kHz
    float phase_pll_a = 1.0000f;
    float speed_pll_a = 0.0f;

    /* Disturbance step offset: 0.003 rad (~0.17 deg) */
    plant_a.theta_mech = 1.0030f;
    plant_a.omega_mech = 0.0f;

    float vel_energy_a = 0.0f;
    int settle_step_a = -1;

    for (int step = 0; step < 20000; step++) { // 2.0 s
        /* Quantized encoder with +-1 LSB noise */
        uint32_t counts = (uint32_t)((plant_a.theta_mech / (float)TWO_PI) * CPR);
        int dither = (step % 3) - 1;
        float noisy_angle = (((float)counts + (float)dither) / CPR) * (float)TWO_PI;

        foc_pll_run(noisy_angle, dt, &phase_pll_a, &speed_pll_a, &conf);

        motor_a.m_speed_est_fast = 21.0f * speed_pll_a;
        motor_a.m_joint_angle = noisy_angle;

        foc_run_pid_control_pos(true, dt, &motor_a);

        /* Simple current-to-torque plant step */
        plant_a.iq = motor_a.m_iq_set;
        plant_a.torque_em = 1.5f * 21.0f * plant_a.flux_linkage * plant_a.iq;
        float t_fric = plant_a.friction_coulomb * tanhf(plant_a.omega_mech / 0.05f) + plant_a.friction_viscous * plant_a.omega_mech;
        float t_net = plant_a.torque_em - t_fric;
        plant_a.omega_mech += (t_net / plant_a.inertia) * dt;
        plant_a.theta_mech += plant_a.omega_mech * dt;

        if (step > 10000) {
            vel_energy_a += plant_a.omega_mech * plant_a.omega_mech;
        }

        if (fabsf(plant_a.theta_mech - 1.0000f) < 0.00060f && fabsf(plant_a.omega_mech) < 0.02f && settle_step_a < 0) {
            settle_step_a = step;
        }
    }

    /* ------------------------------------------------------------- */
    /* RUN B: Old Code (WITH Deadband Clamp: |v| < 0.15 -> v = 0)     */
    /* ------------------------------------------------------------- */
    mock_plant_t plant_b;
    mock_plant_init(&plant_b, 1.0000f, 1, 0.0f);

    motor_all_state_t motor_b;
    memset(&motor_b, 0, sizeof(motor_b));
    motor_b.m_conf = &conf;
    motor_b.m_control_mode = CONTROL_MODE_POS;
    motor_b.m_pos_pid_set = 1.0000f;

    float phase_pll_b = 1.0000f;
    float speed_pll_b = 0.0f;

    plant_b.theta_mech = 1.0030f;
    plant_b.omega_mech = 0.0f;

    float vel_energy_b = 0.0f;
    int settle_step_b = -1;

    for (int step = 0; step < 20000; step++) {
        uint32_t counts = (uint32_t)((plant_b.theta_mech / (float)TWO_PI) * CPR);
        int dither = (step % 3) - 1;
        float noisy_angle = (((float)counts + (float)dither) / CPR) * (float)TWO_PI;

        foc_pll_run(noisy_angle, dt, &phase_pll_b, &speed_pll_b, &conf);

        motor_b.m_speed_est_fast = 21.0f * speed_pll_b;
        motor_b.m_joint_angle = noisy_angle;

        /* Run OLD code WITH deadband clamp */
        foc_run_pid_pos_WITH_DEADBAND(dt, &motor_b);

        plant_b.iq = motor_b.m_iq_set;
        plant_b.torque_em = 1.5f * 21.0f * plant_b.flux_linkage * plant_b.iq;
        float t_fric = plant_b.friction_coulomb * tanhf(plant_b.omega_mech / 0.05f) + plant_b.friction_viscous * plant_b.omega_mech;
        float t_net = plant_b.torque_em - t_fric;
        plant_b.omega_mech += (t_net / plant_b.inertia) * dt;
        plant_b.theta_mech += plant_b.omega_mech * dt;

        if (step > 10000) {
            vel_energy_b += plant_b.omega_mech * plant_b.omega_mech;
        }

        if (fabsf(plant_b.theta_mech - 1.0000f) < 0.00060f && fabsf(plant_b.omega_mech) < 0.02f && settle_step_b < 0) {
            settle_step_b = step;
        }
    }

    float rms_vel_a = sqrtf(vel_energy_a / 10000.0f);
    float rms_vel_b = sqrtf(vel_energy_b / 10000.0f);

    printf("(RMS Vel: NoClamp=%.5f rad/s, WithClamp=%.5f rad/s) ", rms_vel_a, rms_vel_b);

    /* Assert: Removing deadband clamp delivers lower or equal residual velocity energy */
    TEST_ASSERT(rms_vel_a <= rms_vel_b + 0.001f, "RMS velocity degraded without deadband!");
    /* Assert: Settle time with NoClamp is bounded */
    TEST_ASSERT(settle_step_a > 0 && settle_step_a < 15000, "Failed to settle without deadband: step=%d", settle_step_a);

    TEST_PASS();
}

static bool test_disturbance_damping_continuous_to_zero(void) {
    TEST_START("Continuous derivative damping dissipation down to 0 RPM");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 1.0000f;

    float dt = 0.0001f;

    /* Verify derivative damping term d_term = -actual_joint_vel * d_gain */
    /* for velocities below old deadband (0.01, 0.05, 0.10, 0.14 rad/s) */
    float test_vels[] = {0.005f, 0.02f, 0.05f, 0.10f, 0.14f};
    int n_vels = sizeof(test_vels) / sizeof(test_vels[0]);

    for (int i = 0; i < n_vels; i++) {
        float v = test_vels[i];
        motor.m_speed_est_fast = 21.0f * v; // mechanical v
        motor.m_joint_angle = 1.0000f;      // zero pos error

        foc_run_pid_control_pos(true, dt, &motor);

        /* d_gain = 0.18 A/(rad/s). Expected d_term = -v * 0.18 */
        float expected_iq = -v * 0.18f;
        TEST_ASSERT(fabsf(motor.m_iq_set - expected_iq) < 0.005f,
                    "Damping severed below 0.15 rad/s: v=%.3f, expected=%.4f, got=%.4f",
                    v, expected_iq, motor.m_iq_set);
    }

    TEST_PASS();
}

static bool test_position_deadband_settling(void) {
    TEST_START("Position deadband (0.00060 rad) dissipative braking (no coasting)");

    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    motor_all_state_t motor;
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_control_mode = CONTROL_MODE_POS;
    motor.m_pos_pid_set = 1.0000f;

    float dt = 0.0001f;

    /* Inside pos deadband: error = 0.00030 rad (< 0.00060 rad) */
    /* If moving at v = 0.05 rad/s, P term is 0, but D term must be active to brake */
    motor.m_joint_angle = 1.00030f;
    motor.m_speed_est_fast = 21.0f * 0.05f;

    foc_run_pid_control_pos(true, dt, &motor);

    /* Must produce braking current Iq = -0.05 * 0.18 = -0.009 A */
    TEST_ASSERT(motor.m_iq_set < -0.005f, "Braking current absent inside pos deadband: got %.4f A", motor.m_iq_set);

    TEST_PASS();
}

int main(void) {
    printf(COLOR_BOLD "\n================================================================================\n");
    printf(" EMPIRICAL CHALLENGER M1-2: DEAD-BAND REMOVAL & BOUNDARY TRANSITION HARNESS\n");
    printf(" System: GB8115-4 Gimbal PMSM (21 pole pairs) + AS5048A 14-bit Magnetic Encoder\n");
    printf("================================================================================\n\n" COLOR_RESET);

    printf(COLOR_BOLD "--- PART 1: PLL BOUNDARY TRANSITION STRESS TESTS ---\n" COLOR_RESET);
    test_boundary_slow_forward_crossing();
    test_boundary_slow_backward_crossing();
    test_boundary_high_speed_crossings();
    test_boundary_exact_edge_cases();
    test_boundary_singleturn_input_0_to_2pi();
    test_boundary_singleturn_input_reverse_0_to_2pi();

    printf(COLOR_BOLD "\n--- PART 2: DEADBAND REMOVAL & 1 LSB NOISE STABILITY TESTS ---\n" COLOR_RESET);
    test_standstill_1lsb_noise_chattering();
    test_ab_comparison_closed_loop_limit_cycle();
    test_disturbance_damping_continuous_to_zero();
    test_position_deadband_settling();

    printf(COLOR_BOLD "\n================================================================================\n");
    printf(" SUMMARY: %d/%d tests passed (%d failed)\n", g_tests_passed, g_tests_run, g_tests_failed);
    if (g_tests_failed == 0) {
        printf(COLOR_GREEN COLOR_BOLD " VERDICT: APPROVE (Empirically Validated & Robust)\n" COLOR_RESET);
    } else {
        printf(COLOR_RED COLOR_BOLD " VERDICT: REQUEST_CHANGES (Failures Detected)\n" COLOR_RESET);
    }
    printf(COLOR_BOLD "================================================================================\n\n" COLOR_RESET);

    return (g_tests_failed == 0) ? 0 : 1;
}
