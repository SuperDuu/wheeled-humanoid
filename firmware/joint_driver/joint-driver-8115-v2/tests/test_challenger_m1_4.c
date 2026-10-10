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

#define PASS_STR "\033[32m[PASS]\033[0m"
#define FAIL_STR "\033[31m[FAIL]\033[0m"
#define WARN_STR "\033[33m[WARN]\033[0m"

static int g_tests_run = 0;
static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define RUN_TEST(fn) do { \
    g_tests_run++; \
    printf("Running %s ...\n", #fn); \
    if (fn()) { \
        g_tests_passed++; \
        printf("  %s %s\n", #fn, PASS_STR); \
    } else { \
        g_tests_failed++; \
        printf("  %s %s\n", #fn, FAIL_STR); \
    } \
} while(0)

/* -------------------------------------------------------------------------- */
/* TASK 1: NaN Injection on incoming phase                                    */
/* -------------------------------------------------------------------------- */

static bool test_nan_injection_single(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    float phase_var = 1.5f;
    float speed_var = 50.0f;
    float nan_val = 0.0f / 0.0f;

    foc_pll_run(nan_val, dt, &phase_var, &speed_var, &conf);

    if (isnan(phase_var) || isinf(phase_var)) {
        printf("    FAILED: phase_var is NaN or Inf (%f)\n", phase_var);
        return false;
    }
    if (isnan(speed_var) || isinf(speed_var)) {
        printf("    FAILED: speed_var is NaN or Inf (%f)\n", speed_var);
        return false;
    }
    return true;
}

static bool test_nan_injection_burst_10000(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    float phase_var = 2.0f;
    float speed_var = 100.0f;
    float nan_val = 0.0f / 0.0f;

    for (int i = 0; i < 10000; i++) {
        foc_pll_run(nan_val, dt, &phase_var, &speed_var, &conf);
        if (isnan(phase_var) || isinf(phase_var) || isnan(speed_var) || isinf(speed_var)) {
            printf("    FAILED at iteration %d: phase=%f, speed=%f\n", i, phase_var, speed_var);
            return false;
        }
    }
    return true;
}

static bool test_nan_state_recovery(void) {
    /* If phase_var or speed_var itself was corrupted to NaN before call */
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    float phase_var = 0.0f / 0.0f;
    float speed_var = 0.0f / 0.0f;

    foc_pll_run(1.0f, dt, &phase_var, &speed_var, &conf);

    if (isnan(phase_var) || isinf(phase_var)) {
        printf("    FAILED: phase_var could not self-heal from NaN (%f)\n", phase_var);
        return false;
    }
    if (isnan(speed_var) || isinf(speed_var)) {
        printf("    FAILED: speed_var could not self-heal from NaN (%f)\n", speed_var);
        return false;
    }
    return true;
}

/* -------------------------------------------------------------------------- */
/* TASK 2: Null pointer and non-positive dt handling                          */
/* -------------------------------------------------------------------------- */

static bool test_null_pointers(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 1.234f;
    float speed_var = 56.78f;

    /* phase_var is NULL */
    foc_pll_run(1.0f, dt, NULL, &speed_var, &conf);
    if (speed_var != 56.78f) {
        printf("    FAILED: speed_var changed when phase_var was NULL\n");
        return false;
    }

    /* speed_var is NULL */
    foc_pll_run(1.0f, dt, &phase_var, NULL, &conf);
    if (phase_var != 1.234f) {
        printf("    FAILED: phase_var changed when speed_var was NULL\n");
        return false;
    }

    /* conf is NULL */
    foc_pll_run(1.0f, dt, &phase_var, &speed_var, NULL);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed when conf was NULL\n");
        return false;
    }

    /* All pointers NULL */
    foc_pll_run(1.0f, dt, NULL, NULL, NULL);

    return true;
}

static bool test_nonpositive_dt(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float phase_var = 1.234f;
    float speed_var = 56.78f;

    /* dt = 0.0f */
    foc_pll_run(1.0f, 0.0f, &phase_var, &speed_var, &conf);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed for dt = 0.0f\n");
        return false;
    }

    /* dt = -0.0f */
    foc_pll_run(1.0f, -0.0f, &phase_var, &speed_var, &conf);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed for dt = -0.0f\n");
        return false;
    }

    /* dt = -0.0001f */
    foc_pll_run(1.0f, -0.0001f, &phase_var, &speed_var, &conf);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed for dt = -0.0001f\n");
        return false;
    }

    /* dt = -INFINITY */
    foc_pll_run(1.0f, -INFINITY, &phase_var, &speed_var, &conf);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed for dt = -INFINITY\n");
        return false;
    }

    /* dt = NAN */
    foc_pll_run(1.0f, 0.0f / 0.0f, &phase_var, &speed_var, &conf);
    if (phase_var != 1.234f || speed_var != 56.78f) {
        printf("    FAILED: state changed for dt = NAN\n");
        return false;
    }

    return true;
}

/* -------------------------------------------------------------------------- */
/* TASK 3: Extreme phase steps, sustained slip, clamping & recovery          */
/* -------------------------------------------------------------------------- */

static bool test_extreme_phase_steps(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* Giant phase steps */
    float extreme_phases[] = {
        1000.0f * (float)M_PI,
        -1000.0f * (float)M_PI,
        (float)M_PI - 1e-6f,
        -(float)M_PI + 1e-6f,
        1e6f,
        -1e6f
    };

    for (size_t i = 0; i < sizeof(extreme_phases) / sizeof(extreme_phases[0]); i++) {
        foc_pll_run(extreme_phases[i], dt, &phase_var, &speed_var, &conf);
        if (isnan(phase_var) || isinf(phase_var) || isnan(speed_var) || isinf(speed_var)) {
            printf("    FAILED on extreme phase %f: phase_var=%f, speed_var=%f\n",
                   extreme_phases[i], phase_var, speed_var);
            return false;
        }
        if (fabsf(speed_var) > 10000.0f) {
            printf("    FAILED: speed_var exceeded 10000.0f (%f)\n", speed_var);
            return false;
        }
    }
    return true;
}

static bool test_sustained_slip_positive_clamping(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* Sustained slip: incoming phase is always +1.0 rad ahead */
    for (int i = 0; i < 50000; i++) {
        foc_pll_run(phase_var + 1.0f, dt, &phase_var, &speed_var, &conf);
        if (speed_var > 10000.0f) {
            printf("    FAILED: speed_var > 10000.0f at step %d: %f\n", i, speed_var);
            return false;
        }
    }

    if (fabsf(speed_var - 10000.0f) > 0.01f) {
        printf("    FAILED: speed_var did not clamp to exactly 10000.0f (actual=%f)\n", speed_var);
        return false;
    }
    return true;
}

static bool test_sustained_slip_negative_clamping(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* Sustained slip: incoming phase is always -1.0 rad behind */
    for (int i = 0; i < 50000; i++) {
        foc_pll_run(phase_var - 1.0f, dt, &phase_var, &speed_var, &conf);
        if (speed_var < -10000.0f) {
            printf("    FAILED: speed_var < -10000.0f at step %d: %f\n", i, speed_var);
            return false;
        }
    }

    if (fabsf(speed_var - (-10000.0f)) > 0.01f) {
        printf("    FAILED: speed_var did not clamp to exactly -10000.0f (actual=%f)\n", speed_var);
        return false;
    }
    return true;
}

static bool test_pll_recovery_from_positive_saturation(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f; // 10 kHz
    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* 1. Drive observer into hard positive saturation */
    for (int i = 0; i < 30000; i++) {
        foc_pll_run(phase_var + 1.5f, dt, &phase_var, &speed_var, &conf);
    }
    printf("    Saturated speed: %f rad/s\n", speed_var);
    if (fabsf(speed_var - 10000.0f) > 0.1f) {
        printf("    FAILED: speed_var not saturated at 10000.0f\n");
        return false;
    }

    /* 2. Slip stops: motor is at normal speed omega_target = 50.0 rad/s */
    float omega_target = 50.0f; // ~477 RPM
    float true_phase = phase_var; // start at current phase
    float recovery_time_s = -1.0f;
    int max_steps = 20000; // 2.0 seconds

    for (int step = 0; step < max_steps; step++) {
        true_phase += omega_target * dt;
        utils_norm_angle_rad(&true_phase);

        foc_pll_run(true_phase, dt, &phase_var, &speed_var, &conf);

        float t = step * dt;
        if (step < 20 || (step % 500 == 0)) {
            printf("      step %5d (t=%.4f s): speed_var=%10.2f, phase_var=%.4f, true_phase=%.4f\n",
                   step, t, speed_var, phase_var, true_phase);
        }
        /* Check convergence to within 5% of target */
        if (fabsf(speed_var - omega_target) <= 5.0f && recovery_time_s < 0.0f) {
            recovery_time_s = t;
            break;
        }
    }

    printf("    Recovery time to 50 rad/s: %.2f ms (req < 80.0 ms)\n", recovery_time_s * 1000.0f);
    if (recovery_time_s < 0.0f || recovery_time_s >= 0.080f) {
        printf("    FAILED: recovery time %.2f ms exceeds 80 ms threshold\n", recovery_time_s * 1000.0f);
        return false;
    }
    return true;
}

static bool test_pll_recovery_from_negative_saturation(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f; // 10 kHz
    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* 1. Drive observer into hard negative saturation */
    for (int i = 0; i < 30000; i++) {
        foc_pll_run(phase_var - 1.5f, dt, &phase_var, &speed_var, &conf);
    }
    printf("    Saturated speed: %f rad/s\n", speed_var);
    if (fabsf(speed_var - (-10000.0f)) > 0.1f) {
        printf("    FAILED: speed_var not saturated at -10000.0f\n");
        return false;
    }

    /* 2. Slip stops: motor is at normal speed omega_target = -50.0 rad/s */
    float omega_target = -50.0f;
    float true_phase = phase_var;
    float recovery_time_s = -1.0f;
    int max_steps = 20000;

    for (int step = 0; step < max_steps; step++) {
        true_phase += omega_target * dt;
        utils_norm_angle_rad(&true_phase);

        foc_pll_run(true_phase, dt, &phase_var, &speed_var, &conf);

        float t = step * dt;
        if (fabsf(speed_var - omega_target) <= 5.0f && recovery_time_s < 0.0f) {
            recovery_time_s = t;
            break;
        }
    }

    printf("    Recovery time to -50 rad/s: %.2f ms (req < 80.0 ms)\n", recovery_time_s * 1000.0f);
    if (recovery_time_s < 0.0f || recovery_time_s >= 0.080f) {
        printf("    FAILED: recovery time %.2f ms exceeds 80 ms threshold\n", recovery_time_s * 1000.0f);
        return false;
    }
    return true;
}

static bool test_pll_recovery_to_standstill(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 0.0f;
    float speed_var = 0.0f;

    /* Saturated at +10000 rad/s */
    for (int i = 0; i < 30000; i++) {
        foc_pll_run(phase_var + 1.5f, dt, &phase_var, &speed_var, &conf);
    }

    /* Slip stops: motor at standstill, phase = phase_var */
    float true_phase = phase_var;
    float recovery_time_s = -1.0f;
    int max_steps = 20000;

    for (int step = 0; step < max_steps; step++) {
        foc_pll_run(true_phase, dt, &phase_var, &speed_var, &conf);

        float t = step * dt;
        if (fabsf(speed_var) <= 5.0f && recovery_time_s < 0.0f) {
            recovery_time_s = t;
            break;
        }
    }
    return (recovery_time_s >= 0.0f && recovery_time_s < 0.080f);
}

static bool test_recovery_with_decelerating_input(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 0.0f;
    float speed_var = 10000.0f;

    /* Saturated at 10000 rad/s and tracking an input moving at 10000 rad/s */
    float true_speed = 10000.0f;
    float true_phase = 0.0f;

    /* Motor decelerates to 0 in 80 ms (alpha = -125000 rad/s^2) */
    float alpha = -125000.0f;
    float t_settle = -1.0f;

    for (int step = 0; step < 2000; step++) {
        float t = step * dt;
        if (true_speed > 0.0f) {
            true_speed += alpha * dt;
            if (true_speed < 0.0f) true_speed = 0.0f;
        }

        true_phase += true_speed * dt;
        utils_norm_angle_rad(&true_phase);

        foc_pll_run(true_phase, dt, &phase_var, &speed_var, &conf);

        if (true_speed == 0.0f && fabsf(speed_var) <= 5.0f && t_settle < 0.0f) {
            t_settle = t;
            break;
        }
    }

    printf("    Tracking deceleration from 10000 rad/s to 0: settle time = %.2f ms\n",
           t_settle * 1000.0f);
    return (t_settle > 0.0f && t_settle < 0.100f);
}

static void measure_pll_pull_in_range(void) {
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;

    printf("\n--- PLL Pull-In Range & Recovery Time Measurement ---\n");
    float test_initial_speeds[] = {100.0f, 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f, 2000.0f, 5000.0f, 10000.0f};
    size_t num_speeds = sizeof(test_initial_speeds) / sizeof(test_initial_speeds[0]);

    for (size_t i = 0; i < num_speeds; i++) {
        float init_speed = test_initial_speeds[i];
        float phase_var = 0.0f;
        float speed_var = init_speed;

        float omega_target = 0.0f; // motor at rest (0 rad/s)
        float true_phase = 0.0f;
        float recovery_time_s = -1.0f;
        int max_steps = 20000; // 2.0 s

        for (int step = 0; step < max_steps; step++) {
            true_phase += omega_target * dt;
            utils_norm_angle_rad(&true_phase);

            foc_pll_run(true_phase, dt, &phase_var, &speed_var, &conf);

            float t = step * dt;
            if (fabsf(speed_var - omega_target) <= 5.0f && recovery_time_s < 0.0f) {
                recovery_time_s = t;
                break;
            }
        }

        if (recovery_time_s >= 0.0f) {
            printf("  Init speed = %8.1f rad/s -> Lock-in time = %6.2f ms\n",
                   init_speed, recovery_time_s * 1000.0f);
        } else {
            printf("  Init speed = %8.1f rad/s -> NO LOCK (Cycle slipping forever, final speed=%.1f)\n",
                   init_speed, speed_var);
        }
    }
}


/* -------------------------------------------------------------------------- */
/* ADVERSARIAL STRESS CHALLENGES (Deep exploration)                           */
/* -------------------------------------------------------------------------- */

static bool test_adversarial_inf_phase_injection(void) {
    /* What if incoming phase is +INFINITY or -INFINITY? */
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float dt = 0.0001f;
    float phase_var = 1.0f;
    float speed_var = 50.0f;

    printf("    Testing phase = +INFINITY injection...\n");
    foc_pll_run(INFINITY, dt, &phase_var, &speed_var, &conf);
    printf("    Result: phase_var=%f, speed_var=%f\n", phase_var, speed_var);

    bool ok = !isnan(phase_var) && !isinf(phase_var) && !isnan(speed_var) && !isinf(speed_var);
    if (!ok) {
        printf("    %s Phase = +INFINITY causes NaN/Inf output! phase=%f, speed=%f\n",
               WARN_STR, phase_var, speed_var);
    }
    return ok;
}

static bool test_adversarial_inf_dt_injection(void) {
    /* What if dt is +INFINITY? */
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    float phase_var = 1.0f;
    float speed_var = 50.0f;

    printf("    Testing dt = +INFINITY injection...\n");
    foc_pll_run(1.0f, INFINITY, &phase_var, &speed_var, &conf);
    printf("    Result: phase_var=%f, speed_var=%f\n", phase_var, speed_var);

    bool ok = !isnan(phase_var) && !isinf(phase_var) && !isnan(speed_var) && !isinf(speed_var);
    if (!ok) {
        printf("    %s dt = +INFINITY causes NaN/Inf output! phase=%f, speed=%f\n",
               WARN_STR, phase_var, speed_var);
    }
    return ok;
}

/* -------------------------------------------------------------------------- */
/* Main test runner                                                           */
/* -------------------------------------------------------------------------- */

int main(void) {
    printf("====================================================================\n");
    printf(" CHALLENGER M1-4 EMPIRICAL ADVERSARIAL HARNESS\n");
    printf(" Target: Core/Src/foc_math.c::foc_pll_run\n");
    printf("====================================================================\n\n");

    printf("--- [TASK 1] NaN Injection on incoming phase ---\n");
    RUN_TEST(test_nan_injection_single);
    RUN_TEST(test_nan_injection_burst_10000);
    RUN_TEST(test_nan_state_recovery);

    printf("\n--- [TASK 2] Null pointer and non-positive dt handling ---\n");
    RUN_TEST(test_null_pointers);
    RUN_TEST(test_nonpositive_dt);

    printf("\n--- [TASK 3] Extreme phase steps, sustained slip & recovery ---\n");
    RUN_TEST(test_extreme_phase_steps);
    RUN_TEST(test_sustained_slip_positive_clamping);
    RUN_TEST(test_sustained_slip_negative_clamping);
    RUN_TEST(test_pll_recovery_from_positive_saturation);
    RUN_TEST(test_pll_recovery_from_negative_saturation);
    RUN_TEST(test_pll_recovery_to_standstill);
    RUN_TEST(test_recovery_with_decelerating_input);
    measure_pll_pull_in_range();

    printf("\n--- [ADVERSARIAL STRESS] Infinite value injection ---\n");
    RUN_TEST(test_adversarial_inf_phase_injection);
    RUN_TEST(test_adversarial_inf_dt_injection);

    printf("\n====================================================================\n");
    printf(" HARNESS SUMMARY: %d/%d tests passed (%d failed)\n",
           g_tests_passed, g_tests_run, g_tests_failed);
    printf("====================================================================\n");

    return (g_tests_failed == 0) ? 0 : 1;
}
