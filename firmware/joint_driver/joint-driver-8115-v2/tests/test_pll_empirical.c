#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TWO_PI (2.0 * M_PI)
#define CPR 16384.0f

#define UTILS_NAN_ZERO(val)     do { if (isnan(val) || isinf(val)) { val = 0.0f; } } while (0)

static inline void utils_norm_angle_rad(float *angle) {
    float a = *angle + (float)M_PI;
    *angle = a - floorf(a * (float)(1.0 / (2.0 * M_PI))) * (float)(2.0 * M_PI) - (float)M_PI;
}

typedef struct {
    float foc_pll_kp;
    float foc_pll_ki;
} mc_configuration;

void foc_pll_run(float phase, float dt, float *phase_var,
                 float *speed_var, mc_configuration *conf) {
    UTILS_NAN_ZERO(*phase_var);
    float delta_theta = phase - *phase_var;
    utils_norm_angle_rad(&delta_theta);
    UTILS_NAN_ZERO(*speed_var);
    *phase_var += (*speed_var + conf->foc_pll_kp * delta_theta) * dt;
    utils_norm_angle_rad((float*)phase_var);
    *speed_var += conf->foc_pll_ki * delta_theta * dt;
}

typedef struct {
    float rpm_true;
    float dt;
    const char *freq_name;
    float euler_ptp_rpm;
    float pll_ptp_rpm;
    float spike_reduction_pct;
    float steady_state_error_rpm;
    bool passed;
} test_result_t;

static test_result_t run_constant_velocity_test(float rpm_target, float dt, const char *freq_name) {
    test_result_t res;
    res.rpm_true = rpm_target;
    res.dt = dt;
    res.freq_name = freq_name;

    mc_configuration conf;
    conf.foc_pll_kp = 400.0f;
    conf.foc_pll_ki = 40000.0f;

    float omega_rad_s = rpm_target * (TWO_PI / 60.0f);
    float total_time = 2.0f; // 2 seconds
    int total_steps = (int)(total_time / dt);
    int settle_steps = (int)(0.5f / dt); // disregard first 0.5s for steady-state stats

    float phase_var = 0.0f;
    float speed_var = 0.0f;

    float true_angle = 0.0f;
    float old_quantized = 0.0f;

    float euler_min = 1e9f, euler_max = -1e9f;
    float pll_min = 1e9f, pll_max = -1e9f;
    double pll_sum = 0.0;
    int sample_count = 0;

    for (int step = 0; step < total_steps; step++) {
        true_angle += omega_rad_s * dt;
        while (true_angle >= TWO_PI) true_angle -= TWO_PI;
        while (true_angle < 0.0f) true_angle += TWO_PI;

        /* 14-bit absolute magnetic encoder AS5048A quantization */
        uint32_t counts = (uint32_t)((true_angle / TWO_PI) * CPR) % 16384U;
        float angle_quantized = ((float)counts / CPR) * TWO_PI;

        /* Euler differencing */
        float d_theta_euler = angle_quantized - old_quantized;
        utils_norm_angle_rad(&d_theta_euler);
        float euler_speed_rad_s = d_theta_euler / dt;
        float euler_rpm = euler_speed_rad_s * (60.0f / TWO_PI);
        old_quantized = angle_quantized;

        /* PLL state observer */
        foc_pll_run(angle_quantized, dt, &phase_var, &speed_var, &conf);
        float pll_rpm = speed_var * (60.0f / TWO_PI);

        if (step >= settle_steps) {
            if (euler_rpm < euler_min) euler_min = euler_rpm;
            if (euler_rpm > euler_max) euler_max = euler_rpm;
            if (pll_rpm < pll_min) pll_min = pll_rpm;
            if (pll_rpm > pll_max) pll_max = pll_rpm;
            pll_sum += pll_rpm;
            sample_count++;
        }
    }

    res.euler_ptp_rpm = euler_max - euler_min;
    res.pll_ptp_rpm = pll_max - pll_min;
    res.spike_reduction_pct = (1.0f - (res.pll_ptp_rpm / res.euler_ptp_rpm)) * 100.0f;
    float pll_mean_rpm = (float)(pll_sum / sample_count);
    res.steady_state_error_rpm = fabsf(pll_mean_rpm - rpm_target);

    res.passed = (res.spike_reduction_pct >= 95.0f) && (res.steady_state_error_rpm < 0.05f);
    return res;
}

static bool run_step_response_test(float step_rpm, float dt, const char *freq_name) {
    mc_configuration conf;
    conf.foc_pll_kp = 400.0f;
    conf.foc_pll_ki = 40000.0f;

    float omega_target = step_rpm * (TWO_PI / 60.0f);
    float total_time = 0.5f;
    int total_steps = (int)(total_time / dt);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float true_angle = 0.0f;

    float max_speed_rpm = 0.0f;
    float t_10 = -1.0f, t_90 = -1.0f, t_settle = -1.0f;

    for (int step = 0; step < total_steps; step++) {
        float t = step * dt;
        true_angle += omega_target * dt;
        while (true_angle >= TWO_PI) true_angle -= TWO_PI;
        while (true_angle < 0.0f) true_angle += TWO_PI;

        uint32_t counts = (uint32_t)((true_angle / TWO_PI) * CPR) % 16384U;
        float angle_quantized = ((float)counts / CPR) * TWO_PI;

        foc_pll_run(angle_quantized, dt, &phase_var, &speed_var, &conf);
        float rpm = speed_var * (60.0f / TWO_PI);

        if (rpm > max_speed_rpm) max_speed_rpm = rpm;

        if (t_10 < 0.0f && rpm >= 0.10f * step_rpm) t_10 = t;
        if (t_90 < 0.0f && rpm >= 0.90f * step_rpm) t_90 = t;
        if (fabsf(rpm - step_rpm) <= 0.02f * step_rpm && t_settle < 0.0f && t > 0.01f) {
            t_settle = t;
        }
    }

    float overshoot_pct = 0.0f;
    if (max_speed_rpm > step_rpm) {
        overshoot_pct = ((max_speed_rpm - step_rpm) / step_rpm) * 100.0f;
    }

    float rise_time_ms = (t_90 - t_10) * 1000.0f;
    float settle_time_ms = t_settle * 1000.0f;

    printf("Step Response [%s, Step=%.1f RPM]: Max=%.3f RPM, Overshoot=%.3f%% (req <= 2.0%%), Rise(10-90)=%.2f ms, Settle(2%%)=%.2f ms\n",
           freq_name, step_rpm, max_speed_rpm, overshoot_pct, rise_time_ms, settle_time_ms);

    return (overshoot_pct <= 2.0f) && (settle_time_ms > 0.0f && settle_time_ms < 60.0f);
}

int main(void) {
    printf("================================================================================\n");
    printf(" 2ND-ORDER TYPE-II PLL OBSERVER OFFLINE EMPIRICAL VERIFICATION HARNESS\n");
    printf(" Configuration: Kp = 400.0 rad/s, Ki = 40000.0 rad/s^2 (wn = 200 rad/s, zeta = 1.0)\n");
    printf(" Encoder Resolution: 14-bit (16,384 CPR, delta_theta = 0.0003835 rad)\n");
    printf("================================================================================\n\n");

    float test_speeds[] = {1.0f, 10.0f, 50.0f, 500.0f, -50.0f};
    int num_speeds = sizeof(test_speeds) / sizeof(test_speeds[0]);

    float test_dts[] = {1.0f / 10000.0f, 1.0f / 20000.0f};
    const char *freq_names[] = {"10 kHz", "20 kHz"};
    int num_freqs = 2;

    bool all_passed = true;

    for (int f = 0; f < num_freqs; f++) {
        float dt = test_dts[f];
        const char *fname = freq_names[f];
        printf("--- FREQUENCY: %s (dt = %.1f us, Expected 1-count Euler Spike = %.2f RPM) ---\n",
               fname, dt * 1e6f, (60.0f / (CPR * dt)));
        printf("%-10s | %-16s | %-14s | %-15s | %-12s | %-6s\n",
               "Target RPM", "Euler PtP (RPM)", "PLL PtP (RPM)", "Noise Reduct %", "SS Error RPM", "Status");
        printf("--------------------------------------------------------------------------------\n");

        for (int s = 0; s < num_speeds; s++) {
            test_result_t res = run_constant_velocity_test(test_speeds[s], dt, fname);
            printf("%-10.1f | %-16.2f | %-14.3f | %-14.2f%% | %-12.5f | %s\n",
                   res.rpm_true, res.euler_ptp_rpm, res.pll_ptp_rpm,
                   res.spike_reduction_pct, res.steady_state_error_rpm,
                   res.passed ? "PASS" : "FAIL");
            if (!res.passed) all_passed = false;
        }
        printf("\n");
    }

    printf("--- TRANSIENT STEP RESPONSE & CRITICAL DAMPING (zeta = 1.0) ---\n");
    bool step1 = run_step_response_test(50.0f, 1.0f / 10000.0f, "10 kHz");
    bool step2 = run_step_response_test(50.0f, 1.0f / 20000.0f, "20 kHz");
    bool step3 = run_step_response_test(500.0f, 1.0f / 10000.0f, "10 kHz");
    bool step4 = run_step_response_test(500.0f, 1.0f / 20000.0f, "20 kHz");

    if (!step1 || !step2 || !step3 || !step4) {
        all_passed = false;
    }

    printf("\n================================================================================\n");
    printf(" FINAL VERDICT: %s\n", all_passed ? "ALL TESTS PASSED (CRITERIA SATISFIED)" : "TESTS FAILED");
    printf("================================================================================\n");

    return all_passed ? 0 : 1;
}
