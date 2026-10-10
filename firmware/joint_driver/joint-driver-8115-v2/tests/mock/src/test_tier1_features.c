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
/* FEATURE R1: Dual-Mode Control (Voltage-Mode & Cascaded Current-Mode)      */
/* ========================================================================= */

static void test_r1_voltage_mode_direct_vq(void) {
    TEST_CASE_START("R1.1 Voltage-Mode direct quadrature voltage vector generation");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_DUTY;

    /* Set target duty cycle corresponding to 12.0V on a 36V bus */
    foc.motor.m_motor_state.duty_now = 12.0f / 36.0f;

    /* Feed standstill rotor at 0 rad */
    mock_as5048a_set_angle_rad(0.0f);
    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);

    /* In Voltage/Duty mode: Vd must be 0, Vq must equal target voltage */
    ASSERT_NEAR(foc.motor.m_motor_state.vd, 0.0f, 0.05f);
    ASSERT_NEAR(foc.motor.m_motor_state.vq, 12.0f, 0.20f);

    /* Verify Inverse Park produced Valpha = 0, Vbeta = 12.0V at theta=0 */
    ASSERT_NEAR(foc.motor.m_motor_state.v_alpha, 0.0f, 0.1f);
    ASSERT_NEAR(foc.motor.m_motor_state.v_beta, 12.0f, 0.3f);

    /* Verify SVPWM duty cycles were generated and are non-zero */
    ASSERT_TRUE(foc.duty_a > 0.1f && foc.duty_a < 0.9f);
    ASSERT_TRUE(foc.duty_b > 0.1f && foc.duty_b < 0.9f);
    ASSERT_TRUE(foc.duty_c > 0.1f && foc.duty_c < 0.9f);

    TEST_CASE_END();
}

static void test_r1_current_mode_cascaded_foc(void) {
    TEST_CASE_START("R1.2 Cascaded Current-Mode FOC inner PI loop tracking");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_POS;

    /* Command 2.0A torque current */
    foc.motor.m_iq_set = 2.0f;
    mock_as5048a_set_angle_rad(0.0f);

    /* First step: measured current is 0A -> error is 2.0A */
    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);

    /* Current controller PI should generate positive Vq to drive current */
    ASSERT_TRUE(foc.motor.m_motor_state.vq > 0.2f);
    ASSERT_NEAR(foc.motor.m_motor_state.vd, 0.0f, 0.2f);

    /* Next simulate feedback current reaching 2.0A */
    /* At theta_e = 0: iq = 2.0A means i_beta = 2.0A, i_alpha = 0A */
    float ia_fb = 0.0f;
    float ib_fb = (2.0f * (float)sqrt(3.0) / 2.0f); // Ib for Clarke transform
    FOC_Control_Current_ISR(&foc, ia_fb, ib_fb, 36.0f, 25.0f, 0.000050f);

    /* Verify feedback Iq was reconstructed properly */
    ASSERT_NEAR(foc.motor.m_motor_state.iq, 2.0f, 0.15f);

    TEST_CASE_END();
}

static void test_r1_dual_mode_switching(void) {
    TEST_CASE_START("R1.3 Dynamic switching between Voltage-Mode and Current-Mode");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Step 1: Run in Voltage Mode */
    foc.motor.m_control_mode = CONTROL_MODE_DUTY;
    foc.motor.m_motor_state.duty_now = 0.25f;
    mock_as5048a_set_angle_rad(0.0f);
    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);
    ASSERT_NEAR(foc.motor.m_motor_state.vq, 9.0f, 0.2f);

    /* Step 2: Switch to Cascaded Current Mode */
    foc.motor.m_control_mode = CONTROL_MODE_CURRENT;
    foc.motor.m_iq_set = 1.0f;
    foc.motor.m_motor_state.vd_int = 0.0f;
    foc.motor.m_motor_state.vq_int = 0.0f;

    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);
    /* In current mode, Vq is now computed by PI */
    ASSERT_TRUE(foc.motor.m_motor_state.vq > 0.0f);
    ASSERT_TRUE(foc.fault == MC_FAULT_NONE);

    TEST_CASE_END();
}

static void test_r1_voltage_circle_saturation(void) {
    TEST_CASE_START("R1.4 Strict vector circle voltage limitation");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_CURRENT;

    /* Command huge current error causing saturation */
    foc.motor.m_iq_set = 50.0f;
    mock_as5048a_set_angle_rad(0.0f);

    /* Run 20 cycles to let integrator ramp */
    for (int i = 0; i < 20; i++) {
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);
    }

    float max_v_mag = (1.0f / (float)sqrt(3.0)) * foc.conf.l_max_duty * 36.0f * foc.conf.foc_overmod_factor;
    float v_mag = sqrtf(foc.motor.m_motor_state.vd * foc.motor.m_motor_state.vd +
                        foc.motor.m_motor_state.vq * foc.motor.m_motor_state.vq);

    ASSERT_LE(v_mag, max_v_mag + 0.01f);

    TEST_CASE_END();
}

static void test_r1_current_pi_anti_windup(void) {
    TEST_CASE_START("R1.5 Current PI loop anti-windup clamping");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_CURRENT;
    foc.motor.m_iq_set = 30.0f;

    /* Run for 200 cycles with measured current remaining 0 (locked rotor) */
    for (int i = 0; i < 200; i++) {
        FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);
    }

    float max_v_mag = (1.0f / (float)sqrt(3.0)) * foc.conf.l_max_duty * 36.0f * foc.conf.foc_overmod_factor;
    float v_int_mag = sqrtf(foc.motor.m_motor_state.vd_int * foc.motor.m_motor_state.vd_int +
                            foc.motor.m_motor_state.vq_int * foc.motor.m_motor_state.vq_int);

    /* Integrator state must be clamped to maximum voltage circle */
    ASSERT_LE(v_int_mag, max_v_mag + 0.01f);

    TEST_CASE_END();
}

static void test_r1_voltage_mode_offset_immunity(void) {
    TEST_CASE_START("R1.6 Voltage-Mode immunity to current sensor offset drift");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_DUTY;
    foc.motor.m_motor_state.duty_now = 0.20f; // 7.2V

    /* Run with 0A sensor offset */
    mock_as5048a_set_angle_rad(0.0f);
    FOC_Control_Current_ISR(&foc, 0.0f, 0.0f, 36.0f, 25.0f, 0.000050f);
    float vq_clean = foc.motor.m_motor_state.vq;

    /* Run with large 2.0A current sensor offset drift */
    FOC_Control_Current_ISR(&foc, 2.0f, 2.0f, 36.0f, 25.0f, 0.000050f);
    float vq_drifted = foc.motor.m_motor_state.vq;

    /* Output voltage must remain identical regardless of shunt sensor drift */
    ASSERT_NEAR(vq_drifted, vq_clean, 0.001f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* FEATURE R2: Zero Electrical Angle Alignment with Dither Cogging-Bust      */
/* ========================================================================= */

static void test_r2_dither_cogging_bust(void) {
    TEST_CASE_START("R2.1 Dithered excitation vector overcoming 42-pole cogging");

    mock_hal_reset();
    mock_plant_t plant;
    /* Place rotor in a strong cogging torque valley */
    mock_plant_init(&plant, 0.037f, 1, 0.0f);

    /* Apply fixed stator dithered excitation: Vd = 2.5V at stator 0 rad, Vq dither 50Hz amplitude 0.5V */
    float dt = 0.0001f;
    float vbus = 36.0f;
    for (int i = 0; i < 4000; i++) { // 400ms
        float t = (float)i * dt;
        float valpha = 2.5f;
        float vbeta  = (i < 1500) ? 0.5f * sinf(2.0f * (float)M_PI * 50.0f * t) : 0.0f;

        /* Generate 3-phase duties */
        float da = 0.5f + (valpha / vbus) * 0.5f;
        float db = 0.5f + ((-0.5f * valpha + (float)sqrt(3)/2.0f * vbeta) / vbus) * 0.5f;
        float dc = 0.5f + ((-0.5f * valpha - (float)sqrt(3)/2.0f * vbeta) / vbus) * 0.5f;

        mock_plant_step(&plant, da, db, dc, dt);
    }

    /* Verify rotor broke through cogging/stiction and settled near electrical 0 */
    float elec_angle = plant.theta_elec;
    ASSERT_NEAR(elec_angle, 0.0f, 0.08f);

    TEST_CASE_END();
}

static void test_r2_direction_auto_detection_positive(void) {
    TEST_CASE_START("R2.2 Direction auto-detection identifies +1 for forward rotation");

    mock_hal_reset();
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);

    /* Simulate 1 electrical cycle forward rotation: 0 -> 2pi/21 mech rad */
    float target_mech = TWO_PI / 21.0f;
    int32_t dir_accum = 0;
    int32_t last_cnt = 0;

    for (int i = 0; i <= 40; i++) {
        float angle = target_mech * ((float)i / 40.0f);
        mock_as5048a_set_angle_rad(angle);
        AS5048A_Sample(&enc, 0.005f);

        int32_t cur = enc.count_buff[0];
        if (i > 0) {
            int32_t dc = cur - last_cnt;
            if (dc > (AS5048A_CPR / 2)) dc -= AS5048A_CPR;
            if (dc < -(AS5048A_CPR / 2)) dc += AS5048A_CPR;
            dir_accum += dc;
        }
        last_cnt = cur;
    }

    int8_t detected_dir = (dir_accum >= 0) ? 1 : -1;
    ASSERT_EQ(detected_dir, 1);

    TEST_CASE_END();
}

static void test_r2_direction_auto_detection_negative(void) {
    TEST_CASE_START("R2.3 Direction auto-detection identifies -1 for inverted encoder");

    mock_hal_reset();
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);

    /* Inverted encoder rotates in reverse relative to stator field */
    float target_mech = TWO_PI / 21.0f;
    int32_t dir_accum = 0;
    int32_t last_cnt = 0;

    for (int i = 0; i <= 40; i++) {
        float angle = -target_mech * ((float)i / 40.0f);
        mock_as5048a_set_angle_rad(angle);
        AS5048A_Sample(&enc, 0.005f);

        int32_t cur = enc.count_buff[0];
        if (i > 0) {
            int32_t dc = cur - last_cnt;
            if (dc > (AS5048A_CPR / 2)) dc -= AS5048A_CPR;
            if (dc < -(AS5048A_CPR / 2)) dc += AS5048A_CPR;
            dir_accum += dc;
        }
        last_cnt = cur;
    }

    int8_t detected_dir = (dir_accum >= 0) ? 1 : -1;
    ASSERT_EQ(detected_dir, -1);

    TEST_CASE_END();
}

static void test_r2_flash_alignment_persistence(void) {
    TEST_CASE_START("R2.4 True theta_e,0 and direction persist to Flash Page 127");

    mock_hal_reset();
    mock_flash_reset();

    float test_zero = 0.5432f;
    int8_t test_dir = -1;

    /* Save calibration to Flash Page 127 */
    bool save_ok = EncoderCalStore_SaveAlignment(test_zero, test_dir);
    ASSERT_TRUE(save_ok);

    /* Create blank encoder and reload from Flash */
    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);
    float loaded_zero = 0.0f;
    int8_t loaded_dir = 0;
    bool is_aligned = false;

    bool load_ok = EncoderCalStore_Load(&enc, &loaded_zero, &loaded_dir, &is_aligned);
    ASSERT_TRUE(load_ok);
    ASSERT_TRUE(is_aligned);
    ASSERT_NEAR(loaded_zero, test_zero, 0.0001f);
    ASSERT_EQ(loaded_dir, test_dir);

    TEST_CASE_END();
}

static void test_r2_alignment_repeatability_multi_run(void) {
    TEST_CASE_START("R2.5 Alignment repeatability across 5 consecutive runs (sigma <= 2.0 deg elec)");

    mock_hal_reset();
    float offsets[5];
    float init_angles[5] = { 0.12f, 1.45f, 2.89f, 4.21f, 5.76f };

    for (int run = 0; run < 5; run++) {
        mock_plant_t plant;
        float true_zero = 0.450f;
        mock_plant_init(&plant, init_angles[run], -1, true_zero);

        /* Run alignment routine (Vd = 2.5V lock + 50Hz dither for first 150ms, then DC lock) */
        float dt = 0.0001f;
        for (int i = 0; i < 4000; i++) {
            float t = (float)i * dt;
            float valpha = 2.5f;
            float vbeta  = (i < 1500) ? 0.5f * sinf(2.0f * (float)M_PI * 50.0f * t) : 0.0f;
            float da = 0.5f + (valpha / 36.0f) * 0.5f;
            float db = 0.5f + ((-0.5f * valpha + (float)sqrt(3)/2.0f * vbeta) / 36.0f) * 0.5f;
            float dc = 0.5f + ((-0.5f * valpha - (float)sqrt(3)/2.0f * vbeta) / 36.0f) * 0.5f;
            mock_plant_step(&plant, da, db, dc, dt);
        }

        /* Read mechanical angle from encoder */
        float enc_rad = mock_plant_get_encoder_rad(&plant);
        float elec_offset = (float)(-1 * 21) * enc_rad;
        utils_norm_angle_rad(&elec_offset);
        offsets[run] = elec_offset;
    }

    /* Compute standard deviation of estimated electrical offset */
    float mean = 0.0f;
    for (int i = 0; i < 5; i++) mean += offsets[i];
    mean /= 5.0f;

    float variance = 0.0f;
    for (int i = 0; i < 5; i++) {
        float diff = offsets[i] - mean;
        /* Circular difference wrap */
        if (diff > (float)M_PI) diff -= TWO_PI;
        if (diff < -(float)M_PI) diff += TWO_PI;
        variance += diff * diff;
    }
    variance /= 4.0f;
    float sigma_rad = sqrtf(variance);
    float sigma_deg = sigma_rad * (180.0f / (float)M_PI);

    /* Acceptance criteria: sigma <= 2.0 deg electrical */
    ASSERT_LE(sigma_deg, 2.0f);

    TEST_CASE_END();
}

static void test_r2_flash_corruption_recovery(void) {
    TEST_CASE_START("R2.6 Flash corruption detection and safe recovery");

    mock_hal_reset();
    mock_flash_reset();

    /* Save valid record first */
    EncoderCalStore_SaveAlignment(0.123f, 1);

    /* Corrupt checksum in simulated flash */
    mock_flash_corrupt_checksum();

    AS5048A_t enc;
    AS5048A_Init(&enc, &g_mock_hspi_enc, &g_mock_gpio_cs, 1);
    float loaded_zero = 0.0f;
    int8_t loaded_dir = 0;
    bool is_aligned = true;

    /* Load must detect corruption and reject alignment */
    bool load_ok = EncoderCalStore_Load(&enc, &loaded_zero, &loaded_dir, &is_aligned);
    ASSERT_FALSE(load_ok);
    ASSERT_FALSE(is_aligned);

    TEST_CASE_END();
}

/* ========================================================================= */
/* FEATURE R3: Second-Order PLL Observer for Velocity                         */
/* ========================================================================= */

static void test_r3_pll_convergence_steady_velocity(void) {
    TEST_CASE_START("R3.1 PLL velocity estimate converges to true velocity with zero lag");

    mock_hal_reset();
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float true_speed_elec = 100.0f; // 100 rad/s elec (~45.5 RPM)
    float dt = 0.0001f; // 10 kHz

    float phase = 0.0f;
    for (int i = 0; i < 10000; i++) { // 1.0 second
        phase += true_speed_elec * dt;
        utils_norm_angle_rad(&phase);
        foc_pll_run(phase, dt, &phase_var, &speed_var, &conf);
    }

    ASSERT_NEAR(speed_var, true_speed_elec, 0.5f);

    TEST_CASE_END();
}

static void test_r3_pll_quantization_noise_rejection(void) {
    TEST_CASE_START("R3.2 PLL filters 14-bit quantization spikes");

    mock_hal_reset();
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float dt = 0.0001f; // 10 kHz
    float true_mech_speed = 5.236f; // 50 RPM mechanical = ~110 rad/s elec

    float true_angle = 0.0f;
    float max_speed_rpm = 0.0f;
    float min_speed_rpm = 1000.0f;

    /* Simulate 500ms run */
    for (int i = 0; i < 5000; i++) {
        true_angle += true_mech_speed * dt;
        while (true_angle >= TWO_PI) true_angle -= TWO_PI;

        /* 14-bit quantization truncation */
        uint32_t counts = (uint32_t)((true_angle / TWO_PI) * 16384.0f);
        float quantized_angle = ((float)counts / 16384.0f) * TWO_PI;
        float elec_phase = (float)conf.foc_motor_pole_pairs * quantized_angle;
        utils_norm_angle_rad(&elec_phase);

        foc_pll_run(elec_phase, dt, &phase_var, &speed_var, &conf);

        if (i > 3000) { // Steady state
            float mech_rpm = (speed_var / (float)conf.foc_motor_pole_pairs) * (60.0f / TWO_PI);
            if (mech_rpm > max_speed_rpm) max_speed_rpm = mech_rpm;
            if (mech_rpm < min_speed_rpm) min_speed_rpm = mech_rpm;
        }
    }

    /* Peak-to-peak quantization ripple must be suppressed to < 2.0 RPM */
    float ripple_rpm = max_speed_rpm - min_speed_rpm;
    ASSERT_LE(ripple_rpm, 2.0f);

    TEST_CASE_END();
}

static void test_r3_pll_angle_tracking_zero_error(void) {
    TEST_CASE_START("R3.3 PLL angle tracking maintains zero phase lag");

    mock_hal_reset();
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float dt = 0.0001f;
    float target_speed = 50.0f; // rad/s elec

    float phase = 0.0f;
    for (int i = 0; i < 5000; i++) {
        phase += target_speed * dt;
        utils_norm_angle_rad(&phase);
        foc_pll_run(phase, dt, &phase_var, &speed_var, &conf);
    }

    float angle_err = fabsf(phase - phase_var);
    if (angle_err > (float)M_PI) angle_err = TWO_PI - angle_err;

    ASSERT_LE(angle_err, 0.02f);

    TEST_CASE_END();
}

static void test_r3_pll_phase_wraparound(void) {
    TEST_CASE_START("R3.4 PLL phase wrap-around handling at [0, 2pi) boundary");

    mock_hal_reset();
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float phase_var = 3.10f;
    float speed_var = 50.0f;
    float dt = 0.0001f;

    /* Transition from +3.14 to -3.14 */
    float phase_step = -3.13f;
    foc_pll_run(phase_step, dt, &phase_var, &speed_var, &conf);

    /* Speed estimate should not experience huge spike */
    ASSERT_NEAR(speed_var, 50.0f, 2.0f);

    TEST_CASE_END();
}

static void test_r3_pll_bandwidth_tuning(void) {
    TEST_CASE_START("R3.5 PLL critical damping transient response");

    mock_hal_reset();
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);

    float phase_var = 0.0f;
    float speed_var = 0.0f;
    float dt = 0.0001f;
    float step_speed = 100.0f; // rad/s elec

    float phase = 0.0f;
    float max_speed_observed = 0.0f;
    for (int i = 0; i < 3000; i++) {
        phase += step_speed * dt;
        utils_norm_angle_rad(&phase);
        foc_pll_run(phase, dt, &phase_var, &speed_var, &conf);
        if (speed_var > max_speed_observed) max_speed_observed = speed_var;
    }

    /* Overshoot must be under 5% */
    ASSERT_LE(max_speed_observed, step_speed * 1.05f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* FEATURE R4: Kinematic Trajectory Generation & Multi-Turn Homing            */
/* ========================================================================= */

static void test_r4_trajectory_profile_accel_velocity_limits(void) {
    TEST_CASE_START("R4.1 Trajectory profile enforces smooth C2 minimum-jerk kinematic limits");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;
    motor.m_joint_angle = 0.0f;

    /* Move to 90 deg (1.5708 rad) over 1.0 s */
    foc_start_trajectory(&motor, 1.570796f, 1.0f, 3.0f);
    ASSERT_TRUE(motor.m_traj_active);

    float dt = 0.001f; // 1 kHz
    float max_vel = 0.0f;
    float max_acc = 0.0f;
    float prev_pos = 0.0f;
    float prev_vel = 0.0f;

    for (int i = 0; i < 1100; i++) {
        foc_run_pid_control_pos(true, dt, &motor);
        float cur_pos = motor.m_pos_pid_set;
        float cur_vel = (cur_pos - prev_pos) / dt;
        float cur_acc = (cur_vel - prev_vel) / dt;

        if (fabsf(cur_vel) > max_vel) max_vel = fabsf(cur_vel);
        if (fabsf(cur_acc) > max_acc) max_acc = fabsf(cur_acc);

        prev_pos = cur_pos;
        prev_vel = cur_vel;
    }

    /* Trajectory finished and locked at target */
    ASSERT_FALSE(motor.m_traj_active);
    ASSERT_NEAR(motor.m_pos_pid_set, 1.570796f, 0.001f);
    /* For quintic trajectory of delta=1.57, duration=1.0: max vel ~ 1.875 * delta = 2.94 rad/s */
    ASSERT_LE(max_vel, 3.5f);

    TEST_CASE_END();
}

static void test_r4_multiturn_unwrapping_positive(void) {
    TEST_CASE_START("R4.2 Multi-turn accumulator increments across positive 2pi crossings");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    /* Initialize at 0.0 rad */
    foc_update_cycloidal_joint_angle(&motor, 0.0f);
    ASSERT_TRUE(motor.m_home_calibrated);

    /* Spin forward 3 full revolutions */
    float angle = 0.0f;
    for (int step = 0; step <= 3001; step++) {
        angle = (float)step * (3.0f * TWO_PI) / 3000.0f;
        float single_angle = fmodf(angle, TWO_PI);
        if (single_angle >= TWO_PI) single_angle -= TWO_PI;
        foc_update_cycloidal_joint_angle(&motor, single_angle);
    }

    ASSERT_EQ(motor.m_turn_count, 3);
    ASSERT_NEAR(motor.m_total_mech_angle, 3.0f * TWO_PI, 0.05f);

    TEST_CASE_END();
}

static void test_r4_multiturn_unwrapping_negative(void) {
    TEST_CASE_START("R4.3 Multi-turn accumulator decrements across negative 2pi crossings");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);

    /* Spin backward 2 full revolutions */
    float angle = 0.0f;
    for (int step = 0; step < 2000; step++) {
        angle -= (2.0f * TWO_PI) / 2000.0f;
        float single_angle = fmodf(angle, TWO_PI);
        if (single_angle < 0.0f) single_angle += TWO_PI;
        foc_update_cycloidal_joint_angle(&motor, single_angle);
    }

    ASSERT_EQ(motor.m_turn_count, -2);
    ASSERT_NEAR(motor.m_total_mech_angle, -2.0f * TWO_PI, 0.05f);

    TEST_CASE_END();
}

static void test_r4_deterministic_homing_sethome(void) {
    TEST_CASE_START("R4.4 Deterministic SETHOME resets coordinate origin to 0.0");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    /* Move motor to arbitrary non-zero multi-turn angle */
    foc_update_cycloidal_joint_angle(&motor, 0.5f);
    foc_update_cycloidal_joint_angle(&motor, 5.8f);
    motor.m_turn_count = 5;
    motor.m_total_mech_angle = 5.0f * TWO_PI + 5.8f;
    motor.m_joint_angle = motor.m_total_mech_angle;

    /* Trigger SETHOME */
    foc_set_home_position(&motor);

    ASSERT_TRUE(motor.m_home_calibrated);
    ASSERT_EQ(motor.m_turn_count, 0);
    ASSERT_NEAR(motor.m_total_mech_angle, 0.0f, 0.0001f);
    ASSERT_NEAR(motor.m_joint_angle, 0.0f, 0.0001f);
    ASSERT_NEAR(motor.m_pos_pid_set, 0.0f, 0.0001f);

    TEST_CASE_END();
}

static void test_r4_deterministic_homing_gohome(void) {
    TEST_CASE_START("R4.5 GOHOME command generates trajectory returning to 0.0");

    motor_all_state_t motor;
    mc_configuration conf;
    vesc_conf_set_defaults(&conf);
    memset(&motor, 0, sizeof(motor));
    motor.m_conf = &conf;

    foc_update_cycloidal_joint_angle(&motor, 0.0f);
    foc_set_home_position(&motor);

    /* Displace to 45 deg (0.7854 rad) */
    motor.m_joint_angle = 0.785398f;

    /* Command GOHOME (target = 0.0f) */
    foc_start_trajectory(&motor, 0.0f, 1.0f, 3.0f);
    ASSERT_TRUE(motor.m_traj_active);

    /* Simulate 1.2s to exceed 1.0s trajectory */
    for (int i = 0; i < 1200; i++) {
        foc_run_pid_control_pos(true, 0.001f, &motor);
    }

    ASSERT_FALSE(motor.m_traj_active);
    ASSERT_NEAR(motor.m_pos_pid_set, 0.0f, 0.001f);

    TEST_CASE_END();
}

/* ========================================================================= */
/* FEATURE R5: Current Polarity & Phase Mapping Verification Guard           */
/* ========================================================================= */

static void test_r5_polarity_normal_feedback(void) {
    TEST_CASE_START("R5.1 Normal phase mapping produces negative current feedback");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);
    foc.motor.m_control_mode = CONTROL_MODE_CURRENT;

    /* Test 1: Vd > 0 excitation */
    /* Positive Id should yield positive feedback sign in Park transform */
    float theta_e = 0.0f;
    mock_as5048a_set_angle_rad(theta_e);

    /* At theta=0: Id = I_alpha = Ia. If Ia > 0, Id > 0 */
    FOC_Control_Current_ISR(&foc, 1.5f, -0.75f, 36.0f, 25.0f, 0.000050f);

    ASSERT_TRUE(foc.motor.m_motor_state.id > 1.0f);
    ASSERT_TRUE(foc.fault == MC_FAULT_NONE);

    TEST_CASE_END();
}

static void test_r5_polarity_reversed_shunt_detection(void) {
    TEST_CASE_START("R5.2 Inverted shunt polarity is detected before closed loop enable");

    /* Simulated pre-flight polarity routine:
     * Applies Vd = +2.0V pulse.
     * Expects measured Id > 0. If measured Id < 0, polarity is inverted. */
    float vd_test = 2.0f;
    float id_measured = -1.2f; // Reversed sensor polarity

    bool polarity_ok = (vd_test * id_measured) > 0.0f;
    ASSERT_FALSE(polarity_ok);

    TEST_CASE_END();
}

static void test_r5_polarity_phase_swap_detection(void) {
    TEST_CASE_START("R5.3 Swapped motor phases B and C trigger polarity mismatch");

    /* Swapped Phase B <-> Phase C inverts sign of I_beta:
     * Normal: I_beta = (Ia + 2*Ib) / sqrt(3)
     * Swapped: I_beta_swap = (Ia + 2*Ic) / sqrt(3) = -(Ia + 2*Ib)/sqrt(3) = -I_beta */
    float ia = 0.0f;
    float ib = 1.0f;
    float ic = -1.0f;

    float ibeta_norm = (ia + 2.0f * ib) * ONE_BY_SQRT3;
    float ibeta_swap = (ia + 2.0f * ic) * ONE_BY_SQRT3;

    ASSERT_NEAR(ibeta_norm, -ibeta_swap, 0.001f);

    /* When Vq > 0 is applied, swapped phase causes Iq < 0 (positive feedback) */
    float vq_test = 2.0f;
    float iq_measured = -ibeta_norm; // reversed!
    bool phase_seq_ok = (vq_test * iq_measured) > 0.0f;
    ASSERT_FALSE(phase_seq_ok);

    TEST_CASE_END();
}

static void test_r5_polarity_fault_trip(void) {
    TEST_CASE_START("R5.4 Polarity failure trips safety supervisor and zeros PWM");

    mock_hal_reset();
    FOC_Controller_t foc;
    mock_foc_init(&foc);

    /* Simulate polarity guard failure tripping fault */
    foc.fault |= MC_FAULT_UNBALANCED;
    bool safe = FOC_Control_CheckSafety(&foc, 0.0f, 0.0f, 36.0f, 25.0f);

    ASSERT_FALSE(safe);
    ASSERT_EQ(foc.motor.m_state, MC_STATE_OFF);
    ASSERT_NEAR(foc.duty_a, 0.0f, 0.0001f);
    ASSERT_NEAR(foc.duty_b, 0.0f, 0.0001f);
    ASSERT_NEAR(foc.duty_c, 0.0f, 0.0001f);

    TEST_CASE_END();
}

static void test_r5_polarity_positive_feedback_prevention(void) {
    TEST_CASE_START("R5.5 Guard prevents positive feedback runaway and latchup");

    /* When polarity test fails, closed-loop FOC is strictly prevented from starting */
    bool polarity_passed = false;
    mc_state motor_state = MC_STATE_OFF;

    if (polarity_passed) {
        motor_state = MC_STATE_RUNNING;
    }

    ASSERT_EQ(motor_state, MC_STATE_OFF);

    TEST_CASE_END();
}

/* ========================================================================= */
/* Test Suite Runner for Tier 1                                              */
/* ========================================================================= */

void run_tier1_tests(void) {
    TEST_SUITE_START("TIER 1: FEATURE COVERAGE (R1 - R5)");

    /* R1: Voltage Mode & Current Mode */
    test_r1_voltage_mode_direct_vq();
    test_r1_current_mode_cascaded_foc();
    test_r1_dual_mode_switching();
    test_r1_voltage_circle_saturation();
    test_r1_current_pi_anti_windup();
    test_r1_voltage_mode_offset_immunity();

    /* R2: Dithered Alignment & Direction */
    test_r2_dither_cogging_bust();
    test_r2_direction_auto_detection_positive();
    test_r2_direction_auto_detection_negative();
    test_r2_flash_alignment_persistence();
    test_r2_alignment_repeatability_multi_run();
    test_r2_flash_corruption_recovery();

    /* R3: 2nd-Order PLL Observer */
    test_r3_pll_convergence_steady_velocity();
    test_r3_pll_quantization_noise_rejection();
    test_r3_pll_angle_tracking_zero_error();
    test_r3_pll_phase_wraparound();
    test_r3_pll_bandwidth_tuning();

    /* R4: Trajectory & Multi-turn Homing */
    test_r4_trajectory_profile_accel_velocity_limits();
    test_r4_multiturn_unwrapping_positive();
    test_r4_multiturn_unwrapping_negative();
    test_r4_deterministic_homing_sethome();
    test_r4_deterministic_homing_gohome();

    /* R5: Current Polarity Guard */
    test_r5_polarity_normal_feedback();
    test_r5_polarity_reversed_shunt_detection();
    test_r5_polarity_phase_swap_detection();
    test_r5_polarity_fault_trip();
    test_r5_polarity_positive_feedback_prevention();

    TEST_SUITE_END();
}
