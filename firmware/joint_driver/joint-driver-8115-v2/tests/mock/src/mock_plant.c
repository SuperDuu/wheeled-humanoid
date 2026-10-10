#include "mock_plant.h"
#include <math.h>

#define TWO_PI (2.0f * (float)M_PI)
#define ONE_BY_SQRT3 (0.57735026919f)
#define SQRT3_BY_2   (0.86602540378f)

void mock_plant_init(mock_plant_t *plant, float init_angle_rad, int8_t enc_dir, float elec_zero) {
    if (!plant) return;

    plant->pole_pairs       = 21;
    plant->r_phase          = 2.26f;
    plant->l_phase          = 0.000100f;
    plant->flux_linkage     = 0.0300f;
    plant->inertia          = 0.00012f;
    plant->friction_viscous = 0.00004f;
    plant->friction_coulomb = 0.025f;
    plant->cogging_amp      = 0.035f;
    plant->vbus             = 36.0f;

    plant->encoder_direction = (enc_dir == -1) ? -1 : 1;
    plant->encoder_elec_zero = elec_zero;

    while (init_angle_rad < 0.0f) init_angle_rad += TWO_PI;
    while (init_angle_rad >= TWO_PI) init_angle_rad -= TWO_PI;

    plant->theta_mech = init_angle_rad;
    plant->omega_mech = 0.0f;
    plant->theta_elec = (float)plant->pole_pairs * plant->theta_mech;
    while (plant->theta_elec < -(float)M_PI) plant->theta_elec += TWO_PI;
    while (plant->theta_elec > (float)M_PI) plant->theta_elec -= TWO_PI;
    plant->omega_elec = 0.0f;

    plant->id = 0.0f;
    plant->iq = 0.0f;
    plant->ia = 0.0f;
    plant->ib = 0.0f;
    plant->ic = 0.0f;

    plant->va = plant->vb = plant->vc = 0.0f;
    plant->vd = plant->vq = 0.0f;
    plant->torque_em   = 0.0f;
    plant->torque_load = 0.0f;
}

void mock_plant_set_load_torque(mock_plant_t *plant, float load_nm) {
    if (plant) plant->torque_load = load_nm;
}

void mock_plant_step(mock_plant_t *plant, float duty_a, float duty_b, float duty_c, float dt) {
    if (!plant || dt <= 0.0f) return;

    /* Clamp duty cycles */
    if (duty_a < 0.0f) { duty_a = 0.0f; }
    if (duty_a > 1.0f) { duty_a = 1.0f; }
    if (duty_b < 0.0f) { duty_b = 0.0f; }
    if (duty_b > 1.0f) { duty_b = 1.0f; }
    if (duty_c < 0.0f) { duty_c = 0.0f; }
    if (duty_c > 1.0f) { duty_c = 1.0f; }

    /* Phase-to-Neutral voltages */
    float va_dc = duty_a * plant->vbus;
    float vb_dc = duty_b * plant->vbus;
    float vc_dc = duty_c * plant->vbus;
    float v_neutral = (va_dc + vb_dc + vc_dc) / 3.0f;

    plant->va = va_dc - v_neutral;
    plant->vb = vb_dc - v_neutral;
    plant->vc = vc_dc - v_neutral;

    /* Clarke Transform */
    float v_alpha = plant->va;
    float v_beta  = (plant->vb - plant->vc) * ONE_BY_SQRT3;

    const int n_sub = 5;
    float dt_sub = dt / (float)n_sub;

    for (int sub = 0; sub < n_sub; sub++) {
        /* Park Transform */
        float sin_e = sinf(plant->theta_elec);
        float cos_e = cosf(plant->theta_elec);

        plant->vd =  cos_e * v_alpha + sin_e * v_beta;
        plant->vq = -sin_e * v_alpha + cos_e * v_beta;

        /* Electrical differential equations (L di/dt = v - R*i - BEMF) */
        float did_dt = (plant->vd - plant->r_phase * plant->id + plant->omega_elec * plant->l_phase * plant->iq) / plant->l_phase;
        float diq_dt = (plant->vq - plant->r_phase * plant->iq - plant->omega_elec * (plant->l_phase * plant->id + plant->flux_linkage)) / plant->l_phase;

        plant->id += did_dt * dt_sub;
        plant->iq += diq_dt * dt_sub;

        /* Current saturation clamp */
        if (plant->id > 35.0f) { plant->id = 35.0f; }
        if (plant->id < -35.0f) { plant->id = -35.0f; }
        if (plant->iq > 35.0f) { plant->iq = 35.0f; }
        if (plant->iq < -35.0f) { plant->iq = -35.0f; }

        /* Electromagnetic torque */
        plant->torque_em = 1.5f * (float)plant->pole_pairs * plant->flux_linkage * plant->iq;

        /* Friction and cogging torque */
        float t_cog = plant->cogging_amp * sinf(2.0f * (float)plant->pole_pairs * plant->theta_mech);
        float t_fric = plant->friction_coulomb * tanhf(plant->omega_mech / 0.05f) + plant->friction_viscous * plant->omega_mech;

        /* Net torque on rotor shaft */
        float t_net = plant->torque_em - plant->torque_load - t_cog - t_fric;

        /* Mechanical differential equations */
        float domega_dt = t_net / plant->inertia;
        plant->omega_mech += domega_dt * dt_sub;
        plant->theta_mech += plant->omega_mech * dt_sub;

        /* Wrap mechanical angle [0, 2pi) */
        while (plant->theta_mech < 0.0f) plant->theta_mech += TWO_PI;
        while (plant->theta_mech >= TWO_PI) plant->theta_mech -= TWO_PI;

        /* Update electrical states */
        plant->omega_elec = (float)plant->pole_pairs * plant->omega_mech;
        plant->theta_elec = (float)plant->pole_pairs * plant->theta_mech;
        while (plant->theta_elec < -(float)M_PI) plant->theta_elec += TWO_PI;
        while (plant->theta_elec > (float)M_PI) plant->theta_elec -= TWO_PI;
    }

    /* Inverse Park and Clarke for phase current reconstruction */
    float sin_e_final = sinf(plant->theta_elec);
    float cos_e_final = cosf(plant->theta_elec);
    float i_alpha = cos_e_final * plant->id - sin_e_final * plant->iq;
    float i_beta  = sin_e_final * plant->id + cos_e_final * plant->iq;

    plant->ia = i_alpha;
    plant->ib = -0.5f * i_alpha + SQRT3_BY_2 * i_beta;
    plant->ic = -plant->ia - plant->ib;
}

uint16_t mock_plant_get_encoder_raw(const mock_plant_t *plant) {
    if (!plant) return 0;
    float enc_angle = plant->theta_mech;
    if (plant->encoder_direction == -1) {
        enc_angle = TWO_PI - enc_angle;
        if (enc_angle >= TWO_PI) enc_angle -= TWO_PI;
    }
    uint32_t counts = (uint32_t)roundf((enc_angle / TWO_PI) * 16384.0f);
    if (counts >= 16384) counts = 0;
    return (uint16_t)counts;
}

float mock_plant_get_encoder_rad(const mock_plant_t *plant) {
    if (!plant) return 0.0f;
    float enc_angle = plant->theta_mech;
    if (plant->encoder_direction == -1) {
        enc_angle = TWO_PI - enc_angle;
        if (enc_angle >= TWO_PI) enc_angle -= TWO_PI;
    }
    return enc_angle;
}

void mock_plant_get_phase_currents(const mock_plant_t *plant, float *ia, float *ib, float *ic) {
    if (!plant) return;
    if (ia) *ia = plant->ia;
    if (ib) *ib = plant->ib;
    if (ic) *ic = plant->ic;
}
