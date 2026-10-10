#ifndef MOCK_PLANT_H
#define MOCK_PLANT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Physical Motor Parameters (GB8115-4 Gimbal PMSM) */
    uint8_t pole_pairs;        // 21 pole pairs
    float   r_phase;           // 2.26 Ohm
    float   l_phase;           // 0.000100 H
    float   flux_linkage;      // 0.0300 Wb
    float   inertia;           // 0.00012 kg*m^2
    float   friction_viscous;  // 0.00004 Nm/(rad/s)
    float   friction_coulomb;  // 0.025 Nm
    float   cogging_amp;       // 0.035 Nm
    float   vbus;              // 36.0 V

    /* Direction and Offset */
    int8_t  encoder_direction; // +1 or -1
    float   encoder_elec_zero; // theta_e,0 offset

    /* Dynamic States */
    float   theta_mech;        // Mechanical angle in radians [0, 2pi)
    float   omega_mech;        // Mechanical velocity (rad/s)
    float   theta_elec;        // Electrical angle in radians [-pi, +pi]
    float   omega_elec;        // Electrical velocity (rad/s)

    /* Electrical States */
    float   id;                // D-axis current (A)
    float   iq;                // Q-axis current (A)
    float   ia;                // Phase A current (A)
    float   ib;                // Phase B current (A)
    float   ic;                // Phase C current (A)

    /* Stator Voltage Applied */
    float   va, vb, vc;        // Phase voltages (V)
    float   vd, vq;            // DQ voltages (V)

    /* Torques */
    float   torque_em;         // Electromagnetic torque (Nm)
    float   torque_load;       // External disturbance/load torque (Nm)
} mock_plant_t;

void     mock_plant_init(mock_plant_t *plant, float init_angle_rad, int8_t enc_dir, float elec_zero);
void     mock_plant_set_load_torque(mock_plant_t *plant, float load_nm);
void     mock_plant_step(mock_plant_t *plant, float duty_a, float duty_b, float duty_c, float dt);
uint16_t mock_plant_get_encoder_raw(const mock_plant_t *plant);
float    mock_plant_get_encoder_rad(const mock_plant_t *plant);
void     mock_plant_get_phase_currents(const mock_plant_t *plant, float *ia, float *ib, float *ic);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_PLANT_H */
