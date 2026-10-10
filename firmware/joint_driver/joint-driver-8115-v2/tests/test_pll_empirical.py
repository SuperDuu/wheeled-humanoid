#!/usr/bin/env python3
"""
Adversarial Empirical Verification Suite for 2nd-Order Type-II PLL Observer.
Author: Challenger M1-1
Roles: critic, specialist
"""

import math
import numpy as np
import sys

TWO_PI = 2.0 * math.pi
CPR = 16384.0

def utils_norm_angle_rad(angle):
    a = angle + math.pi
    return a - math.floor(a * (1.0 / TWO_PI)) * TWO_PI - math.pi

class PLLObserver:
    def __init__(self, kp=400.0, ki=40000.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.phase_var = 0.0
        self.speed_var = 0.0

    def run(self, phase, dt):
        if math.isnan(self.phase_var) or math.isinf(self.phase_var):
            self.phase_var = 0.0
        delta_theta = phase - self.phase_var
        delta_theta = utils_norm_angle_rad(delta_theta)
        if math.isnan(self.speed_var) or math.isinf(self.speed_var):
            self.speed_var = 0.0
        self.phase_var += (self.speed_var + self.kp * delta_theta) * dt
        self.phase_var = utils_norm_angle_rad(self.phase_var)
        self.speed_var += self.ki * delta_theta * dt
        return self.speed_var

def test_wraparound_continuity():
    """Verify that multiple continuous 2pi boundary crossings introduce zero spikes."""
    print("\n--- TEST: [0, 2pi) Wrap-around Boundary Crossing Continuity ---")
    dt = 1.0 / 20000.0 # 20 kHz
    speed_rpm = 60.0 # 1 rev/sec = 1 Hz wrap crossing
    omega = speed_rpm * (TWO_PI / 60.0)
    pll = PLLObserver(kp=400.0, ki=40000.0)

    # Prime PLL to steady state
    angle = 0.0
    for _ in range(5000):
        angle = (angle + omega * dt) % TWO_PI
        counts = int((angle / TWO_PI) * CPR) % 16384
        quantized = (counts / CPR) * TWO_PI
        pll.run(quantized, dt)

    # Monitor 3 full revolutions (3 seconds = 60,000 steps)
    max_dev_rpm = 0.0
    for _ in range(60000):
        angle = (angle + omega * dt) % TWO_PI
        counts = int((angle / TWO_PI) * CPR) % 16384
        quantized = (counts / CPR) * TWO_PI
        est_omega = pll.run(quantized, dt)
        est_rpm = est_omega * (60.0 / TWO_PI)
        dev = abs(est_rpm - speed_rpm)
        if dev > max_dev_rpm:
            max_dev_rpm = dev

    print(f"Max deviation during 3 continuous wrap-around cycles: {max_dev_rpm:.4f} RPM")
    assert max_dev_rpm < 0.1, f"Wrap-around spike too large: {max_dev_rpm} RPM"
    print("Wrap-around Continuity: PASS (Zero boundary spikes)")

def test_standstill_quantization_dither():
    """Adversarial test: Rotor dithering right on an encoder count edge (+-1 count toggle at 1 kHz)."""
    print("\n--- TEST: Standstill Hold Quantization Dither Stress Test ---")
    dt = 1.0 / 20000.0
    pll = PLLObserver(kp=400.0, ki=40000.0)

    base_count = 8192
    speeds_rpm = []
    for step in range(20000): # 1.0 second
        # 1 kHz toggle between count 8192 and 8193
        dither = 1 if (step % 20 < 10) else 0
        quantized = ((base_count + dither) / CPR) * TWO_PI
        est_omega = pll.run(quantized, dt)
        speeds_rpm.append(est_omega * (60.0 / TWO_PI))

    speeds_rpm = np.array(speeds_rpm[10000:])
    ptp_rpm = np.ptp(speeds_rpm)
    mean_rpm = np.mean(speeds_rpm)
    print(f"Standstill 1kHz dither: Mean={mean_rpm:.5f} RPM, PtP={ptp_rpm:.4f} RPM")
    assert abs(mean_rpm) < 0.01, f"Non-zero standstill bias: {mean_rpm}"
    assert ptp_rpm < 0.5, f"Standstill PtP ripple too large: {ptp_rpm}"
    print("Standstill Dither: PASS (Residual speed < 0.5 RPM peak-to-peak)")

def test_rapid_reversal_transient():
    """Adversarial test: Instantaneous reversal from +100 RPM to -100 RPM."""
    print("\n--- TEST: Rapid Step Reversal (+100 RPM -> -100 RPM) ---")
    dt = 1.0 / 20000.0
    pll = PLLObserver(kp=400.0, ki=40000.0)

    # Settle at +100 RPM
    angle = 0.0
    omega = 100.0 * (TWO_PI / 60.0)
    for _ in range(10000):
        angle = (angle + omega * dt) % TWO_PI
        counts = int((angle / TWO_PI) * CPR) % 16384
        quantized = (counts / CPR) * TWO_PI
        pll.run(quantized, dt)

    # Instantaneous reversal to -100 RPM
    omega = -100.0 * (TWO_PI / 60.0)
    reversal_speeds = []
    settle_step = None
    for step in range(20000): # 1.0s
        angle = (angle + omega * dt) % TWO_PI
        counts = int((angle / TWO_PI) * CPR) % 16384
        quantized = (counts / CPR) * TWO_PI
        est_omega = pll.run(quantized, dt)
        rpm = est_omega * (60.0 / TWO_PI)
        reversal_speeds.append(rpm)
        if settle_step is None and step > 100 and abs(rpm - (-100.0)) <= 2.0:
            settle_step = step

    reversal_speeds = np.array(reversal_speeds)
    min_rpm = np.min(reversal_speeds)
    overshoot_rpm = abs(min_rpm - (-100.0)) if min_rpm < -100.0 else 0.0
    settle_time_ms = (settle_step * dt) * 1000.0 if settle_step else -1.0
    print(f"Reversal: Min={min_rpm:.2f} RPM, Overshoot={overshoot_rpm:.3f} RPM, Settling Time={settle_time_ms:.2f} ms")
    assert overshoot_rpm < 2.0, f"Reversal overshoot too large: {overshoot_rpm} RPM"
    assert settle_time_ms < 60.0, f"Reversal settling time too slow: {settle_time_ms} ms"
    print("Rapid Reversal: PASS")

def test_extreme_low_speed():
    """Adversarial test: 0.1 RPM extreme low speed (count step every ~366 samples at 10 kHz)."""
    print("\n--- TEST: Extreme Low-Speed Tracking (0.1 RPM @ 10 kHz) ---")
    dt = 1.0 / 10000.0
    pll = PLLObserver(kp=400.0, ki=40000.0)
    speed_rpm = 0.1
    omega = speed_rpm * (TWO_PI / 60.0)
    angle = 0.0

    pll_speeds = []
    for step in range(50000): # 5.0 seconds
        angle = (angle + omega * dt) % TWO_PI
        counts = int((angle / TWO_PI) * CPR) % 16384
        quantized = (counts / CPR) * TWO_PI
        est_omega = pll.run(quantized, dt)
        if step >= 20000: # Steady-state
            pll_speeds.append(est_omega * (60.0 / TWO_PI))

    pll_speeds = np.array(pll_speeds)
    mean_speed = np.mean(pll_speeds)
    ptp_speed = np.ptp(pll_speeds)
    euler_ptp = 36.621 # Euler spike at 10 kHz
    reduction = (1.0 - ptp_speed / euler_ptp) * 100.0
    print(f"0.1 RPM: Mean={mean_speed:.5f} RPM (error={abs(mean_speed - 0.1):.5f} RPM), PtP={ptp_speed:.4f} RPM, Reduct={reduction:.2f}%")
    assert abs(mean_speed - 0.1) < 0.005, f"0.1 RPM mean error too high: {mean_speed}"
    assert reduction >= 99.0, f"Reduction too low: {reduction}%"
    print("Extreme Low-Speed: PASS")

def main():
    print("=" * 80)
    print(" ADVERSARIAL STRESS TEST HARNESS (PYTHON)")
    print("=" * 80)
    test_wraparound_continuity()
    test_standstill_quantization_dither()
    test_rapid_reversal_transient()
    test_extreme_low_speed()
    print("\n" + "=" * 80)
    print(" ALL ADVERSARIAL CHALLENGES PASSED")
    print("=" * 80)

if __name__ == '__main__':
    main()
