"""
simulator.py
Tumbller V1.1 2W-TWIP Balancing Robot Unified Physics & Control Simulator
Combines physical dynamics (GA37-520 DC Motors, CoM, Friction, Backlash) with
Cascade PID and LADRC (Linear Active Disturbance Rejection Control) simulators.
"""

import math
import random
import numpy as np
from pathlib import Path

# =====================================================================
# 1. Physical Parameters of Tumbller V1.1 (GA37-520 & Chassis)
# =====================================================================
M_TOTAL = 0.785       # Total mass = 785g
R_WHEEL = 0.03375     # Wheel radius = 33.75mm (67.5mm diameter)

M_MOTORS = 0.300      # 2x GA37-520 DC Geared Motors (~300g)
M_WHEELS = 0.090      # Wheels mass (~90g)
M_UPPER_CHASSIS = M_TOTAL - M_MOTORS - M_WHEELS # Upper structure mass (~395g)

H_CHASSIS = 0.115     # 115mm height
D_CHASSIS = 0.120     # 120mm depth

# Calculated Center of Mass (CoM) height L_COM from wheel axis
L_COM = ((M_UPPER_CHASSIS * (H_CHASSIS / 2.0)) + (M_MOTORS * 0.015)) / M_TOTAL # ~ 0.033m (3.3cm)
G = 9.81

# Body Inertia around CoM
I_BODY = (1.0 / 12.0) * M_UPPER_CHASSIS * (D_CHASSIS**2 + H_CHASSIS**2) + M_UPPER_CHASSIS * ((H_CHASSIS/2.0 - L_COM)**2)
I_WHEEL = 0.5 * M_WHEELS * (R_WHEEL ** 2)

# Motor Dynamics Specs (Identified via SYSID)
# Ke = 11.82 Ticks/s/PWM -> Max speed ~26.3 rad/s (250 RPM) at 255 PWM
# Assuming stall torque ~0.2 Nm for GA37-520 at 7.4V
MAX_PWM = 255.0
TORQUE_PER_PWM = 0.0008  # Stall torque scale (~0.2 Nm at 255 PWM)
MOTOR_BACK_EMF = 0.0076  # Damping (0.2 Nm / 26.3 rad/s)
MOTOR_DEADZONE = 4.0     # Mechanical deadzone from in-air sysid (PWM)
DT = 0.005               # 200Hz (5ms)

import json

def load_default_params():
    try:
        with open(Path(__file__).resolve().parent.parent / "robot_params.json", "r", encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return None

# =====================================================================
# 2. Controllers (Cascade PID & LADRC)
# =====================================================================
class CascadePIDController:
    """Production Cascade PID Controller matching C++ implementation."""
    def __init__(self, kp_bal=None, kd_bal=None, kp_spd=None, ki_spd=None, target_angle=None, speed_scale=None, integral_decay=None, speed_target=0.0):
        defaults = load_default_params()

        self.kp_bal = kp_bal if kp_bal is not None else (defaults["balance_pid"]["kp_balance"] if defaults else 55.0)
        self.kd_bal = kd_bal if kd_bal is not None else (defaults["balance_pid"]["kd_balance"] if defaults else 1.10)
        self.kp_spd = kp_spd if kp_spd is not None else (defaults["speed_pi"]["kp_speed"] if defaults else 10.0)
        self.ki_spd = ki_spd if ki_spd is not None else (defaults["speed_pi"]["ki_speed"] if defaults else 0.26)
        self.target_angle = target_angle if target_angle is not None else (defaults["balance_pid"]["target_angle_deg"] if defaults else -1.15)
        self.dead_band_deg = defaults["balance_pid"]["dead_band_deg"] if defaults else 0.5

        self.speed_scale = speed_scale if speed_scale is not None else (defaults["speed_pi"]["speed_scale"] if defaults else 1.0)
        self.integral_decay = integral_decay if integral_decay is not None else 0.99
        self.speed_deadband = defaults["speed_pi"]["speed_deadband"] if defaults else 0.05
        self.speed_setpoint_rate = defaults["speed_pi"].get("speed_setpoint_rate", 8.0) if defaults else 8.0
        self.max_speed_pwm = defaults["speed_pi"].get("max_speed_pwm", 200.0) if defaults else 200.0

        self.speed_target = speed_target
        self.ramped_speed_target = 0.0
        self.speed_filter = 0.0
        self.speed_integral = 0.0

    def reset(self):
        self.speed_filter = 0.0
        self.speed_integral = 0.0
        self.ramped_speed_target = 0.0

    def compute(self, current_angle_deg, gyro_x_degs, encoder_speed=0.0):
        # Outer Speed Loop (25Hz decoupled from 200Hz)
        if not hasattr(self, 'speed_loop_counter'):
            self.speed_loop_counter = 0
            self.accumulated_ws = 0.0
            self.speed_pwm = 0.0

        self.accumulated_ws += encoder_speed
        self.speed_loop_counter += 1

        if self.speed_loop_counter >= 8: # 200Hz / 8 = 25Hz
            raw_speed = self.accumulated_ws / 8.0
            self.accumulated_ws = 0.0
            self.speed_loop_counter = 0

            # 25Hz EMA Filter (0.7 / 0.3)
            self.speed_filter = (self.speed_filter * 0.7) + (raw_speed * 0.3)

            # Apply Deadband
            if abs(self.speed_filter) < self.speed_deadband:
                self.speed_filter = 0.0

            # Ramped setpoint (matches the firmware): a new command must not
            # slam the loop with a full-scale step.
            step = self.speed_setpoint_rate
            delta = self.speed_target - self.ramped_speed_target
            delta = max(-step, min(step, delta))
            self.ramped_speed_target += delta

            # Integral with exactly 0.99 decay
            speed_err = self.speed_filter - self.ramped_speed_target
            self.speed_integral = (self.speed_integral * self.integral_decay) + speed_err
            self.speed_integral = np.clip(self.speed_integral, -3000, 3000)

            # PI Output - the P term acts on the MEASURED speed, the target only
            # enters through the integral (manufacturer layout). Putting the
            # target into the P term as well adds a constant -kp*target
            # offset that saturates the drive and starves the balance loop.
            self.speed_pwm = (self.kp_spd * self.speed_filter) + (self.ki_spd * self.speed_integral)

            # The outer loop may never take the whole drive.
            self.speed_pwm = max(-self.max_speed_pwm, min(self.max_speed_pwm, self.speed_pwm))

        # 2. Balance PD Loop
        angle_err = current_angle_deg - self.target_angle
        
        # Soft Deadband with Gyro bypass
        if self.dead_band_deg > 0.001:
            if -self.dead_band_deg < angle_err < self.dead_band_deg:
                k_bypass = np.clip(abs(gyro_x_degs) / 60.0, 0.0, 1.0)
                deadbanded_error = angle_err * (abs(angle_err) / self.dead_band_deg)
                angle_err = (deadbanded_error * (1.0 - k_bypass)) + (angle_err * k_bypass)
        
        balance_output = (self.kp_bal * angle_err) + (self.kd_bal * gyro_x_degs)

        # 3. Superposition
        pwm_total = balance_output + self.speed_pwm

        return max(-MAX_PWM, min(MAX_PWM, pwm_total))


class LADRCController:
    """Linear Active Disturbance Rejection Controller (3rd Order LESO)."""
    def __init__(self, b0=3.0, wc=15.0, wo_factor=3.0, z3_limit=1000.0, target_angle=-1.3):
        self.b0 = b0
        self.wc = wc
        self.wo = wc * wo_factor
        self.target_angle = target_angle

        self.beta1 = 3.0 * self.wo
        self.beta2 = 3.0 * (self.wo ** 2)
        self.beta3 = self.wo ** 3

        self.kp_adrc = self.wc ** 2
        self.kd_adrc = 2.0 * self.wc

        self.z1 = 0.0
        self.z2 = 0.0
        self.z3 = 0.0
        self.z3_limit = z3_limit
        self.last_u = 0.0

    def reset(self, init_angle=0.0):
        self.z1 = init_angle
        self.z2 = 0.0
        self.z3 = 0.0
        self.last_u = 0.0

    def compute(self, current_angle_deg, dt_val=0.005):
        e = self.z1 - current_angle_deg
        self.z1 += (self.z2 - self.beta1 * e) * dt_val
        self.z2 += (self.z3 - self.beta2 * e + self.b0 * self.last_u) * dt_val

        self.z3 += (-self.beta3 * e) * dt_val
        self.z3 = max(-self.z3_limit, min(self.z3_limit, self.z3))

        e0 = self.target_angle - self.z1
        u0 = self.kp_adrc * e0 - self.kd_adrc * self.z2

        u = (u0 - self.z3) / self.b0
        balance_output = -u
        balance_output = max(-255.0, min(255.0, balance_output))

        self.last_u = balance_output
        return balance_output

# =====================================================================
# 3. Physics Simulation Engine
# =====================================================================
def step_physics(state, pwm_output, dt_val, v_bat=7.4, slope_rad=0.0, tau_ext=0.0):
    x_pos, v_lin, theta, theta_dot = state

    # Scale max torque by voltage
    v_ref = 7.4
    voltage_scale = v_bat / v_ref
    eff_max_torque = TORQUE_PER_PWM * MAX_PWM * voltage_scale

    pwm_clamped = max(-255.0, min(255.0, pwm_output))
    eff_pwm = 0.0
    if abs(pwm_clamped) > MOTOR_DEADZONE:
        eff_pwm = pwm_clamped - math.copysign(MOTOR_DEADZONE, pwm_clamped)

    wheel_w = (v_lin / R_WHEEL) - theta_dot
    motor_torque = (eff_pwm / MAX_PWM) * eff_max_torque - (MOTOR_BACK_EMF * wheel_w)
    f_drive = motor_torque / R_WHEEL

    m11 = M_TOTAL + (2.0 * I_WHEEL / (R_WHEEL ** 2))
    m12 = (M_UPPER_CHASSIS + M_MOTORS) * L_COM * math.cos(theta - slope_rad)
    m21 = m12
    m22 = I_BODY + (M_UPPER_CHASSIS + M_MOTORS) * (L_COM ** 2)

    # Gravity acts differently on slope, external impulse tau_ext is added to b2
    b1 = f_drive + (M_UPPER_CHASSIS + M_MOTORS) * L_COM * (theta_dot ** 2) * math.sin(theta - slope_rad) - M_TOTAL * G * math.sin(slope_rad)
    b2 = -motor_torque + tau_ext + (M_UPPER_CHASSIS + M_MOTORS) * G * L_COM * math.sin(theta - slope_rad)

    det = m11 * m22 - m12 * m21
    a_lin = (b1 * m22 - b2 * m12) / det
    theta_ddot = (m11 * b2 - m21 * b1) / det

    v_lin_next = v_lin + a_lin * dt_val
    x_pos_next = x_pos + v_lin_next * dt_val
    theta_dot_next = theta_dot + theta_ddot * dt_val
    theta_next = theta + theta_dot_next * dt_val

    return [x_pos_next, v_lin_next, theta_next, theta_dot_next]

def run_simulation(controller, init_angle_deg=5.0, max_steps=800, noise_std=0.10, 
                   v_bat=7.4, slope_deg=0.0, push_time=-1.0, push_impulse=0.0, offset_error=0.0):
    state = [0.0, 0.0, math.radians(init_angle_deg), 0.0]
    random.seed(42)
    log = []
    
    slope_rad = math.radians(slope_deg)

    for step in range(max_steps):
        t = step * DT
        
        tau_ext = push_impulse * 0.01 if abs(t - push_time) < 0.05 else 0.0
        
        true_angle_deg = math.degrees(state[2])
        gyro_x_degs = math.degrees(state[3])

        # meas_angle_deg includes true angle, noise, and systematic offset error!
        meas_angle_deg = true_angle_deg + random.gauss(0, noise_std) + offset_error
        if isinstance(controller, CascadePIDController):
            pwm = controller.compute(meas_angle_deg, gyro_x_degs, encoder_speed=state[1]*10.0)
        else:
            pwm = controller.compute(meas_angle_deg, dt_val=DT)

        log.append({
            't': t,
            'true_angle': true_angle_deg,
            'meas_angle': meas_angle_deg,
            'pwm': pwm
        })

        state = step_physics(state, pwm, DT, v_bat=v_bat, slope_rad=slope_rad, tau_ext=tau_ext)

        if abs(true_angle_deg) > 25.0:
            break

    t_arr = [row['t'] for row in log]
    ang_arr = [row['true_angle'] for row in log]
    pwm_arr = [row['pwm'] for row in log]
    
    stable = (abs(ang_arr[-1]) < 25.0) if len(ang_arr) > 0 else False
    log_out = list(zip(t_arr, ang_arr, pwm_arr))
    return stable, log_out


# =====================================================================
# 4. Main Entry Point
# =====================================================================
if __name__ == "__main__":
    print("=" * 65)
    print("  Tumbller V1.1 Unified Physical & Controller Simulator")
    print(f"  Chassis CoM Height: {L_COM*1000:.1f} mm | Wheel Radius: {R_WHEEL*1000:.1f} mm")
    print("=" * 65)

    # 1. Cascade PID Simulation
    pid = CascadePIDController(kp_bal=55.0, kd_bal=1.10, kp_spd=10.0, ki_spd=0.26, target_angle=-1.15)
    stable_pid, log_pid = run_simulation(pid, init_angle_deg=5.0)

    settling_pid = 999.0
    for entry in log_pid:
        if abs(entry[1] - (-1.15)) < 0.2:
            settling_pid = entry[0]
            break

    print(f"\n[Cascade PID] Stable: {stable_pid} | Settling Time: {settling_pid:.3f} s | Final Angle: {log_pid[-1][1]:.2f}°")

    # 2. LADRC Simulation
    ladrc = LADRCController(b0=3.0, wc=15.0, wo_factor=3.0, z3_limit=1000.0, target_angle=-1.3)
    ladrc.reset(5.0)
    ok_ladrc, log_ladrc = run_simulation(ladrc, init_angle_deg=5.0)

    settling_ladrc = 999.0
    for entry in log_ladrc:
        if abs(entry[1] - (-1.3)) < 0.2:
            settling_ladrc = entry[0]
            break

    print(f"[LADRC Controller] Stable: {ok_ladrc} | Settling Time: {settling_ladrc:.3f} s | Final Angle: {log_ladrc[-1][1]:.2f}°")
    print("=" * 65)
