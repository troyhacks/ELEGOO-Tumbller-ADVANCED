"""
Tumbller V1.1 — Final Verification Simulator
=============================================
새 파라미터(전압 보상 + ×0.20 속도 스케일링)의 효과를 검증.
"""
import json
import numpy as np
import matplotlib.pyplot as plt
import math
import json
from pathlib import Path
from simulator import CascadePIDController, run_simulation

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
OUTPUT_PLOT = ROOT_DIR / "telemetry" / "plots" / "voltage_gain_schedule.png"

# Load shared parameters
with open(ROOT_DIR / "robot_params.json", "r", encoding="utf-8") as f:
    PARAMS = json.load(f)

def motor_torque_gain(v_bat):
    v_ref = PARAMS["physical"]["v_ref_volts"]
    return v_bat / v_ref

def simulate_new(kp, kd, kp_speed, ki_speed, v_bat, speed_scale=None, integral_decay=None,
                 dt=0.005, t_total=8.0, push_time=1.0, push_impulse=4.0, slope_deg=3.0):
    
    if speed_scale is None:
        speed_scale = PARAMS["speed_pi"]["speed_scale"]
    if integral_decay is None:
        integral_decay = PARAMS["speed_pi"]["integral_decay"]
        
    controller = CascadePIDController(
        kp_bal=kp, kd_bal=kd,
        kp_spd=kp_speed, ki_spd=ki_speed,
        speed_scale=speed_scale, integral_decay=integral_decay,
        target_angle=-1.15
    )
    
    max_steps = int(t_total / dt)
    t_arr, ang_arr, pwm_arr = run_simulation(
        controller, init_angle_deg=0.0, max_steps=max_steps, noise_std=0.0,
        v_bat=v_bat, slope_deg=slope_deg, push_time=push_time, push_impulse=push_impulse, offset_error=0.0
    )
    
    return t_arr, ang_arr, pwm_arr

if __name__ == "__main__":
    print("=================================================================")
    print("  Tumbller V1.1 Final Verification: Old vs New Parameters")
    print("=================================================================")
    
    voltages = [6.5, 7.4, 8.4]
    labels = ["6.5V (Low)", "7.4V (Nom)", "8.4V (Full)"]
    colors = ['#e74c3c', '#2ecc71', '#3498db']
    
    fig, axes = plt.subplots(3, 2, figsize=(14, 12))
    
    print(f"\n{'Config':<35} {'V':<6} {'MaxTilt':<10} {'Drift@8s':<10} {'Verdict':<10}")
    print("-" * 72)
    
    for idx, (v, lbl) in enumerate(zip(voltages, labels)):
        # OLD: Fixed Kp=48, Kd=1.25, kp_speed=1.5, ki_speed=0.010, scale=0.02
        t_o, ang_o, pwm_o = simulate_new(48.0, 1.25, 1.5, 0.010, v, speed_scale=0.02, integral_decay=0.992)
        
        # NEW: Optimized parameters from robot_params.json
        kp_new = 48.0 * (7.4 / v)
        kd_new = 1.25 * (7.4 / v)
        
        kp_speed = PARAMS["speed_pi"]["kp_speed"]
        ki_speed = PARAMS["speed_pi"]["ki_speed"]
        speed_scale = PARAMS["speed_pi"]["speed_scale"]
        integral_decay = PARAMS["speed_pi"]["integral_decay"]
        
        t_n, ang_n, pwm_n = simulate_new(kp_new, kd_new, kp_speed, ki_speed, v, speed_scale=speed_scale, integral_decay=integral_decay)
        
        if t_o is not None:
            drift_o = abs(ang_o[-1])
            maxt_o = max(abs(a) for a in ang_o)
            verdict_o = 'FAIL' if drift_o > 2.0 else 'OK'
            axes[idx, 0].plot(t_o, ang_o, 'r--', alpha=0.6, label='Old (Fixed)')
            axes[idx, 1].plot(t_o, pwm_o, 'r--', alpha=0.4, label='Old')
        else:
            maxt_o = drift_o = 99.9
            verdict_o = 'FAIL'
            
        if t_n is not None:
            drift_n = abs(ang_n[-1])
            maxt_n = max(abs(a) for a in ang_n)
            verdict_n = 'FAIL' if drift_n > 2.0 else 'OK'
            axes[idx, 0].plot(t_n, ang_n, 'g-', linewidth=2, label='New (Robust)')
            axes[idx, 1].plot(t_n, pwm_n, 'g-', linewidth=1.5, label='New')
        else:
            maxt_n = drift_n = 99.9
            verdict_n = 'FAIL'
        
        print(f"  Old Fixed ({v:.1f}V)              {v:<6.1f} {maxt_o:<10.2f} {drift_o:<10.3f} {verdict_o}")
        print(f"  New V-Comp ({v:.1f}V)             {v:<6.1f} {maxt_n:<10.2f} {drift_n:<10.3f} {verdict_n}")
        
        axes[idx, 0].axhline(y=0, color='k', linestyle=':', alpha=0.3)
        axes[idx, 0].set_ylabel('Pitch (°)')
        axes[idx, 0].set_title(f'Push+3°Slope Recovery @ {lbl}')
        axes[idx, 0].legend(fontsize=8)
        axes[idx, 0].grid(True, alpha=0.3)
        
        axes[idx, 1].set_ylabel('PWM')
        axes[idx, 1].set_title(f'Balance PWM @ {lbl}')
        axes[idx, 1].legend(fontsize=8)
        axes[idx, 1].grid(True, alpha=0.3)
    
    axes[2, 0].set_xlabel('Time (s)')
    axes[2, 1].set_xlabel('Time (s)')
    
    plt.tight_layout()
    print(f"\n[OUTPUT] Plot: {OUTPUT_PLOT}")
    print("=" * 65)
