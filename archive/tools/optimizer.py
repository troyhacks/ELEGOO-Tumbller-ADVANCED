import numpy as np
import math
from scipy.optimize import differential_evolution
from simulator import CascadePIDController, run_simulation

def objective(params_x):
    # params_x = [kp_bal, kd_bal, kp_speed, ki_speed]
    kp_bal, kd_bal, kp_speed, ki_speed = params_x
    
    voltages = [6.5, 7.4, 8.4]
    slopes = [-3.0, 0.0, 3.0]
    offsets = [-1.0, 0.0, 1.0]
    
    total_penalty = 0.0
    survived = 0
    total_scenarios = len(voltages) * len(slopes) * len(offsets)
    
    for v in voltages:
        kp_new = kp_bal * (7.4 / v)
        kd_new = kd_bal * (7.4 / v)
        
        for slope in slopes:
            for offset in offsets:
                controller = CascadePIDController(
                    kp_bal=kp_new, kd_bal=kd_new,
                    kp_spd=kp_speed, ki_spd=ki_speed,
                    speed_scale=1.0, integral_decay=0.99,
                    target_angle=-1.15
                )
                
                # Run 8 second simulation
                stable, log_out = run_simulation(
                    controller, init_angle_deg=-1.15, max_steps=1600, noise_std=0.05,
                    v_bat=v, slope_deg=slope, push_time=1.0, push_impulse=6.0, offset_error=offset
                )
                t_arr = [row[0] for row in log_out]
                ang_arr = [row[1] for row in log_out]
                pwm_arr = [row[2] for row in log_out]
                
                if not stable or len(t_arr) < 1600:
                    # Fell over
                    total_penalty += 10000.0
                else:
                    survived += 1
                    drift = abs(ang_arr[-1] - (-1.15))
                    maxtilt = max(abs(a - (-1.15)) for a in ang_arr)
                    
                    # Calculate jitter/oscillation penalty using PWM variance and high frequency reversals
                    pwm_diff = sum(abs(pwm_arr[i] - pwm_arr[i-1]) for i in range(1, len(pwm_arr)))
                    jitter_penalty = (pwm_diff / len(pwm_arr)) * 5.0
                    
                    total_penalty += (drift * 50.0) + (maxtilt * 5.0) + jitter_penalty
                    
    # Bonus for survival rate
    survival_penalty = (total_scenarios - survived) * 20000.0
    return total_penalty + survival_penalty

if __name__ == "__main__":
    print("Running Differential Evolution Optimizer (Robustness Search)...")
    # Bounds for: kp_bal, kd_bal, kp_speed, ki_speed
    bounds = [
        (40.0, 65.0),    # kp_bal
        (0.8, 1.8),      # kd_bal
        (5.0, 15.0),     # kp_speed
        (0.01, 0.40)     # ki_speed
    ]
    
    result = differential_evolution(objective, bounds, maxiter=15, popsize=8, disp=True)
    
    print("\nOptimization Finished!")
    print("Best Parameters:")
    print(f"kp_bal:   {result.x[0]:.4f}")
    print(f"kd_bal:   {result.x[1]:.4f}")
    print(f"kp_speed: {result.x[2]:.4f}")
    print(f"ki_speed: {result.x[3]:.4f}")
    print(f"Best Score:     {result.fun:.4f}")
