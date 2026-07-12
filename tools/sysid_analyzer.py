import sys
import re
import math
import numpy as np
import matplotlib.pyplot as plt

def parse_sysid_log(filepath):
    times = []
    pwms = []
    enc_lefts = []
    enc_rights = []

    with open(filepath, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            if "SYSID|t:" in line:
                try:
                    parts = line.strip().split('|')[1].split(',')
                    t_ms = int(parts[0].split(':')[1])
                    pwm = int(parts[1].split(':')[1])
                    el = int(parts[2].split(':')[1])
                    er = int(parts[3].split(':')[1])

                    times.append(t_ms / 1000.0) # seconds
                    pwms.append(pwm)
                    enc_lefts.append(el)
                    enc_rights.append(er)
                except Exception as e:
                    pass

    return np.array(times), np.array(pwms), np.array(enc_lefts), np.array(enc_rights)

def extract_deadzones_trimmed(u, velocity, t):
    """
    Trims the first 1/4 cycle and last 1/4 cycle to eliminate static initial startup
    transients, then extracts all 4 deadzone thresholds:
    1. Positive Stop PWM (+255 -> 0)
    2. Negative Breakaway PWM (0 -> -255)
    3. Negative Stop PWM (-255 -> 0)
    4. Positive Breakaway PWM (0 -> +255)
    """
    NOISE_FLOOR = 50.0 # Ticks/sec

    t_total = t[-1] - t[0] if len(t) > 0 else 3.0
    # Trim first 1/4 cycle (e.g. 0 to 0.5s) and last 1/4 cycle (e.g. 2.5s to 3.0s)
    t_start = t[0] + t_total * (1.0 / 6.0) # ~0.5s
    t_end = t[0] + t_total * (5.0 / 6.0)   # ~2.5s

    mask = (t >= t_start) & (t <= t_end)
    u_trim = u[mask]
    v_trim = velocity[mask]
    t_trim = t[mask]

    pos_stop = None
    neg_breakaway = None
    neg_stop = None
    pos_breakaway = None

    # Find key transition points in u_trim
    # 1. Section A: +255 down to 0
    # 2. Section B: 0 down to -255
    # 3. Section C: -255 up to 0
    # 4. Section D: 0 up to +255

    pos_peak_1 = np.argmax(u_trim)
    neg_peak = np.argmin(u_trim)
    pos_peak_2 = pos_peak_1 + np.argmax(u_trim[pos_peak_1:]) if pos_peak_1 < len(u_trim) else len(u_trim)-1

    # Zero crossings
    zero_crosses = np.where(np.diff(np.sign(u_trim)))[0]
    z1 = zero_crosses[0] if len(zero_crosses) > 0 else len(u_trim)//3
    z2 = zero_crosses[1] if len(zero_crosses) > 1 else 2*len(u_trim)//3

    # Section A (+255 -> 0): Find Positive Stop PWM
    for i in range(0, z1):
        if u_trim[i] > 0 and abs(v_trim[i]) <= NOISE_FLOOR:
            pos_stop = u_trim[i]
            break
    if pos_stop is None and z1 > 0:
        # Fallback: lowest PWM before zero crossing where speed is near min
        pos_stop = u_trim[z1]

    # Section B (0 -> -255): Find Negative Breakaway PWM
    for i in range(z1, neg_peak):
        if u_trim[i] < 0 and abs(v_trim[i]) > NOISE_FLOOR:
            neg_breakaway = u_trim[i]
            break

    # Section C (-255 -> 0): Find Negative Stop PWM
    for i in range(neg_peak, z2):
        if u_trim[i] < 0 and abs(v_trim[i]) <= NOISE_FLOOR:
            neg_stop = u_trim[i]
            break
    if neg_stop is None and z2 > 0:
        neg_stop = u_trim[z2]

    # Section D (0 -> +255): Find Positive Breakaway PWM
    for i in range(z2, len(u_trim)):
        if u_trim[i] > 0 and abs(v_trim[i]) > NOISE_FLOOR:
            pos_breakaway = u_trim[i]
            break

    return {
        'pos_breakaway': pos_breakaway,
        'pos_stop': pos_stop,
        'neg_breakaway': neg_breakaway,
        'neg_stop': neg_stop,
        'u_trim': u_trim,
        'v_trim': v_trim,
        't_trim': t_trim
    }

def analyze_sysid(filepath):
    t, u, el, er = parse_sysid_log(filepath)
    if len(t) < 10:
        print("Not enough SYSID data found in log.")
        return

    # Speed in Ticks/sec (200Hz loop resets enc every 5ms, telemetry logged every 10ms)
    speed_ticks_per_sec = ((el + er) / 2.0) * 200.0

    dz = extract_deadzones_trimmed(u, speed_ticks_per_sec, t)
    u_trim = dz['u_trim']
    v_trim = dz['v_trim']
    t_trim = dz['t_trim']

    plt.figure(figsize=(12, 10))
    
    # Subplot 1: Time vs PWM & Speed (Full & Trimmed region highlighted)
    plt.subplot(3, 1, 1)
    plt.plot(t, u, label='Full PWM Waveform', color='lightgrey', linestyle='--')
    plt.plot(t_trim, u_trim, label='Analyzed 1-Cycle Window (1/4 Trimmed)', color='red')
    plt.ylabel('PWM (-255 to +255)')
    plt.title('Motor System Identification (1.5 Sine Sweep: 0 -> +255 -> 0 -> -255 -> 0 -> +255 -> 0)')
    plt.grid(True)
    plt.legend(loc='upper right')

    plt.subplot(3, 1, 2)
    plt.plot(t, speed_ticks_per_sec, label='Full Velocity', color='lightgrey', linestyle='--')
    plt.plot(t_trim, v_trim, label='Analyzed Velocity (Ticks/s)', color='blue')
    plt.ylabel('Velocity (Ticks/s)')
    plt.xlabel('Time (s)')
    plt.grid(True)
    plt.legend(loc='upper right')

    # Subplot 3: PWM vs Velocity Hysteresis Plot
    plt.subplot(3, 1, 3)
    plt.plot(u_trim, v_trim, 'o-', color='purple', markersize=3, alpha=0.7, label='Hysteresis Loop')
    plt.axvline(0, color='gray', linestyle='--', alpha=0.5)
    plt.axhline(0, color='gray', linestyle='--', alpha=0.5)
    
    if dz['pos_breakaway'] is not None:
        plt.axvline(dz['pos_breakaway'], color='green', linestyle=':', label=f"+Breakaway ({dz['pos_breakaway']} PWM)")
    if dz['pos_stop'] is not None:
        plt.axvline(dz['pos_stop'], color='darkgreen', linestyle='--', label=f"+Stop ({dz['pos_stop']} PWM)")
    if dz['neg_breakaway'] is not None:
        plt.axvline(dz['neg_breakaway'], color='orange', linestyle=':', label=f"-Breakaway ({dz['neg_breakaway']} PWM)")
    if dz['neg_stop'] is not None:
        plt.axvline(dz['neg_stop'], color='red', linestyle='--', label=f"-Stop ({dz['neg_stop']} PWM)")

    plt.xlabel('Input PWM (-255 to +255)')
    plt.ylabel('Measured Velocity (Ticks/s)')
    plt.title('Motor Hysteresis & 4-Quadrant Deadzone Boundaries')
    plt.grid(True)
    plt.legend()

    plt.tight_layout()
    from pathlib import Path
    ROOT_DIR = Path(__file__).resolve().parent.parent
    plot_path = ROOT_DIR / "telemetry" / "plots" / "sysid_result.png"
    plt.savefig(plot_path)
    print(f"Saved plot to {plot_path}")
    
    print("\n" + "="*55)
    print("      TRIMMED MOTOR SYSTEM IDENTIFICATION RESULTS")
    print("="*55)
    
    max_pwm = np.max(np.abs(u_trim))
    max_spd = np.max(np.abs(v_trim))
    if max_pwm > 0:
        print(f"• Steady-State Gain (K_e)       : {max_spd / max_pwm:.2f} Ticks/sec per PWM")

    # Phase delay estimation (cross-correlation)
    u_norm = u_trim / max_pwm if max_pwm > 0 else u_trim
    spd_norm = v_trim / max_spd if max_spd > 0 else v_trim
    corr = np.correlate(u_norm, spd_norm, mode='full')
    shift = np.argmax(corr) - (len(u_trim) - 1)
    
    dt = np.mean(np.diff(t_trim))
    delay_s = abs(shift) * dt
    print(f"• Phase Delay / Time Constant   : {delay_s*1000:.1f} ms")

    print("\n[COMPLETE 4-QUADRANT DEADZONE BOUNDARIES]")
    print(f" 1. Positive Breakaway (Accel 0->+255) : {dz['pos_breakaway']} PWM")
    print(f" 2. Positive Stop      (Decel +255->0) : {dz['pos_stop']} PWM")
    print(f" 3. Negative Breakaway (Accel 0->-255) : {dz['neg_breakaway']} PWM")
    print(f" 4. Negative Stop      (Decel -255->0) : {dz['neg_stop']} PWM")
    print("="*55)

if __name__ == "__main__":
    from pathlib import Path
    ROOT_DIR = Path(__file__).resolve().parent.parent
    log_file = ROOT_DIR / "telemetry" / "logs" / "log"
    if len(sys.argv) > 1:
        log_file = Path(sys.argv[1])
    analyze_sysid(log_file)
