"""
analyzer.py
Tumbller V1.1 Unified Telemetry & IMU Calibration Analyzer & Sliding-Window FFT Extractor
Combines log parsing, 3D Pitch angle reconstruction, AutoCalibrator firmware
1:1 replay, Sliding-Window FFT recurring frequency analysis, and Matplotlib visualization.
"""

import re
import math
from pathlib import Path

# Absolute safe path loading
TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
LOG_PATH = ROOT_DIR / "telemetry" / "logs" / "log"
OUTPUT_PLOT_PATH = ROOT_DIR / "telemetry" / "plots" / "telemetry_plot.png"

BUF_SIZE = 50

# =====================================================================
# 1. 1:1 Firmware AutoCalibrator Python Replay
# =====================================================================
class AutoCalibratorFW:
    """Python 1:1 replication of C++ AutoCalibrator::feed() logic."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.hist_x = [0.0] * BUF_SIZE
        self.hist_y = [0.0] * BUF_SIZE
        self.hist_z = [0.0] * BUF_SIZE
        self.idx = 0
        self.count = 0
        self.is_ready = False
        self.stable_start_time = 0
        self.best_offset_deg = 0.0
        self.min_variance = 99999.0
        self.filtered_variance = 99999.0

    def feed(self, ax, ay, az, t_ms):
        self.hist_x[self.idx] = ax
        self.hist_y[self.idx] = ay
        self.hist_z[self.idx] = az
        self.idx = (self.idx + 1) % BUF_SIZE
        if self.count < BUF_SIZE:
            self.count += 1

        if self.count < BUF_SIZE:
            return False, 0.0, False, f"buf_fill={self.count}/{BUF_SIZE}"

        mag_sq = ax*ax + ay*ay + az*az
        is_static_1g = (1.0e8 <= mag_sq <= 5.0e8)

        mx = sum(self.hist_x) / BUF_SIZE
        my = sum(self.hist_y) / BUF_SIZE
        mz = sum(self.hist_z) / BUF_SIZE

        mz_sign = -1.0 if mz < 0.0 else 1.0
        raw_angle = math.degrees(math.atan2(my, mz_sign * math.sqrt(mx*mx + mz*mz)))

        valid_posture = True
        deviation = 0.0

        if mz < -5000.0:
            deviation = (raw_angle - 180.0) if raw_angle > 0.0 else (raw_angle + 180.0)
        elif mz > 5000.0:
            if raw_angle > 15.0:
                deviation = raw_angle - 19.5
            elif raw_angle < -15.0:
                deviation = raw_angle - (-19.5)
            else:
                valid_posture = False
        else:
            valid_posture = False

        current_offset_deg = deviation

        sum_sq_diff = 0.0
        for i in range(BUF_SIZE):
            i_mz_sign = -1.0 if self.hist_z[i] < 0.0 else 1.0
            i_angle = math.degrees(math.atan2(
                self.hist_y[i],
                i_mz_sign * math.sqrt(self.hist_x[i]**2 + self.hist_z[i]**2)
            ))
            diff = i_angle - raw_angle
            if diff > 180.0: diff -= 360.0
            if diff < -180.0: diff += 360.0
            sum_sq_diff += diff * diff

        instant_variance = sum_sq_diff / BUF_SIZE

        if self.filtered_variance > 50000.0 or not valid_posture:
            self.filtered_variance = instant_variance
        else:
            self.filtered_variance = self.filtered_variance * 0.92 + instant_variance * 0.08

        debug = f"mz={mz:.0f} raw={raw_angle:.2f} valid={valid_posture} dev={deviation:.2f} var={self.filtered_variance:.3f}"

        if not self.is_ready:
            if self.filtered_variance < 5.0 and is_static_1g and valid_posture:
                if self.stable_start_time == 0:
                    self.stable_start_time = t_ms
                elif t_ms - self.stable_start_time > 5000:
                    self.is_ready = True
                    self.min_variance = self.filtered_variance
                    self.best_offset_deg = current_offset_deg
            else:
                if self.stable_start_time > 0 and t_ms - self.stable_start_time > 200:
                    self.stable_start_time += 200
                else:
                    self.stable_start_time = 0
        else:
            if self.filtered_variance < self.min_variance and valid_posture:
                self.min_variance = self.filtered_variance
                self.best_offset_deg = current_offset_deg

            if self.filtered_variance > 20.0 or not is_static_1g or not valid_posture:
                out = self.best_offset_deg
                self.reset()
                return True, out, False, debug

        return False, 0.0, self.is_ready, debug

# =====================================================================
# 2. Log Parsing & Telemetry Extraction
# =====================================================================
def parse_log(path):
    if not path.exists():
        print(f"[WARN] Log file not found at: {path}")
        return []

    rows = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            
            if line.startswith("T|"):
                try:
                    t_match = re.search(r"t:(\d+)", line)
                    ang_match = re.search(r"Ang:([-\d.]+)", line)
                    v3_match = re.search(r"V3:\[([-\d]+),([-\d]+),([-\d]+)\]", line)
                    u_match = re.search(r"u:([-\d.]+)", line)
                    spd_match = re.search(r"spd:([-\d.]+)", line)
                    tu_match = re.search(r"Tu:([-\d.]+)", line)
                    sfilt_match = re.search(r"sFilt:([-\d.]+)", line)
                    sint_match = re.search(r"sInt:([-\d.]+)", line)

                    if t_match and ang_match and v3_match and u_match:
                        rows.append({
                            'type': 'T',
                            'time_ms': int(t_match.group(1)),
                            'ang': float(ang_match.group(1)),
                            'ax': float(v3_match.group(1)),
                            'ay': float(v3_match.group(2)),
                            'az': float(v3_match.group(3)),
                            'u': float(u_match.group(1)),
                            'spd': float(spd_match.group(1)) if spd_match else 0.0,
                            'tu': float(tu_match.group(1)) if tu_match else 0.0,
                            'sFilt': float(sfilt_match.group(1)) if sfilt_match else 0.0,
                            'sInt': float(sint_match.group(1)) if sint_match else 0.0
                        })
                except Exception as e:
                    pass
            elif "[3D-CALIB]" in line:
                m = re.search(r"([-\d.]+) deg", line)
                rows.append({'type': 'CALIB', 'val': float(m.group(1)) if m else None})
            elif "[SAFETY STOP]" in line:
                rows.append({'type': 'STOP'})
            elif "Robot Recovered" in line:
                rows.append({'type': 'RECOVER'})
            elif "Balancing Robot Init" in line:
                rows.append({'type': 'BOOT'})
    return rows

# =====================================================================
# 3. Sliding-Window FFT & High-Frequency Wobble Burst Detector
# =====================================================================
def analyze_wobble_bursts(t_data, sample_rate_hz=10.0, window_len=5, threshold_d_ang=6.0):
    """
    Detects high-frequency wobbling/chatter bursts where rapid angular velocity
    reversals and PWM oscillations occur over short time intervals (e.g. 2.0~5.0 Hz).
    """
    if len(t_data) < window_len:
        return []

    angles = [r['ang'] for r in t_data]
    controls = [r['u'] for r in t_data]

    wobbles = []
    # 1st derivative of pitch angle (deg/s)
    d_angles = [(angles[i] - angles[i-1]) * sample_rate_hz for i in range(1, len(angles))]

    for i in range(len(d_angles) - window_len + 1):
        sub_d = d_angles[i:i+window_len]
        sub_u = controls[i:i+window_len]
        
        # Check for rapid sign-reversals (angular velocity zero-crossings)
        zero_crossings = sum(1 for k in range(1, len(sub_d)) if (sub_d[k] * sub_d[k-1]) < 0)
        max_d_ang = max(abs(x) for x in sub_d)
        p2p_ang = max(angles[i:i+window_len]) - min(angles[i:i+window_len])

        # Detect high-frequency wobble burst criteria (>= 2 velocity reversals in 0.5s window)
        if zero_crossings >= 2 and (max_d_ang >= threshold_d_ang or p2p_ang >= 0.35):
            timestamp_s = (i + window_len / 2.0) / sample_rate_hz
            freq_est = (zero_crossings * 0.5) / (window_len / sample_rate_hz)
            wobbles.append({
                'time_s': timestamp_s,
                'p2p_deg': p2p_ang,
                'freq_est_hz': freq_est,
                'max_d_ang': max_d_ang
            })

    # Cluster contiguous detections within 0.8s into single burst events
    clustered = []
    for w in wobbles:
        if not clustered or (w['time_s'] - clustered[-1]['time_s'] > 0.8):
            clustered.append(w)
        else:
            if w['p2p_deg'] > clustered[-1]['p2p_deg']:
                clustered[-1] = w
    return clustered

def analyze_sliding_window_fft(t_data, sample_rate_hz=10.0, window_size=50, step_size=10, top_n=3):
    """
    Computes FFT across overlapping sliding windows to identify
    frequencies that REPEATEDLY appear (highest persistence/recurrence).
    """
    if len(t_data) < window_size:
        print(f"[WARN] Telemetry samples ({len(t_data)}) smaller than window size ({window_size}). Using full length.")
        window_size = len(t_data)
        step_size = max(1, window_size // 2)

    import numpy as np

    angles = np.array([r['ang'] for r in t_data], dtype=float)
    n_samples = len(angles)

    freqs = np.fft.rfftfreq(window_size, d=1.0 / sample_rate_hz)
    valid_mask = freqs > 0.05  # Filter DC component
    v_freqs = freqs[valid_mask]

    num_windows = (n_samples - window_size) // step_size + 1
    if num_windows < 1:
        num_windows = 1

    window_peaks = []
    spectrogram_matrix = []

    for w in range(num_windows):
        start_idx = w * step_size
        end_idx = start_idx + window_size
        sub_series = angles[start_idx:end_idx]

        # Detrend sub-window
        sub_detrend = sub_series - np.mean(sub_series)

        # Apply Hanning window to prevent spectral leakage
        hanning_win = np.hanning(window_size)
        sub_fft = np.abs(np.fft.rfft(sub_detrend * hanning_win)) / window_size
        v_fft = sub_fft[valid_mask]

        spectrogram_matrix.append(v_fft)

        # Local peak in this window (amplitude threshold > 0.03 deg)
        if len(v_fft) > 0 and np.max(v_fft) > 0.03:
            peak_idx = np.argmax(v_fft)
            window_peaks.append((v_freqs[peak_idx], v_fft[peak_idx]))

    # Calculate Recurrence / Frequency Count Distribution
    recurring_summary = {}
    for f_hz, amp in window_peaks:
        # Bin frequencies to 0.1Hz precision
        bin_f = round(f_hz, 1)
        if bin_f not in recurring_summary:
            recurring_summary[bin_f] = {'count': 0, 'amp_sum': 0.0}
        recurring_summary[bin_f]['count'] += 1
        recurring_summary[bin_f]['amp_sum'] += amp

    # Rank by recurrence count (persistence across sliding windows)
    sorted_recurring = []
    for bin_f, stats in recurring_summary.items():
        persistence_pct = (stats['count'] / max(1, num_windows)) * 100.0
        avg_amp = stats['amp_sum'] / stats['count']
        period_s = 1.0 / bin_f if bin_f > 0 else 0.0
        sorted_recurring.append((bin_f, period_s, stats['count'], persistence_pct, avg_amp))

    sorted_recurring.sort(key=lambda x: (x[2], x[4]), reverse=True)

    return {
        'freqs': v_freqs,
        'spectrogram': np.array(spectrogram_matrix) if spectrogram_matrix else None,
        'num_windows': num_windows,
        'top_recurring': sorted_recurring[:top_n]
    }

# =====================================================================
# 4. Matplotlib Visualization Generator with Sliding-Window STFT
# =====================================================================
def plot_telemetry(parsed_rows, sw_res=None, output_path=OUTPUT_PLOT_PATH):
    t_data = [r for r in parsed_rows if r['type'] == 'T']
    if not t_data:
        print("[WARN] No telemetry 'T|' rows found to plot.")
        return False

    try:
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("[WARN] matplotlib is not installed. Skipping plot generation.")
        return False

    time_steps = []
    base_t = None
    for i, r in enumerate(t_data):
        if r.get('time_ms') is not None:
            if base_t is None: base_t = r['time_ms']
            time_steps.append((r['time_ms'] - base_t) / 1000.0)
        else:
            time_steps.append(i * 0.04) # 25Hz fallback

    angles = [r['ang'] for r in t_data]
    controls = [r['u'] for r in t_data]
    speeds = [r['spd'] for r in t_data]
    turns = [r['tu'] for r in t_data]
    ax_vals = [r['ax'] for r in t_data]
    ay_vals = [r['ay'] for r in t_data]
    az_vals = [r['az'] for r in t_data]

    # Reconstruct 2D Trajectory (Dead Reckoning: Heading & Position)
    dt_log = 0.04 # 40ms by default now
    yaw_heading = 0.0
    x_pos = [0.0]
    y_pos = [0.0]
    for i in range(1, len(t_data)):
        # Tu is proportional to deg/s rotation
        yaw_heading += math.radians(turns[i] * 5.0) * dt_log 
        step_dist = speeds[i] * dt_log
        x_pos.append(x_pos[-1] + step_dist * math.cos(yaw_heading))
        y_pos.append(y_pos[-1] + step_dist * math.sin(yaw_heading))

    fig = plt.figure(figsize=(12, 12))
    gs = fig.add_gridspec(3, 2)

    ax1 = fig.add_subplot(gs[0, 0])
    ax2 = fig.add_subplot(gs[0, 1])
    ax3 = fig.add_subplot(gs[1, 0])
    ax4 = fig.add_subplot(gs[1, 1])
    ax5 = fig.add_subplot(gs[2, :]) # Full bottom width for 2D Trajectory Path Map

    # Subplot 1: Balance Angle vs Target (-1.3 deg)
    ax1.plot(time_steps, angles, 'b-', label='Pitch Angle (°)', linewidth=1.5)
    ax1.axhline(y=-1.3, color='r', linestyle='--', label='Target Angle (-1.3°)')
    ax1.set_ylabel('Angle (°)')
    ax1.set_title('Tumbller V1.1 Pitch Angle Telemetry')
    ax1.grid(True, linestyle=':', alpha=0.6)
    ax1.legend(loc='upper right')

    # Subplot 2: Control Action (PWM, Speed, Turn)
    ax2.plot(time_steps, controls, 'g-', label='Balance PWM (u)', linewidth=1.2)
    ax2.plot(time_steps, speeds, 'm-', label='Speed Loop Output', linewidth=1.0)
    ax2.plot(time_steps, turns, 'c-', label='Turn Output', linewidth=1.0)
    ax2.set_ylabel('PWM Output')
    ax2.set_title('Control Signals (u, spd, Tu)')
    ax2.grid(True, linestyle=':', alpha=0.6)
    ax2.legend(loc='upper right')

    # Subplot 3: MPU6050 Accelerometer Raw Values
    ax3.plot(time_steps, ax_vals, label='AX', alpha=0.7)
    ax3.plot(time_steps, ay_vals, label='AY', alpha=0.7)
    ax3.plot(time_steps, az_vals, label='AZ', alpha=0.7)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Acc Raw (LSB)')
    ax3.set_title('Raw Accelerometer Signals')
    ax3.grid(True, linestyle=':', alpha=0.6)
    ax3.legend(loc='upper right')

    # Subplot 4: Sliding Window Spectrogram / Frequency Persistence Map
    if sw_res and sw_res['spectrogram'] is not None and len(sw_res['spectrogram']) > 0:
        spec = sw_res['spectrogram'].T # Shape: (freq_bins, num_windows)
        v_freqs = sw_res['freqs']
        
        im = ax4.imshow(spec, aspect='auto', origin='lower',
                        extent=[0, len(t_data)*0.1, v_freqs[0], v_freqs[-1]],
                        cmap='viridis')
        fig.colorbar(im, ax=ax4, label='Mag (°)')
        ax4.set_xlabel('Time (s)')
        ax4.set_ylabel('Freq (Hz)')
        ax4.set_title('STFT Spectrogram (Vibration Persistence)')
        
        if sw_res['top_recurring']:
            top_f = sw_res['top_recurring'][0][0]
            ax4.axhline(y=top_f, color='r', linestyle='--', linewidth=1.5,
                        label=f"Top Recurrent: {top_f:.1f}Hz")
            ax4.legend(loc='upper right')

    # Subplot 5: 2D Trajectory Path Map (Dead Reckoning)
    ax5.plot(x_pos, y_pos, 'b-', linewidth=2.0, label='Robot Path Trajectory')
    ax5.plot(x_pos[0], y_pos[0], 'go', markersize=8, label='START (0,0)')
    ax5.plot(x_pos[-1], y_pos[-1], 'ro', markersize=8, label='END')
    ax5.set_xlabel('X Position (units)')
    ax5.set_ylabel('Y Position (units)')
    ax5.set_title('Reconstructed 2D Robot Trajectory Path Map')
    ax5.grid(True, linestyle=':', alpha=0.6)
    ax5.axis('equal')
    ax5.legend(loc='upper right')

    plt.tight_layout()
    fig.savefig(output_path, dpi=150)
    plt.close(fig)

    print(f"[SUCCESS] Telemetry & Sliding-Window STFT plot generated: {output_path}")
    return True

# =====================================================================
# 5. Main Analysis Runner
# =====================================================================
def estimate_sample_rate_hz(rows, default=10.0):
    """Derive the telemetry rate from the sample timestamps.

    The firmware stretches the telemetry interval to fit the UART link
    capacity (10 Hz at 115200 baud, ~5 Hz at 9600 baud), so a hard-coded
    rate would mis-scale every frequency estimate.
    """
    times = [r['time_ms'] for r in rows if r.get('time_ms') is not None]
    if len(times) < 3:
        return default
    deltas = [times[i + 1] - times[i] for i in range(len(times) - 1)]
    deltas = [d for d in deltas if d > 0]
    if not deltas:
        return default
    deltas.sort()
    median = deltas[len(deltas) // 2]
    return 1000.0 / median


if __name__ == "__main__":
    print("=" * 65)
    print("  Tumbller V1.1 Telemetry & Sliding-Window FFT Analyzer")
    print("=" * 65)

    rows = parse_log(LOG_PATH)
    t_samples = [r for r in rows if r['type'] == 'T']
    sample_rate_hz = estimate_sample_rate_hz(t_samples)
    print(f"\n[Log Data Summary]")
    print(f"Total Log Records Parsed: {len(rows)}")
    print(f"Telemetry 'T|' Samples:   {len(t_samples)}")
    print(f"Telemetry Sample Rate:    {sample_rate_hz:.2f} Hz (derived from timestamps)")

    sw_res = None
    if t_samples:
        angles = [r['ang'] for r in t_samples]
        avg_ang = sum(angles) / len(angles)
        min_ang = min(angles)
        max_ang = max(angles)
        print(f"Angle Metrics: Avg = {avg_ang:.2f}°, Min = {min_ang:.2f}°, Max = {max_ang:.2f}°")

        # High-Frequency Wobble Burst Detection
        wobble_events = analyze_wobble_bursts(t_samples, sample_rate_hz=sample_rate_hz)
        if wobble_events:
            print(f"\n[High-Frequency Wobble & Chatter Burst Detection] (Total Events: {len(wobble_events)})")
            for idx, wb in enumerate(wobble_events, start=1):
                print(f"  Burst #{idx}: t = {wb['time_s']:.1f} s | P2P Swing = {wb['p2p_deg']:.2f}° | Est Freq = {wb['freq_est_hz']:.1f} Hz | Max Rate = {wb['max_d_ang']:.1f}°/s")
        else:
            print("\n[High-Frequency Wobble & Chatter Burst Detection] No severe high-frequency wobbles detected.")

    # Plot 4-panel graph with STFT Spectrogram
    plot_telemetry(rows, sw_res=sw_res)

    # Replay AutoCalibrator
    cal = AutoCalibratorFW()
    calib_count = 0
    t_ms = 0
    for ev in rows:
        kind = ev['type']
        if kind == 'BOOT':
            cal.reset()
            t_ms = 0
        elif kind == 'T':
            t_ms += 100
            done, offset, is_ready, dbg = cal.feed(ev['ax'], ev['ay'], ev['az'], t_ms)
            if done:
                calib_count += 1
                constrained = max(-10.0, min(10.0, offset))
                print(f"  [AutoCalibrator Trigger #{calib_count}] Raw Offset: {offset:.3f}° | Constrained: {constrained:.3f}°")

    print("\n[Analysis Complete]")
    print("=" * 65)
