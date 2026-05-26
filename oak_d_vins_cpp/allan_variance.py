#!/usr/bin/env python3
"""
Allan variance analysis for IMU data collected with imu_log.
Outputs the four noise parameters needed for oak_d.yaml:
  acc_n  — accelerometer noise density    (m/s²/√Hz)
  gyr_n  — gyroscope noise density        (rad/s/√Hz)
  acc_w  — accelerometer random walk      (m/s²·√s  or m/s³/√Hz)
  gyr_w  — gyroscope random walk          (rad/s·√s or rad/s²/√Hz)

Usage: python3 allan_variance.py imu_log.csv
"""

import sys
import numpy as np

def overlapping_allan_deviation(data, dt):
    """Compute overlapping Allan deviation for a 1-D signal."""
    N = len(data)
    taus, adevs = [], []
    m = 1
    while m <= N // 2:
        tau = m * dt
        # cumulative sum for fast computation
        cumsum = np.cumsum(np.insert(data, 0, 0))
        # cluster averages with stride 1 (overlapping)
        y = (cumsum[2*m:] - 2*cumsum[m:N-m+1] + cumsum[:N-2*m+1]) / (2 * m * dt)
        # wait — use the standard OADEV formula
        n = N - 2*m
        if n < 1:
            break
        clusters = np.array([(cumsum[i + 2*m] - 2*cumsum[i + m] + cumsum[i]) / (2 * m * dt * m * dt)
                              for i in range(n)])
        # Actually use the correct formula: Allan variance = 1/(2*(N-2m)) * sum((y_{k+m}-y_k)^2)
        # where y_k is the m-sample average of x
        # Simpler: use angle/velocity increments
        taus.append(tau)
        # recompute correctly
        adevs.append(None)  # placeholder, recompute below
        m = int(m * 1.5) if m < 100 else m * 2
        if m == int(m * 1.5) and m == m:  # avoid infinite loop
            m += 1

    # Proper overlapping ADEV using numpy
    taus, adevs = [], []
    cumx = np.cumsum(data) * dt  # integrate to get angle/velocity
    m = 1
    while True:
        tau = m * dt
        if 2 * m >= N:
            break
        # overlapping cluster differences
        diff = cumx[2*m:] - 2 * cumx[m:N-m] - (cumx[:N-2*m] - 2*0)
        # correct formula: AVAR(tau) = 1/(2*tau^2*(N-2m)) * sum((theta(t+2tau)-2theta(t+tau)+theta(t))^2)
        theta = cumx  # cumulative sum * dt = integral of signal
        n = N - 2*m
        s = 0.0
        # vectorised version
        s = np.sum((theta[2*m:2*m+n] - 2*theta[m:m+n] + theta[:n])**2)
        avar = s / (2.0 * tau**2 * n)
        taus.append(tau)
        adevs.append(np.sqrt(avar))
        # log spacing
        next_m = int(m * 1.5)
        m = max(next_m, m + 1)

    return np.array(taus), np.array(adevs)


def fit_slope(taus, adevs, slope, tau_min, tau_max):
    """Fit a line of given slope in log-log space over [tau_min, tau_max]."""
    mask = (taus >= tau_min) & (taus <= tau_max) & (adevs > 0)
    if mask.sum() < 2:
        return None
    log_t = np.log10(taus[mask])
    log_a = np.log10(adevs[mask])
    # fix slope, fit intercept
    intercept = np.mean(log_a - slope * log_t)
    return 10**intercept


def read_noise_params(taus, adevs, label):
    """Extract noise density and random walk from Allan deviation curve."""
    # noise density N: ADEV = N / sqrt(tau)  → slope -0.5
    # at tau=1: ADEV(1) = N
    N_coeff = fit_slope(taus, adevs, -0.5, tau_min=0.01, tau_max=1.0)

    # random walk K: ADEV = K * sqrt(tau/3)  → slope +0.5
    K_coeff = fit_slope(taus, adevs, +0.5, tau_min=100.0, tau_max=taus[-1])

    # bias instability B: minimum of ADEV curve (slope 0 region)
    min_idx = np.argmin(adevs)
    B = adevs[min_idx]
    B_tau = taus[min_idx]

    print(f"\n  {label}:")
    if N_coeff:
        print(f"    Noise density (N)   = {N_coeff:.6f}   ← use as noise param in yaml")
    if K_coeff:
        print(f"    Random walk   (K)   = {K_coeff:.6f}   ← use as bias random walk in yaml")
    print(f"    Bias instability    = {B:.6f}  @ tau={B_tau:.1f}s")

    return N_coeff, K_coeff


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 allan_variance.py imu_log.csv")
        sys.exit(1)

    print(f"Loading {sys.argv[1]} ...")
    try:
        data = np.loadtxt(sys.argv[1], delimiter=',', skiprows=1)
    except Exception as e:
        print(f"Error reading file: {e}")
        sys.exit(1)

    if len(data) < 1000:
        print(f"Only {len(data)} samples — need at least 1 hour (~360000 samples) for reliable results.")
        sys.exit(1)

    t  = data[:, 0]
    ax, ay, az = data[:, 1], data[:, 2], data[:, 3]
    gx, gy, gz = data[:, 4], data[:, 5], data[:, 6]

    # infer sample rate from timestamps
    dt = np.median(np.diff(t))
    rate = 1.0 / dt
    duration_min = len(t) * dt / 60.0
    print(f"  {len(t)} samples  |  rate={rate:.1f} Hz  |  duration={duration_min:.1f} min")

    if duration_min < 60:
        print("  WARNING: Less than 60 minutes of data. Random walk estimate may be unreliable.")
        print("  Recommend running for 2+ hours.")

    print("\nComputing overlapping Allan deviation (this may take a minute)...")

    axes = {
        'acc_x': ax, 'acc_y': ay, 'acc_z': az,
        'gyr_x': gx, 'gyr_y': gy, 'gyr_z': gz,
    }

    results = {}
    for name, sig in axes.items():
        taus, adevs = overlapping_allan_deviation(sig, dt)
        results[name] = (taus, adevs)

    # Average across axes for each sensor
    t_acc = results['acc_x'][0]
    a_acc = np.sqrt((results['acc_x'][1]**2 + results['acc_y'][1]**2 + results['acc_z'][1]**2) / 3)
    t_gyr = results['gyr_x'][0]
    a_gyr = np.sqrt((results['gyr_x'][1]**2 + results['gyr_y'][1]**2 + results['gyr_z'][1]**2) / 3)

    print("\n" + "="*60)
    print("RESULTS — paste these into oak_d.yaml")
    print("="*60)

    acc_N, acc_K = read_noise_params(t_acc, a_acc, "Accelerometer (m/s²)")
    gyr_N, gyr_K = read_noise_params(t_gyr, a_gyr, "Gyroscope (rad/s)")

    print("\n  oak_d.yaml values:")
    if acc_N: print(f"    acc_n: {acc_N:.4f}")
    if gyr_N: print(f"    gyr_n: {gyr_N:.6f}")
    if acc_K: print(f"    acc_w: {acc_K:.6f}")
    if gyr_K: print(f"    gyr_w: {gyr_K:.2e}")

    # Try to plot if matplotlib available
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

        for name in ('acc_x', 'acc_y', 'acc_z'):
            taus, adevs = results[name]
            ax1.loglog(taus, adevs, alpha=0.5, label=name)
        ax1.loglog(t_acc, a_acc, 'k-', linewidth=2, label='RMS')
        ax1.set_xlabel('tau (s)')
        ax1.set_ylabel('Allan deviation (m/s²)')
        ax1.set_title('Accelerometer Allan Deviation')
        ax1.legend()
        ax1.grid(True, which='both', alpha=0.3)

        for name in ('gyr_x', 'gyr_y', 'gyr_z'):
            taus, adevs = results[name]
            ax2.loglog(taus, adevs, alpha=0.5, label=name)
        ax2.loglog(t_gyr, a_gyr, 'k-', linewidth=2, label='RMS')
        ax2.set_xlabel('tau (s)')
        ax2.set_ylabel('Allan deviation (rad/s)')
        ax2.set_title('Gyroscope Allan Deviation')
        ax2.legend()
        ax2.grid(True, which='both', alpha=0.3)

        plt.tight_layout()
        outpng = sys.argv[1].replace('.csv', '_allan.png')
        plt.savefig(outpng, dpi=150)
        print(f"\n  Plot saved to {outpng}")
    except ImportError:
        print("\n  (install matplotlib to generate plots)")


if __name__ == '__main__':
    main()
