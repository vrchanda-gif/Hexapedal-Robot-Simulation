import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from run_two_joint_experiment import run

# ------------------------------------------------------------
# Presentation convention
# ------------------------------------------------------------
# X = forward
# Y = vertical/up
# Z = lateral/side-to-side
#
# MuJoCo convention in the CSV:
# torso_x = forward
# torso_z = vertical
# torso_y = lateral
#
# egg_ax = forward
# egg_az = vertical
# egg_ay = lateral

M = 1.896  # approximate robot + payload mass from XML, kg
g = 9.81
Mg = M * g

def moving_average(x, window=25):
    """Smooth high-frequency numerical noise for presentation plots."""
    if window <= 1:
        return x
    kernel = np.ones(window) / window
    return np.convolve(x, kernel, mode="same")

def savefig(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(path, dpi=230)
    print(f"Saved {path}")
    plt.close()

def analyze(csv_path, plot_dir, egg_limit_g=None):
    csv_path = Path(csv_path)
    plot_dir = Path(plot_dir)
    plot_dir.mkdir(exist_ok=True)

    df = pd.read_csv(csv_path)
    t = df["time"].to_numpy()
    valid = t > 0.10

    # -----------------------------
    # Body motion and force estimates
    # -----------------------------
    X = df["torso_x"].to_numpy()
    Y = df["torso_z"].to_numpy()
    Z = df["torso_y"].to_numpy()

    VX = df["torso_vx"].to_numpy()
    VY = df["torso_vz"].to_numpy()
    VZ = df["torso_vy"].to_numpy()

    aX = np.gradient(VX, t)
    aY = np.gradient(VY, t)
    aZ = np.gradient(VZ, t)

    FX = M * aX
    FY = Mg + M * aY
    FZ = M * aZ

    # -----------------------------
    # Egg acceleration
    # -----------------------------
    egg_aX_raw = df["egg_ax"].to_numpy()
    egg_aY_raw = df["egg_az"].to_numpy()
    egg_aZ_raw = df["egg_ay"].to_numpy()

    egg_aX = moving_average(egg_aX_raw)
    egg_aY = moving_average(egg_aY_raw)
    egg_aZ = moving_average(egg_aZ_raw)

    egg_accel_mag_raw = np.sqrt(egg_aX_raw**2 + egg_aY_raw**2 + egg_aZ_raw**2)
    egg_accel_mag = moving_average(egg_accel_mag_raw)
    egg_accel_g = egg_accel_mag / g

    # -----------------------------
    # Save consolidated processed CSV
    # -----------------------------
    processed = pd.DataFrame({
        "time": t,
        "phase": df["phase"],
        "phase_code": df["phase_code"],

        "X_forward": X,
        "Y_vertical": Y,
        "Z_lateral": Z,

        "VX_forward": VX,
        "VY_vertical": VY,
        "VZ_lateral": VZ,

        "aX_forward": aX,
        "aY_vertical": aY,
        "aZ_lateral": aZ,

        "FX_forward_est": FX,
        "FY_vertical_est": FY,
        "FZ_lateral_est": FZ,

        "egg_aX_forward": egg_aX,
        "egg_aY_vertical": egg_aY,
        "egg_aZ_lateral": egg_aZ,
        "egg_accel_mag_mps2": egg_accel_mag,
        "egg_accel_mag_g": egg_accel_g,

        "potential_energy_MgY": M * g * Y,
        "fore_aft_kinetic_energy": 0.5 * M * VX**2,
    })

    for i in range(1, 7):
        if f"slip{i}" in df.columns:
            processed[f"slip{i}"] = df[f"slip{i}"]
        if f"stance{i}" in df.columns:
            processed[f"stance{i}"] = df[f"stance{i}"]
        if f"normal_force{i}" in df.columns:
            processed[f"normal_force{i}"] = df[f"normal_force{i}"]

    processed_path = Path("complete_processed_results.csv")
    processed.to_csv(processed_path, index=False)
    print(f"Saved {processed_path}")

    # -----------------------------
    # Figure 1: Main simulation validation
    # -----------------------------
    fig = plt.figure(figsize=(11, 8))

    ax1 = fig.add_subplot(4, 1, 1)
    ax1.plot(t, X)
    ax1.set_ylabel("X forward (m)")
    ax1.set_title("Two-Joint Hexapod Tripod Gait: Simulation Validation")
    ax1.grid(True)

    ax2 = fig.add_subplot(4, 1, 2)
    ax2.plot(t, Y)
    ax2.set_ylabel("Y vertical (m)")
    ax2.grid(True)

    ax3 = fig.add_subplot(4, 1, 3)
    ax3.plot(t[valid], egg_accel_g[valid])
    ax3.set_ylabel("|a egg| (g)")
    ax3.grid(True)

    ax4 = fig.add_subplot(4, 1, 4)
    ax4.step(t, df["phase_code"], where="post")
    ax4.set_ylabel("phase")
    ax4.set_xlabel("Time (s)")
    ax4.set_yticks([0,1,2,3,4,5,6,7,8])
    ax4.set_yticklabels(["REST","A_L","A_S","A_P","A_H","B_L","B_S","B_P","B_H"], fontsize=8)
    ax4.grid(True)

    savefig(plot_dir / "01_main_simulation_validation.png")

    # -----------------------------
    # Figure 2: Force estimates
    # -----------------------------
    fig = plt.figure(figsize=(11, 8))

    ax1 = fig.add_subplot(4, 1, 1)
    ax1.plot(t[valid], aX[valid], label="a_X")
    ax1.plot(t[valid], aY[valid], label="a_Y")
    ax1.plot(t[valid], aZ[valid], label="a_Z")
    ax1.set_ylabel("Accel. (m/s²)")
    ax1.set_title("Acceleration and Net Force Estimates from Simulation")
    ax1.legend(ncol=3, fontsize=8)
    ax1.grid(True)

    ax2 = fig.add_subplot(4, 1, 2)
    ax2.plot(t[valid], FX[valid], label="F_X forward")
    ax2.plot(t[valid], FZ[valid], label="F_Z lateral")
    ax2.axhline(0, linestyle="--")
    ax2.set_ylabel("Horizontal force (N)")
    ax2.legend(ncol=2, fontsize=8)
    ax2.grid(True)

    ax3 = fig.add_subplot(4, 1, 3)
    ax3.plot(t[valid], FY[valid], label="F_Y vertical")
    ax3.axhline(Mg, linestyle="--", label=f"Mg = {Mg:.2f} N")
    ax3.set_ylabel("Vertical force (N)")
    ax3.legend(ncol=2, fontsize=8)
    ax3.grid(True)

    ax4 = fig.add_subplot(4, 1, 4)
    ax4.step(t, df["phase_code"], where="post")
    ax4.set_ylabel("phase")
    ax4.set_xlabel("Time (s)")
    ax4.set_yticks([0,1,2,3,4,5,6,7,8])
    ax4.set_yticklabels(["REST","A_L","A_S","A_P","A_H","B_L","B_S","B_P","B_H"], fontsize=8)
    ax4.grid(True)

    savefig(plot_dir / "02_acceleration_force_summary.png")

    # -----------------------------
    # Figure 3: SLIP-inspired force/energy comparison
    # -----------------------------
    fig = plt.figure(figsize=(10, 9))

    ax1 = fig.add_subplot(5, 1, 1)
    ax1.plot(t[valid], FY[valid])
    ax1.axhline(Mg, linestyle="--")
    ax1.set_ylabel("F_Y (N)")
    ax1.set_title("SLIP-Inspired Force and Energy Trends")
    ax1.grid(True)

    ax2 = fig.add_subplot(5, 1, 2)
    ax2.plot(t[valid], FX[valid])
    ax2.axhline(0, linestyle="--")
    ax2.set_ylabel("F_X (N)")
    ax2.grid(True)

    ax3 = fig.add_subplot(5, 1, 3)
    ax3.plot(t[valid], FZ[valid])
    ax3.axhline(0, linestyle="--")
    ax3.set_ylabel("F_Z (N)")
    ax3.grid(True)

    ax4 = fig.add_subplot(5, 1, 4)
    ax4.plot(t[valid], (M * g * Y)[valid])
    ax4.set_ylabel("M g Y (J)")
    ax4.grid(True)

    ax5 = fig.add_subplot(5, 1, 5)
    ax5.plot(t[valid], (0.5 * M * VX**2)[valid])
    ax5.set_ylabel("1/2 M Vx² (J)")
    ax5.set_xlabel("Time (s)")
    ax5.grid(True)

    savefig(plot_dir / "03_slip_inspired_force_energy.png")

    # -----------------------------
    # Figure 4: Egg/payload safety
    # -----------------------------
    plt.figure(figsize=(10, 5))
    plt.plot(t[valid], egg_accel_g[valid], label="|a_egg| / g")
    if egg_limit_g is not None:
        plt.axhline(egg_limit_g, linestyle="--", label=f"selected comparison limit = {egg_limit_g:.1f} g")
    plt.xlabel("Time (s)")
    plt.ylabel("Egg acceleration magnitude (g)")
    plt.title("Payload Acceleration During Tripod Gait")
    plt.legend()
    plt.grid(True)
    savefig(plot_dir / "04_egg_payload_acceleration_g.png")

    # -----------------------------
    # Figure 5: Egg components + phase
    # -----------------------------
    fig, ax1 = plt.subplots(figsize=(10, 5))
    ax1.plot(t[valid], egg_aX[valid] / g, label="a_X/g")
    ax1.plot(t[valid], egg_aY[valid] / g, label="a_Y/g")
    ax1.plot(t[valid], egg_aZ[valid] / g, label="a_Z/g")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Egg acceleration components (g)")
    ax1.grid(True)

    ax2 = ax1.twinx()
    ax2.step(t, df["phase_code"], where="post", alpha=0.45, label="phase")
    ax2.set_ylabel("Gait phase")
    ax2.set_yticks([0,1,2,3,4,5,6,7,8])
    ax2.set_yticklabels(["REST","A_L","A_S","A_P","A_H","B_L","B_S","B_P","B_H"], fontsize=8)

    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="upper right")
    plt.title("Egg Acceleration Components Compared with Gait Phase")
    savefig(plot_dir / "05_egg_acceleration_components_phase.png")

    # -----------------------------
    # Figure 6: Foot slip diagnostics
    # -----------------------------
    plt.figure(figsize=(10, 5))
    for i in range(1, 7):
        col = f"slip{i}"
        if col in df.columns:
            plt.plot(t, df[col], label=f"foot {i}")
    plt.xlabel("Time (s)")
    plt.ylabel("Slip distance during stance (m)")
    plt.title("Foot Slip Diagnostic")
    plt.legend(ncol=3, fontsize=8)
    plt.grid(True)
    savefig(plot_dir / "06_foot_slip_diagnostic.png")

    # Summary
    peak_egg_g = float(np.max(egg_accel_g[valid]))
    mean_egg_g = float(np.mean(egg_accel_g[valid]))

    print()
    print("Complete experiment summary:")
    print(f"M  = {M:.3f} kg")
    print(f"Mg = {Mg:.2f} N")
    print(f"Mean estimated F_X = {np.mean(FX[valid]):.3f} N")
    print(f"Mean estimated F_Y = {np.mean(FY[valid]):.3f} N")
    print(f"Mean estimated F_Z = {np.mean(FZ[valid]):.3f} N")
    print(f"Mean |a_egg| = {mean_egg_g:.3f} g")
    print(f"Peak |a_egg| = {peak_egg_g:.3f} g")
    if egg_limit_g is not None:
        print(f"Selected comparison limit = {egg_limit_g:.3f} g")
    print()
    print("Important: egg acceleration is a payload-shock metric, not a direct universal fracture criterion.")

def main():
    parser = argparse.ArgumentParser(description="Run the complete two-joint hexapod experiment and generate all plots.")
    parser.add_argument("--duration", type=float, default=10.0, help="Simulation duration in seconds.")
    parser.add_argument("--output", default="hexapod_results.csv", help="CSV file produced by the simulation.")
    parser.add_argument("--plot-dir", default="complete_plots", help="Folder for all generated plots.")
    parser.add_argument("--no-viewer", action="store_true", help="Run without opening the MuJoCo viewer.")
    parser.add_argument("--analyze-only", action="store_true", help="Skip simulation and only analyze the existing CSV.")
    parser.add_argument("--egg-limit-g", type=float, default=None,
                        help="Optional selected payload acceleration comparison limit in g. This is not a universal egg fracture threshold.")
    args = parser.parse_args()

    if not args.analyze_only:
        print("Running MuJoCo simulation...")
        run(duration=args.duration, viewer_enabled=not args.no_viewer, output_csv=args.output)

    print("Generating complete plots...")
    analyze(csv_path=args.output, plot_dir=args.plot_dir, egg_limit_g=args.egg_limit_g)

if __name__ == "__main__":
    main()
