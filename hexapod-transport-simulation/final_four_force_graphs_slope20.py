from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

CSV_PATH = Path("hexapod_results_slope20.csv")
OUT_DIR = Path("final_force_graphs_slope20")
OUT_DIR.mkdir(exist_ok=True)

# Values from the current MuJoCo model.
M_ROBOT = 1.896   # kg, approximate robot + payload mass
M_EGG = 0.060     # kg, egg payload mass
G = 9.81          # m/s^2
MG = M_ROBOT * G

def moving_average(x, window=25):
    """
    Smooths high-frequency numerical noise from finite-difference acceleration.
    With dt = 0.002 s, window = 25 is about 0.05 s.
    """
    if window <= 1:
        return x
    kernel = np.ones(window) / window
    return np.convolve(x, kernel, mode="same")

def savefig(name):
    path = OUT_DIR / name
    plt.tight_layout()
    plt.savefig(path, dpi=240)
    print(f"Saved {path}")
    plt.close()

def main():
    df = pd.read_csv(CSV_PATH)
    t = df["time"].to_numpy()

    # Ignore startup transient from numerical differentiation.
    valid = t > 0.10

    # ------------------------------------------------------------
    # Presentation coordinate convention:
    #   X = forward
    #   Y = vertical/up
    #   Z = lateral/side-to-side
    #
    # MuJoCo CSV mapping:
    #   X = torso_x, velocity torso_vx
    #   Y = torso_z, velocity torso_vz
    #   Z = torso_y, velocity torso_vy
    # ------------------------------------------------------------
    VX = df["torso_vx"].to_numpy()
    VY = df["torso_vz"].to_numpy()
    VZ = df["torso_vy"].to_numpy()

    # Differentiate velocity to obtain acceleration.
    aX = np.gradient(VX, t)
    aY = np.gradient(VY, t)
    aZ = np.gradient(VZ, t)

    # Smooth acceleration slightly so force plots are readable.
    aX_s = moving_average(aX)
    aY_s = moving_average(aY)
    aZ_s = moving_average(aZ)

    # Net robot force estimates from Newton's second law.
    FX = M_ROBOT * aX_s
    FY = MG + M_ROBOT * aY_s
    FZ = M_ROBOT * aZ_s

    # ------------------------------------------------------------
    # Egg equivalent inertial force:
    #   F_egg(t) = m_egg * |a_egg(t)|
    #
    # MuJoCo egg acceleration mapping:
    #   a_X = egg_ax
    #   a_Y = egg_az
    #   a_Z = egg_ay
    # ------------------------------------------------------------
    egg_aX = df["egg_ax"].to_numpy()
    egg_aY = df["egg_az"].to_numpy()
    egg_aZ = df["egg_ay"].to_numpy()

    egg_a_mag = np.sqrt(egg_aX**2 + egg_aY**2 + egg_aZ**2)
    egg_a_mag_s = moving_average(egg_a_mag)

    Fegg = M_EGG * egg_a_mag_s

    # Save processed data too, in case you want to quote exact peak/mean values.
    processed = pd.DataFrame({
        "time": t,
        "FX_forward_N": FX,
        "FY_vertical_N": FY,
        "FZ_lateral_N": FZ,
        "Fegg_equivalent_N": Fegg,
        "phase": df["phase"],
        "phase_code": df["phase_code"],
    })
    processed.to_csv("final_force_graph_values_slope20.csv", index=False)
    print("Saved final_force_graph_values_slope20.csv")

    # 1. F_X(t)
    plt.figure(figsize=(9, 4.5))
    plt.plot(t[valid], FX[valid])
    plt.axhline(0, linestyle="--", linewidth=1)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_X(t)$ (N)")
    plt.title(r"Forward Force $F_X(t)$: 20° Slope During Tripod Gait")
    plt.grid(True)
    savefig("01_FX_forward_force.png")

    # 2. F_Y(t)
    plt.figure(figsize=(9, 4.5))
    plt.plot(t[valid], FY[valid])
    plt.axhline(MG, linestyle="--", linewidth=1, label=f"Robot weight Mg ≈ {MG:.2f} N")
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_Y(t)$ (N)")
    plt.title(r"Vertical Support Force $F_Y(t)$: 20° Slope During Tripod Gait")
    plt.legend()
    plt.grid(True)
    savefig("02_FY_vertical_support_force.png")

    # 3. F_Z(t)
    plt.figure(figsize=(9, 4.5))
    plt.plot(t[valid], FZ[valid])
    plt.axhline(0, linestyle="--", linewidth=1)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_Z(t)$ (N)")
    plt.title(r"Lateral Force $F_Z(t)$: 20° Slope During Tripod Gait")
    plt.grid(True)
    savefig("03_FZ_lateral_force.png")

    # 4. F_egg(t)
    plt.figure(figsize=(9, 4.5))
    plt.plot(t[valid], Fegg[valid])
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_{egg}(t)$ (N)")
    plt.title(r"Equivalent Egg Inertial Force $F_{egg}(t)$: 20° Slope During Tripod Gait")
    plt.grid(True)
    savefig("04_Fegg_equivalent_force.png")

    # Also make one combined four-panel figure for slides if you want it.
    fig = plt.figure(figsize=(10, 9))

    ax1 = fig.add_subplot(4, 1, 1)
    ax1.plot(t[valid], FX[valid])
    ax1.axhline(0, linestyle="--", linewidth=1)
    ax1.set_ylabel(r"$F_X$ (N)")
    ax1.set_title("Final Force Results During Two-Joint Tripod Gait")
    ax1.grid(True)

    ax2 = fig.add_subplot(4, 1, 2)
    ax2.plot(t[valid], FY[valid])
    ax2.axhline(MG, linestyle="--", linewidth=1)
    ax2.set_ylabel(r"$F_Y$ (N)")
    ax2.grid(True)

    ax3 = fig.add_subplot(4, 1, 3)
    ax3.plot(t[valid], FZ[valid])
    ax3.axhline(0, linestyle="--", linewidth=1)
    ax3.set_ylabel(r"$F_Z$ (N)")
    ax3.grid(True)

    ax4 = fig.add_subplot(4, 1, 4)
    ax4.plot(t[valid], Fegg[valid])
    ax4.set_ylabel(r"$F_{egg}$ (N)")
    ax4.set_xlabel("Time (s)")
    ax4.grid(True)

    fig.tight_layout()
    combined = OUT_DIR / "05_combined_four_force_graphs.png"
    fig.savefig(combined, dpi=240)
    print(f"Saved {combined}")
    plt.close(fig)

    print()
    print("Summary after startup:")
    print(f"Mean F_X = {np.mean(FX[valid]):.3f} N")
    print(f"Mean F_Y = {np.mean(FY[valid]):.3f} N")
    print(f"Mean F_Z = {np.mean(FZ[valid]):.3f} N")
    print(f"Peak F_egg = {np.max(Fegg[valid]):.3f} N")
    print()
    print("Graph meanings:")
    print("F_X   = forward propulsion/braking force")
    print("F_Y   = vertical support force")
    print("F_Z   = lateral/side force")
    print("F_egg = equivalent inertial force on the egg payload")

if __name__ == "__main__":
    main()
