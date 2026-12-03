from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

CSV_PATH = Path("hexapod_results_slope20.csv")
OUT_DIR = Path("zoom_startup_force_graphs_slope20")
OUT_DIR.mkdir(exist_ok=True)

M_ROBOT = 1.896
M_EGG = 0.060
G = 9.81
MG = M_ROBOT * G

ZOOM_START = 0.75
ZOOM_END = 3.25

PHASE_LINES = {
    1.00: "A lift",
    1.45: "A swing",
    2.30: "A plant",
    2.75: "A hold",
}

def moving_average(x, window=25):
    if window <= 1:
        return x
    kernel = np.ones(window) / window
    return np.convolve(x, kernel, mode="same")

def add_phase_lines(ax):
    ymin, ymax = ax.get_ylim()
    for tline, label in PHASE_LINES.items():
        ax.axvline(tline, linestyle="--", linewidth=1)
        ax.text(tline + 0.01, ymax, label, rotation=90, va="top", fontsize=8)

def savefig(name):
    path = OUT_DIR / name
    plt.tight_layout()
    plt.savefig(path, dpi=240)
    print(f"Saved {path}")
    plt.close()

def main():
    df = pd.read_csv(CSV_PATH)
    t = df["time"].to_numpy()

    VX = df["torso_vx"].to_numpy()
    VY = df["torso_vz"].to_numpy()
    VZ = df["torso_vy"].to_numpy()

    aX = np.gradient(VX, t)
    aY = np.gradient(VY, t)
    aZ = np.gradient(VZ, t)

    aX_s = moving_average(aX, window=25)
    aY_s = moving_average(aY, window=25)
    aZ_s = moving_average(aZ, window=25)

    FX = M_ROBOT * aX_s
    FY = MG + M_ROBOT * aY_s
    FZ = M_ROBOT * aZ_s

    egg_aX = df["egg_ax"].to_numpy()
    egg_aY = df["egg_az"].to_numpy()
    egg_aZ = df["egg_ay"].to_numpy()

    egg_a_mag = np.sqrt(egg_aX**2 + egg_aY**2 + egg_aZ**2)
    egg_a_mag_s = moving_average(egg_a_mag, window=25)
    Fegg = M_EGG * egg_a_mag_s

    zoom = (t >= ZOOM_START) & (t <= ZOOM_END)

    processed = pd.DataFrame({
        "time": t[zoom],
        "FX_forward_N": FX[zoom],
        "FY_vertical_N": FY[zoom],
        "FZ_lateral_N": FZ[zoom],
        "Fegg_equivalent_N": Fegg[zoom],
        "phase": df.loc[zoom, "phase"].to_numpy(),
        "phase_code": df.loc[zoom, "phase_code"].to_numpy(),
    })
    processed.to_csv("zoom_startup_force_values_slope20.csv", index=False)
    print("Saved zoom_startup_force_values_slope20.csv")

    plt.figure(figsize=(9, 4.5))
    plt.plot(t[zoom], FX[zoom])
    plt.axhline(0, linestyle="--", linewidth=1)
    plt.xlim(ZOOM_START, ZOOM_END)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_X(t)$ (N)")
    plt.title(r"Forward Force $F_X(t)$: Startup Zoom on 20° Slope (0.75 s to 3.25 s)")
    plt.grid(True)
    add_phase_lines(plt.gca())
    savefig("01_FX_zoom_startup.png")

    plt.figure(figsize=(9, 4.5))
    plt.plot(t[zoom], FY[zoom], label=r"$F_Y(t)$")
    plt.axhline(MG, linestyle="--", linewidth=1, label=f"Robot weight Mg ≈ {MG:.2f} N")
    plt.xlim(ZOOM_START, ZOOM_END)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_Y(t)$ (N)")
    plt.title(r"Vertical Support Force $F_Y(t)$: Startup Zoom on 20° Slope (0.75 s to 3.25 s)")
    plt.legend()
    plt.grid(True)
    add_phase_lines(plt.gca())
    savefig("02_FY_zoom_startup.png")

    plt.figure(figsize=(9, 4.5))
    plt.plot(t[zoom], FZ[zoom])
    plt.axhline(0, linestyle="--", linewidth=1)
    plt.xlim(ZOOM_START, ZOOM_END)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_Z(t)$ (N)")
    plt.title(r"Lateral Force $F_Z(t)$: Startup Zoom on 20° Slope (0.75 s to 3.25 s)")
    plt.grid(True)
    add_phase_lines(plt.gca())
    savefig("03_FZ_zoom_startup.png")

    plt.figure(figsize=(9, 4.5))
    plt.plot(t[zoom], Fegg[zoom])
    plt.xlim(ZOOM_START, ZOOM_END)
    plt.xlabel("Time (s)")
    plt.ylabel(r"$F_{egg}(t)$ (N)")
    plt.title(r"Equivalent Egg Inertial Force $F_{egg}(t)$: Startup Zoom on 20° Slope (0.75 s to 3.25 s)")
    plt.grid(True)
    add_phase_lines(plt.gca())
    savefig("04_Fegg_zoom_startup.png")

    fig = plt.figure(figsize=(10, 9))

    ax1 = fig.add_subplot(4, 1, 1)
    ax1.plot(t[zoom], FX[zoom])
    ax1.axhline(0, linestyle="--", linewidth=1)
    ax1.set_xlim(ZOOM_START, ZOOM_END)
    ax1.set_ylabel(r"$F_X$ (N)")
    ax1.set_title("Startup Transient Force Response on 20° Slope (0.75 s to 3.25 s)")
    ax1.grid(True)
    add_phase_lines(ax1)

    ax2 = fig.add_subplot(4, 1, 2)
    ax2.plot(t[zoom], FY[zoom])
    ax2.axhline(MG, linestyle="--", linewidth=1)
    ax2.set_xlim(ZOOM_START, ZOOM_END)
    ax2.set_ylabel(r"$F_Y$ (N)")
    ax2.grid(True)
    add_phase_lines(ax2)

    ax3 = fig.add_subplot(4, 1, 3)
    ax3.plot(t[zoom], FZ[zoom])
    ax3.axhline(0, linestyle="--", linewidth=1)
    ax3.set_xlim(ZOOM_START, ZOOM_END)
    ax3.set_ylabel(r"$F_Z$ (N)")
    ax3.grid(True)
    add_phase_lines(ax3)

    ax4 = fig.add_subplot(4, 1, 4)
    ax4.plot(t[zoom], Fegg[zoom])
    ax4.set_xlim(ZOOM_START, ZOOM_END)
    ax4.set_ylabel(r"$F_{egg}$ (N)")
    ax4.set_xlabel("Time (s)")
    ax4.grid(True)
    add_phase_lines(ax4)

    fig.tight_layout()
    combined_path = OUT_DIR / "05_combined_zoom_startup.png"
    fig.savefig(combined_path, dpi=240)
    print(f"Saved {combined_path}")
    plt.close(fig)

    print()
    print("Zoom window summary:")
    print(f"Time window: {ZOOM_START:.2f} s to {ZOOM_END:.2f} s")
    print(f"Peak F_X in zoom = {np.max(FX[zoom]):.3f} N")
    print(f"Peak F_Y in zoom = {np.max(FY[zoom]):.3f} N")
    print(f"Peak F_Z in zoom = {np.max(FZ[zoom]):.3f} N")
    print(f"Peak F_egg in zoom = {np.max(Fegg[zoom]):.3f} N")

if __name__ == "__main__":
    main()
