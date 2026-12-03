from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

CSV_PATH = Path("hexapod_results.csv")
OUT_DIR = Path("plots")
OUT_DIR.mkdir(exist_ok=True)

def savefig(name):
    path = OUT_DIR / name
    plt.tight_layout()
    plt.savefig(path, dpi=220)
    print(f"Saved {path}")
    plt.close()

def main():
    df = pd.read_csv(CSV_PATH)
    t = df["time"].to_numpy()
    valid = t > 0.05

    plt.figure(figsize=(8, 4))
    plt.plot(t, df["torso_x"])
    plt.xlabel("Time (s)")
    plt.ylabel("Forward position x (m)")
    plt.title("Robot Forward Progress")
    plt.grid(True)
    savefig("01_forward_position.png")

    plt.figure(figsize=(8, 4))
    plt.plot(t, df["torso_z"])
    plt.xlabel("Time (s)")
    plt.ylabel("Torso height z (m)")
    plt.title("Body Height / COM Proxy")
    plt.grid(True)
    savefig("02_body_height.png")

    plt.figure(figsize=(8, 4))
    plt.plot(t[valid], df.loc[valid, "egg_accel_mag"])
    plt.xlabel("Time (s)")
    plt.ylabel("|a_egg| (m/s²)")
    plt.title("Payload Acceleration Magnitude")
    plt.grid(True)
    savefig("03_egg_acceleration.png")

    plt.figure(figsize=(9, 3.8))
    plt.step(t, df["phase_code"], where="post")
    plt.xlabel("Time (s)")
    plt.ylabel("Phase code")
    plt.title("Tripod Gait Phase Timeline")
    plt.yticks([0,1,2,3,4,5,6,7,8], ["REST","A_LIFT","A_SWING","A_PLANT","A_HOLD","B_LIFT","B_SWING","B_PLANT","B_HOLD"])
    plt.grid(True)
    savefig("04_phase_timeline.png")

    plt.figure(figsize=(9, 4.5))
    for i in range(1, 7):
        plt.plot(t, df[f"slip{i}"], label=f"foot {i}")
    plt.xlabel("Time (s)")
    plt.ylabel("Slip distance while in stance (m)")
    plt.title("Foot Slip Diagnostic")
    plt.legend(ncol=3, fontsize=8)
    plt.grid(True)
    savefig("05_foot_slip.png")

    plt.figure(figsize=(8, 4))
    plt.plot(t, df["potential_energy"], label="Potential energy Mgz")
    plt.plot(t, df["fore_aft_ke"], label="Fore-aft kinetic energy 1/2 M vx²")
    plt.xlabel("Time (s)")
    plt.ylabel("Energy (J)")
    plt.title("SLIP-Inspired Energy Trends")
    plt.legend()
    plt.grid(True)
    savefig("06_energy_trends.png")

    plt.figure(figsize=(9, 5))
    plt.plot(t, df["contact_fz"], label="vertical contact force")
    plt.plot(t, df["contact_fx"], label="fore-aft contact force")
    plt.plot(t, df["contact_fy"], label="lateral contact force")
    plt.xlabel("Time (s)")
    plt.ylabel("Contact force trend (N)")
    plt.title("Estimated Ground Reaction Force Trends")
    plt.legend()
    plt.grid(True)
    savefig("07_contact_force_trends.png")

    fig = plt.figure(figsize=(11, 8))
    ax1 = fig.add_subplot(4, 1, 1)
    ax1.plot(t, df["torso_x"])
    ax1.set_ylabel("x (m)")
    ax1.set_title("Two-Joint Tripod Gait Simulation Results")
    ax1.grid(True)

    ax2 = fig.add_subplot(4, 1, 2)
    ax2.plot(t, df["torso_z"])
    ax2.set_ylabel("z (m)")
    ax2.grid(True)

    ax3 = fig.add_subplot(4, 1, 3)
    ax3.plot(t[valid], df.loc[valid, "egg_accel_mag"])
    ax3.set_ylabel("|a_egg|")
    ax3.grid(True)

    ax4 = fig.add_subplot(4, 1, 4)
    ax4.step(t, df["phase_code"], where="post")
    ax4.set_ylabel("phase")
    ax4.set_xlabel("Time (s)")
    ax4.set_yticks([0,1,2,3,4,5,6,7,8])
    ax4.set_yticklabels(["REST","A_L","A_S","A_P","A_H","B_L","B_S","B_P","B_H"], fontsize=8)
    ax4.grid(True)
    fig.tight_layout()
    out = OUT_DIR / "08_combined_results.png"
    fig.savefig(out, dpi=220)
    print(f"Saved {out}")
    plt.close(fig)

if __name__ == "__main__":
    main()
