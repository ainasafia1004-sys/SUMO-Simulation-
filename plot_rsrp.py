import csv
import math
import os
import matplotlib.pyplot as plt

WORKDIR = os.path.dirname(os.path.abspath(__file__))
CSV_FILE = os.path.join(WORKDIR, "handover_log.csv")
OUT_PNG = os.path.join(WORKDIR, "rsrp_vs_time.png")

GNBS = {
    "gNB_1": (-160.0, 70.0),
    "gNB_2": (160.0, 70.0),
    "gNB_3": (-160.0, -70.0),
    "gNB_4": (160.0, -70.0),
}
TX_POWER_DBM = 30.0
CARRIER_GHZ = 3.5


def compute_rsrp_dbm(vx, vy, gx, gy):
    dist_m = max(math.hypot(vx - gx, vy - gy), 10.0)
    pl_db = 28.0 + 22.0 * math.log10(dist_m) + 20.0 * math.log10(CARRIER_GHZ)
    return TX_POWER_DBM - pl_db


def main():
    times = []
    serving_rsrp = []
    gnb_curves = {g: [] for g in GNBS}
    ho_times = []
    ho_rsrps = []

    with open(CSV_FILE, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t = float(row["time_s"])
            vx = float(row["veh_x"])
            vy = float(row["veh_y"])
            times.append(t)
            serving_rsrp.append(float(row["serving_rsrp_dbm"]))
            for g, (gx, gy) in GNBS.items():
                gnb_curves[g].append(compute_rsrp_dbm(vx, vy, gx, gy))
            if row["event"].startswith("HANDOVER_"):
                ho_times.append(t)
                ho_rsrps.append(float(row["serving_rsrp_dbm"]))

    plt.figure(figsize=(9, 4.8), dpi=160)
    for g, vals in gnb_curves.items():
        plt.plot(
            times,
            vals,
            linestyle="--",
            linewidth=1.2,
            alpha=0.75,
            label=f"{g} (candidate)",
        )

    plt.plot(
        times,
        serving_rsrp,
        color="#111827",
        linewidth=2.3,
        label="Serving cell RSRP",
    )

    if ho_times:
        plt.axvline(ho_times[0], color="#dc2626", linestyle=":", linewidth=1.4)
        plt.scatter(
            ho_times,
            ho_rsrps,
            color="#dc2626",
            zorder=5,
            s=45,
            label=f"Handover (t = {ho_times[0]:.1f} s)",
        )
        plt.annotate(
            f"gNB_3 -> gNB_4\n{ho_rsrps[0]:.2f} dBm",
            xy=(ho_times[0], ho_rsrps[0]),
            xytext=(ho_times[0] - 8.5, ho_rsrps[0] + 4.2),
            arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.1),
            fontsize=8.5,
            color="#991b1b",
        )

    plt.title("4-gNB Urban Intersection: RSRP vs. Time (Max-RSRP, 2 dB Hysteresis)")
    plt.xlabel("Simulation Time (s)")
    plt.ylabel("RSRP (dBm)")
    plt.grid(True, linestyle="--", alpha=0.35)
    plt.legend(loc="lower right", fontsize=8, ncol=2)
    plt.tight_layout()
    plt.savefig(OUT_PNG)
    print(f"Saved plot to: {OUT_PNG}")
    plt.show()


if __name__ == "__main__":
    main()
