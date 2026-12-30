import csv
import math
import os
import subprocess
import time
import traci

WORKDIR = os.path.dirname(os.path.abspath(__file__))
NET_FILE = os.path.join(WORKDIR, "intersection.net.xml")
ROU_FILE = os.path.join(WORKDIR, "intersection.rou.xml")
ADD_FILE = os.path.join(WORKDIR, "gnbs.add.xml")
CFG_FILE = os.path.join(WORKDIR, "intersection.sumocfg")
CSV_FILE = os.path.join(WORKDIR, "handover_log.csv")

GNBS = {
    "gNB_1": (-160.0, 70.0),
    "gNB_2": (160.0, 70.0),
    "gNB_3": (-160.0, -70.0),
    "gNB_4": (160.0, -70.0),
}

TX_POWER_DBM = 30.0
CARRIER_GHZ = 3.5
DROP_THRESHOLD_DBM = -110.0
HYSTERESIS_DB = 2.0
STEP_LENGTH_S = 0.5
HANDOVER_EXEC_MS = 30.0


def build_sumo_files():
    subprocess.run(
        [
            "netconvert",
            "-n", os.path.join(WORKDIR, "intersection.nod.xml"),
            "-e", os.path.join(WORKDIR, "intersection.edg.xml"),
            "--offset.disable-normalization", "-o", NET_FILE,
        ],
        check=True,
    )

    poi_lines = ["<additional>"]
    for gnb_id, (gx, gy) in GNBS.items():
        poi_lines.append(
            f'    <poi id="{gnb_id}" type="gNB" color="255,60,60" '
            f'x="{gx}" y="{gy}" width="18" height="18" layer="5"/>'
        )
    poi_lines.append("</additional>")
    with open(ADD_FILE, "w", encoding="utf-8") as f:
        f.write("\n".join(poi_lines))

    cfg_text = f"""<configuration>
    <input>
        <net-file value="{NET_FILE}"/>
        <route-files value="{ROU_FILE}"/>
        <additional-files value="{ADD_FILE}"/>
    </input>
    <time>
        <begin value="0"/>
        <step-length value="{STEP_LENGTH_S}"/>
    </time>
</configuration>
"""
    with open(CFG_FILE, "w", encoding="utf-8") as f:
        f.write(cfg_text)


def compute_rsrp_dbm(vx, vy, gx, gy):
    dist_m = max(math.hypot(vx - gx, vy - gy), 10.0)
    pl_db = 28.0 + 22.0 * math.log10(dist_m) + 20.0 * math.log10(CARRIER_GHZ)
    return round(TX_POWER_DBM - pl_db, 2)


def main():
    build_sumo_files()

    traci.start(["sumo-gui", "-c", CFG_FILE, "--delay", "120", "--start"])
    serving_gnb = None
    handover_count = 0

    with open(CSV_FILE, "w", newline="", encoding="utf-8") as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow([
            "time_s", "veh_x", "veh_y", "serving_gnb", "serving_rsrp_dbm",
            "best_gnb", "best_rsrp_dbm", "event", "ho_latency_ms", "link_active",
        ])

        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            sim_t = traci.simulation.getTime()

            if "veh0" not in traci.vehicle.getIDList():
                continue

            vx, vy = traci.vehicle.getPosition("veh0")
            rsrp_map = {
                gnb_id: compute_rsrp_dbm(vx, vy, gx, gy)
                for gnb_id, (gx, gy) in GNBS.items()
            }

            best_gnb = max(rsrp_map, key=rsrp_map.get)
            best_rsrp = rsrp_map[best_gnb]
            event = "STAY"
            ho_latency_ms = 0.0

            if serving_gnb is None:
                serving_gnb = best_gnb
                serving_rsrp = best_rsrp
                event = "INITIAL_ATTACH"
                print(f"[t={sim_t:5.1f}s] Initial attach -> {serving_gnb} ({serving_rsrp} dBm)")
            else:
                serving_rsrp = rsrp_map[serving_gnb]
                if best_gnb != serving_gnb and best_rsrp > serving_rsrp + HYSTERESIS_DB:
                    t0 = time.perf_counter()
                    old_gnb = serving_gnb
                    old_rsrp = serving_rsrp
                    serving_gnb = best_gnb
                    serving_rsrp = best_rsrp
                    compute_ms = (time.perf_counter() - t0) * 1000.0
                    ho_latency_ms = round(HANDOVER_EXEC_MS + compute_ms, 3)
                    handover_count += 1
                    event = f"HANDOVER_{old_gnb}_TO_{serving_gnb}"
                    print(
                        f"[t={sim_t:5.1f}s] HANDOVER #{handover_count}: "
                        f"{old_gnb} ({old_rsrp} dBm) -> {serving_gnb} ({serving_rsrp} dBm) | "
                        f"Latency: {ho_latency_ms} ms | All RSRP: {rsrp_map}"
                    )

            link_active = serving_rsrp > DROP_THRESHOLD_DBM
            writer.writerow([
                sim_t, round(vx, 2), round(vy, 2), serving_gnb, serving_rsrp,
                best_gnb, best_rsrp, event, ho_latency_ms, link_active,
            ])

    traci.close()
    print(f"Done. Total handovers: {handover_count}. Log saved to: {CSV_FILE}")


if __name__ == "__main__":
    main()
