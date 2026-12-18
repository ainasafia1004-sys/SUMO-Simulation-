import os
import sys
import math
import time
import numpy as np

# Ensure SUMO_HOME is declared
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Please declare the environment variable 'SUMO_HOME'")

import traci

# ==============================================================================
# 1. SCENARIO CONFIGURATION (1 Vehicle, 4 gNBs, 1000m x 1000m Urban Grid)
# ==============================================================================
SUMO_CFG = "urban_v2x.sumocfg"
STEP_LENGTH = 0.1                # 100 ms per simulation step
FC_UU_GHZ = 3.5                  # 3.5 GHz (Band n78 C-band)
BW_UU_HZ = 20e6                  # 20 MHz bandwidth
TX_POWER_GNB_DBM = 33.0          # Urban Micro gNB Tx power (dBm)
H_GNB = 10.0                     # gNB antenna height (m)
H_UE = 1.5                       # Vehicle antenna height (m)
THERMAL_NOISE_DBM = -174 + 10 * math.log10(BW_UU_HZ) + 9.0
SINR_DROP_THRESHOLD_DB = -6.0    # Outage / Link Drop threshold

# Basic Strongest-Signal (Max-RSRP) Margin & Execution Delay
HO_MARGIN_DB = 2.0               # Simple 2 dB margin to avoid instant jitter
HO_EXECUTION_DELAY_MS = 15.0     # Typical 5G NR RACH-less / standard HO execution latency (ms)

# 4 Base Stations (gNBs) matching your Slide 5 diagram
GNB_LOCATIONS = {
    "gNB_1": (250.0, 750.0),
    "gNB_2": (750.0, 750.0),
    "gNB_3": (250.0, 250.0),
    "gNB_4": (750.0, 250.0),
}

# Urban intersection building blocks causing NLoS shadowing
BUILDINGS = [
    (380.0, 480.0, 520.0, 620.0),
    (520.0, 620.0, 520.0, 620.0),
    (380.0, 480.0, 380.0, 480.0),
    (520.0, 620.0, 380.0, 480.0),
]

# ==============================================================================
# 2. 3GPP TR 37.885 URBAN MICRO PATH LOSS & SIGNAL STRENGTH
# ==============================================================================
def check_nlos(veh_pos, gnb_pos):
    mid_x = (veh_pos[0] + gnb_pos[0]) / 2.0
    mid_y = (veh_pos[1] + gnb_pos[1]) / 2.0
    for (xmin, xmax, ymin, ymax) in BUILDINGS:
        if xmin <= mid_x <= xmax and ymin <= mid_y <= ymax:
            return True
    return False

def measure_all_gnbs(veh_pos):
    """Returns RSRP (dBm) and SINR (dB) from all 4 gNBs for the vehicle."""
    rsrp_dict = {}
    for gid, gpos in GNB_LOCATIONS.items():
        d_2d = max(math.hypot(veh_pos[0] - gpos[0], veh_pos[1] - gpos[1]), 10.0)
        d_3d = math.hypot(d_2d, H_GNB - H_UE)
        pl_los = 32.4 + 21.0 * math.log10(d_3d) + 20.0 * math.log10(FC_UU_GHZ)

        if check_nlos(veh_pos, gpos):
            pl_nlos = 35.3 * math.log10(d_3d) + 22.4 + 21.3 * math.log10(FC_UU_GHZ)
            pl = max(pl_los, pl_nlos)
        else:
            pl = pl_los

        rsrp_dict[gid] = TX_POWER_GNB_DBM - pl

    # Calculate SINR for each gNB considering interference from the other 3 gNBs
    results = {}
    noise_mw = 10 ** (THERMAL_NOISE_DBM / 10.0)
    for gid, rsrp in rsrp_dict.items():
        sig_mw = 10 ** (rsrp / 10.0)
        interf_mw = sum(10 ** (other_rsrp / 10.0) for oid, other_rsrp in rsrp_dict.items() if oid != gid)
        sinr_db = 10 * math.log10(sig_mw / (interf_mw + noise_mw))
        results[gid] = (rsrp, sinr_db)

    return results

# ==============================================================================
# 3. FUNDAMENTAL 1-VEHICLE HANDOVER SIMULATION (WITH VISUAL GUI & LOGS)
# ==============================================================================
def run_fundamental_handover():
    # Use 'sumo-gui' so you can capture screenshots of the 4 gNBs & 1 vehicle
    traci.start(["sumo-gui", "-c", SUMO_CFG, "--step-length", str(STEP_LENGTH)])

    # Draw the 4 gNBs as colored circles inside SUMO-GUI for clear screenshots
    gnb_colors = {
        "gNB_1": (0, 120, 255, 255),   # Blue
        "gNB_2": (255, 140, 0, 255),   # Orange
        "gNB_3": (0, 180, 100, 255),   # Green
        "gNB_4": (160, 32, 240, 255),  # Purple
    }
    for gid, (gx, gy) in GNB_LOCATIONS.items():
        traci.poi.add(gid, gx, gy, gnb_colors[gid], poiType="5G_gNB", layer=10)

    target_veh_id = None
    serving_gnb = None
    ho_count = 0
    step = 0

    print("=== STARTING 1-VEHICLE, 4-gNB FUNDAMENTAL HANDOVER SIMULATION ===")

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        sim_time = step * STEP_LENGTH
        vehicles = traci.vehicle.getIDList()

        # Track only the FIRST vehicle spawned (1-vehicle baseline test)
        if target_veh_id is None and len(vehicles) > 0:
            target_veh_id = vehicles[0]
            # Highlight the tracked vehicle in bright cyan in SUMO-GUI
            traci.vehicle.setColor(target_veh_id, (0, 255, 255, 255))

        if target_veh_id in vehicles:
            pos = traci.vehicle.getPosition(target_veh_id)
            speed_kmh = traci.vehicle.getSpeed(target_veh_id) * 3.6
            measurements = measure_all_gnbs(pos)

            # Initial attachment to strongest gNB
            if serving_gnb is None:
                serving_gnb = max(measurements, key=lambda g: measurements[g][0])
                init_rsrp, init_sinr = measurements[serving_gnb]
                print(f"[t = {sim_time:5.1f}s] INITIAL ATTACH -> {serving_gnb} | "
                      f"Pos=({pos[0]:.1f}, {pos[1]:.1f}) | Speed={speed_kmh:.1f} km/h | "
                      f"RSRP={init_rsrp:.2f} dBm | SINR={init_sinr:.2f} dB")

            # Basic Strongest-Signal Selection Rule: Pick candidate with highest RSRP
            strongest_gnb = max(measurements, key=lambda g: measurements[g][0])
            serv_rsrp, serv_sinr = measurements[serving_gnb]
            cand_rsrp, cand_sinr = measurements[strongest_gnb]

            if strongest_gnb != serving_gnb and cand_rsrp > (serv_rsrp + HO_MARGIN_DB):
                ho_start = time.perf_counter()
                ho_count += 1

                # Record BEFORE handover metrics
                before_gnb = serving_gnb
                before_rsrp, before_sinr = serv_rsrp, serv_sinr

                # Execute Handover to Strongest Target gNB
                serving_gnb = strongest_gnb
                after_rsrp, after_sinr = cand_rsrp, cand_sinr
                algo_time_ms = (time.perf_counter() - ho_start) * 1000.0
                total_ho_duration_ms = HO_EXECUTION_DELAY_MS + algo_time_ms

                link_status = "CONNECTED (No Drop)" if after_sinr >= SINR_DROP_THRESHOLD_DB else "OUTAGE / DROP"

                print("\n" + "=" * 75)
                print(f"HANDOVER #{ho_count} EXECUTED at t = {sim_time:.1f}s | Vehicle: {target_veh_id}")
                print(f"  * Vehicle Position & Speed : ({pos[0]:.1f} m, {pos[1]:.1f} m) @ {speed_kmh:.1f} km/h")
                print(f"  * Selection Decision Rule  : Strongest RSRP ({before_gnb} -> {serving_gnb})")
                print(f"  * Signal BEFORE Handover   : {before_gnb} -> RSRP = {before_rsrp:.2f} dBm | SINR = {before_sinr:.2f} dB")
                print(f"  * Signal AFTER Handover    : {serving_gnb} -> RSRP = {after_rsrp:.2f} dBm | SINR = {after_sinr:.2f} dB")
                print(f"  * Connection Status        : {link_status}")
                print(f"  * Handover Duration        : {total_ho_duration_ms:.2f} ms (15.0 ms 5G signaling + {algo_time_ms:.2f} ms decision)")
                print("=" * 75 + "\n")

        step += 1

    traci.close()
    print(f"Simulation Complete. Total Handovers Executed for {target_veh_id}: {ho_count}")

if __name__ == "__main__":
    run_fundamental_handover()
