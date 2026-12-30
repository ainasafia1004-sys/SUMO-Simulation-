# SUMO-Simulation-

Baseline 1-vehicle, 4-gNB urban intersection handover simulation in Eclipse SUMO 1.29.0 using Python (`traci`) and a Max-RSRP selection rule with a `2.0 dB` hysteresis margin.

## Files to Run

* **`run_handover.py`** — Main simulation script. Builds the centered 600 m × 600 m network (`intersection.net.xml`), places four base stations (`gNB_1` to `gNB_4`), launches `sumo-gui`, logs every `0.5 s` step to `handover_log.csv`, and prints handover events in the terminal.
* **`plot_rsrp.py`** — Reads `handover_log.csv` and plots serving-cell RSRP, all four candidate gNB curves, and the handover marker into `rsrp_vs_time.png` using `matplotlib`.
* **`intersection.nod.xml`, `intersection.edg.xml`, `intersection.rou.xml`** — SUMO node, road edge, and single-vehicle (`veh0`) west-to-east route definitions.
* **`handover_log.csv`** and **`rsrp_vs_time.png`** — Saved trace and generated plot from the verified baseline run.
* **`simulation.py`** — Earlier 2-vehicle, 1000 m × 1000 m draft kept for reference (not used for the baseline results below).

## How to Run

1. Install Eclipse SUMO (with `SUMO_HOME`, `PATH`, and `PYTHONPATH` configured) and `matplotlib`:

```bash
pip install matplotlib
```

2. Run the handover simulation (`gnbs.add.xml`, `intersection.net.xml`, and `intersection.sumocfg` are generated automatically):

```bash
python run_handover.py
```

3. Generate the RSRP vs. time figure from the logged trace:

```bash
python plot_rsrp.py
```

## Baseline Results (Max-RSRP, 2.0 dB Hysteresis)

| Metric | Recorded Value |
| :--- | :--- |
| Initial attach (`t = 0.5 s`) | `gNB_3` (`-56.77 dBm`) |
| Handover time | `25.5 s` |
| Serving RSRP before handover (`gNB_3`) | `-59.17 dBm` |
| Target RSRP after handover (`gNB_4`) | `-56.94 dBm` (`+2.23 dB` gain) |
| Handover execution latency | `30.0 ms` (`30.0 ms` modeled control-plane baseline) |
| Link status vs. `-110.0 dBm` drop threshold | Active (no link drop) |

![Serving and candidate gNB RSRP vs. simulation time](rsrp_vs_time.png)

![Centered 4-gNB urban intersection layout in SUMO 1.29.0](Layout%20Proof%20(SUMO).JPG)

