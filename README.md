# Design, Analysis & Simulation of Distribution System with RMU for DISCOM
MATLAB / Simulink code package: conventional radial vs RMU-based 11 kV network

## 1. Requirements
* MATLAB R2026b (Simscape Electrical, `ee_lib` blocks) for the Simulink part
* The analysis scripts (load flow, short circuit, reliability) need no toolbox

## 2. How to run (in this order)
1. Unzip and set the folder as the MATLAB *Current Folder*.
2. Check that both model files are in the folder: `Radial_Distribution_11kV.slx` and `RMU_Distribution_11kV.slx`.
3. `main_RMU_vs_Radial` runs the load-flow, short-circuit, reliability and comparison studies. Tables print in the Command Window, and figures plus an Excel workbook go to `results/`.
4. `prepare_models_R2026b` checks and sets up the two Simulink models. Read its output; each `[WARN]` line needs a look.
5. `run_simulink_studies` simulates both models with the same fault and validates them against the load flow. It also plots voltages, fault current and consumers supplied over time, and reports the **measured** fault detection (flag, section, detection time) in the event summary and in `SimFig06_Fault_Detection.png`.
6. `run_fault_detection_tests` checks the fault detector: healthy run, S3 at 0.10 s, S3 at 0.25 s, and rejection of an unsupported section.

All data (ratings, lengths, loads, failure rates, fault settings) is in **`rmu_params.m`**. Change values there only.
To make the main script run the Simulink part too, set `p.runSimulink = true`.

See `RUN_ON_R2026b.md` for the Simulink steps in detail.

## 3. Methodology steps → files
| Phase | What | File |
|---|---|---|
| 1 | Load-flow: bus voltages, voltage profile, P/Q flow, feeder loading, losses. Also an N-1 back-feed check for the ring | `build_network.m`, `run_load_flow.m` (Newton-Raphson) |
| 2 | Short-circuit: 3-ph, SLG and L-L currents, peak current and fault level at every 11 kV and 415 V bus (IEC 60909 c-factors, sequence networks) | `run_short_circuit.m` |
| 3 | Reliability: SAIFI, SAIDI, CAIDI, MAIFI, ASAI and ENS (IEEE 1366), analytical FMEA, plus a Monte-Carlo check | `run_reliability.m`, `run_monte_carlo.m` |
| 4 | Comparative analysis: tables, figures, Excel export | `main_RMU_vs_Radial.m`, `make_plots.m` |
| – | Simulink model setup, simulation, validation and plots | `prepare_models_R2026b.m`, `simulate_models.m`, `run_simulink_studies.m`, `sim_post.m` |
| – | Measured fault detection and section indication (no tripping) | `install_fault_detector.m`, `fault_status_indicator.m`, `fault_section_label.m`, `detection_table.m`, `plot_fault_detection.m`, `run_fault_detection_tests.m` |

## 4. Network studied (representative design; adjust with your guide)
```
66 kV grid (1500 MVA) ─ 66/11 kV 10 MVA ─ 11 kV bus
  CB_A ─S1─ N1 ─S2─ N2 ─S3─ N3 ─S4(NOP)─ N4 ─S5─ N5 ─S6─ N6
  CB_B ──────────────────────S7────────────────────────────┘   (RMU only)
```
* Cable: 11 kV 3C×300 mm² Al XLPE. Sections are 1.5/1.2/1.4/1.0/1.3/1.2 km, and the 1.6 km closing link S7 exists only in the RMU design.
* Each node has an 11/0.433 kV DT (1000/630/1000/630/1000/630 kVA) loaded to 80 % at 0.9 pf, serving 1580 consumers in total.
* **Radial:** S1–S6 with a single feeder CB and no alternative path.
* **RMU:** a 3-way RMU (2 ring load-break switches + 1 tee-off VCB) at every node. The ring is operated open, with the NOP at the N3 end of S4. Supply is not restored automatically; the ring is used for the N-1 back-feed check and for manual switching.

## 5. Expected results (default data)
| Parameter | Radial | RMU manual |
|---|---|---|
| Min 11 kV node voltage (pu) | 0.974 | 0.990 |
| Min LV voltage (V) | 410.8 | 417.6 |
| Peak losses 11 kV + DT (kW) | 92.0 | 52.7 |
| Energy loss (MWh/yr) | 348 | 199 |
| Max section current (A) | 213 | 113 |
| Ik3 at far node N6 (kA) | 3.08 | 4.76 |
| SAIFI (int/cust/yr) | 0.512 | 0.316 |
| SAIDI (h/cust/yr) | 5.03 | 0.56 |
| ENS (MWh/yr) | 10.6 | 1.18 |

These values were cross-checked against an independent Python implementation; confirm them against a MATLAB run before quoting.

* In the radial model, all 1580 consumers stay off until repair.
* In the RMU model, the ring is not switched automatically, so consumers downstream of the fault also stay off until repair.
* The real manual switching time (1 h) is used in the reliability study.

## 6. Scope
* Protection (relay tripping) and automated RMU switching are not modelled. The Simulink models show the fault, the network response and a **measured fault indication** only.
* The Simulink fault is not cleared, so the fault stays on for the whole simulation run.
* **Fault detection and section indication** (both models): a three-phase current sensor `I_Fault_S3` sits in series with the physical fault branch `Fault_S3` (split node of S3, N2–N3). The `Fault_Detector` subsystem takes the one-cycle RMS of that measured current, picks up at 200 A, needs the pickup to last 5 ms, and then latches. The model shows "No fault detected" or "Fault detected — S3 (N2–N3)" while it runs. The flag is never set from `p.sim.tFault` or the injection command, and the detector drives no breaker. Settings are in `rmu_params.m` (`p.det`).
* **Supported fault section: S3 only.** It is the only section with a physical fault branch in the models. Any other `p.sim.faultSec` is rejected with an error that says how to add a section. `p.sim.faultEnable = false` runs a healthy case.

## 7. Assumptions
All ratings and failure rates are representative of Indian DISCOM practice and are marked as assumptions in `rmu_params.m`. Replace them with your DISCOM's or your guide's data before final results. Substation-level equipment common to both designs is excluded from the reliability comparison.
