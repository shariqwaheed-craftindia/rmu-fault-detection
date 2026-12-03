# Running the project on MATLAB R2026b

## Why the old build failed
`build_simulink_models.m` builds the models from Specialized Power Systems
blocks (`powerlib`, `powergui`). R2026b uses Simscape Electrical (`ee_lib`)
blocks, so that builder stops with `Block "powergui" not found`.

On R2026b, use the two models in this folder instead. They are the `ee_lib`
models, and `prepare_models_R2026b` sets them up for the study.

## Steps
1. Put this folder on the MATLAB path and set it as the current folder.
2. Confirm the two model files are present:
   - `Radial_Distribution_11kV.slx`
   - `RMU_Distribution_11kV.slx`
3. Run `prepare_models_R2026b`. It makes a backup of each model
   (`*_backup_before_R2026b.slx`), then:
   - removes the protection blocks (relay chart, command delay, FPI logs)
   - sets each breaker to a fixed state: closed, with the RMU normally open
     point (S4) open
   - sets StopTime = 0.70 s and the fixed step = 50 us
   - sets the three-phase-to-ground fault on section S3, at t = 0.10 s
   - installs the measurement-based fault detector (see below)
   - checks the logged signals, cables, source, transformers and loads
     against `rmu_params.m`
   The output lists each check as `[OK]`, `[WARN]` or `[NOTE]`.
   It is safe to run again: the detector is rebuilt each time, never
   duplicated or lost, and the `*_backup_before_R2026b.slx` files are never
   overwritten.
4. Run `run_simulink_studies` (simulation, validation, figures, measured
   fault detection).
5. Run `run_fault_detection_tests` (detector validation, see below).
6. Run `main_RMU_vs_Radial` (full comparison and Excel file).

## Fault detection and section indication
`prepare_models_R2026b` adds the same detector to both models
(`install_fault_detector.m`). It only measures and indicates. It drives no
breaker, relay or switch. All switching devices stay on their fixed
Constant commands, and the setup checks that on every run.

- **Measurement:** a three-phase current sensor `I_Fault_S3` is placed in
  series with the physical fault branch `Fault_S3`, at the split node of S3
  (between `Cable_S3_a` and `Cable_S3_b`, N2–N3). Section currents are not
  used: during an S3 fault S1, S2 and S3 all carry the fault current, and in
  the radial model S1 already carries about 200 A before the fault.
- **Rule (`p.det` in `rmu_params.m`):** one-cycle (20 ms) trailing RMS per
  phase. Pickup when the largest phase is at or above 200 A. The pickup must
  hold for 5 ms (100 samples), then the flag latches. A healthy branch carries
  only the fault block's leakage (1e-4 S x 6.35 kV = 0.64 A), so startup
  and normal load cannot reach the pickup. A bolted S3 fault draws several kA.
- **Section:** the reported section is the section of the sensor that picked
  up. It is set by where the fault is wired, never by `p.sim.faultSec`.
- **During a run:** the annotation `FAULT DETECTOR STATUS` (top left of the
  detector) shows `No fault detected` and then
  `Fault detected — S3 (N2–N3)  (detected at t = ... s)`. The Command Window
  prints the same line. `Fault_Section_Display` shows the code (0 = none,
  3 = S3), and `Scope_Fault_Detector` plots the RMS current, the flag and the
  section.
- **Logged:** `fault` (measured flag; the old `Fault_Status` step at 0.20 s
  has been removed), `faultSec`, `Ifault`, `IfaultRms`.
- **After a run:** `SIM{i}.det` gives `tInjected` (the command),
  `tOnsetMeasured`, `tDetect`, the latency from injection and from onset, the
  section and the status text. The event summary table and
  `results/SimFig06_Fault_Detection.png` show the same data.
- **Supported sections: S3 only.** Any other `p.sim.faultSec` stops with
  `prepare_models_R2026b:faultSec` before a model is changed. To add section k,
  split `Cable_Sk` into `Cable_Sk_a` / `Cable_Sk_b` in **both** models, put a
  `Fault_Sk` block on the split node, and add k to `p.det.sections`. The
  setup then instruments it and the label follows automatically.
- **Healthy run:** set `p.sim.faultEnable = false`.

### Validation commands (MATLAB R2026b)
```matlab
cd <this folder>
prepare_models_R2026b          % twice in a row: the second run must give the same [OK] lines
prepare_models_R2026b
run_simulink_studies           % default S3 ABCG at 0.10 s
run_fault_detection_tests      % healthy, S3 @ 0.10 s, S3 @ 0.25 s, faultSec = 5 rejected
```
`run_fault_detection_tests` prints a PASS/FAIL line per check and writes
`results/FaultDetection_tests.mat/.csv` and `results/SimFig07a..c_*.png`.
At the end it puts the models back to the default case.

## What to check in the output
- Every `[WARN]` line needs a look in the model before you trust the results.
- `[NOTE]` on the transformer windings: the models use Y-Y, while the
  design text mentions a Dyn11 DT. Decide which one the report uses, and make
  the model match.
- If the fault type is not found, the message lists the enum values the
  R2026b fault block accepts. Select the three-phase-to-ground one in the
  block dialog, then re-run.

## Notes
- Do not run `build_simulink_models` on R2026b. It is kept for R2025 and
  earlier releases, which have the Specialized Power Systems library.
- Protection is not modelled. With no breaker tripping, the fault stays on
  for the whole run (to 0.70 s). The fault detector only indicates the fault.
