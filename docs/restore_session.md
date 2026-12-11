# Restore the saved laboratory session

The recovery ZIP contains the project source and `session_backup/workspace/`, including the frozen simulator files, reports, screenshots, particle arrays, original scenes, and portable flattened baseline/current scenes. SHA-256 manifests protect both source and saved workspace files. The original online robot references are preserved for provenance; the portable scenes embed the resolved robot geometry. Their only remaining shader asset is `OmniPBR.mdl`, supplied by Isaac Sim.

The original runtime was Isaac Sim **6.0.1-rc.7+release.42383.32955d8d.gl**, Python 3.12.13, OpenUSD 25.11, PhysX extension 110.1.13, on an L40S with driver 595.71.05. Full details are in `session_backup/workspace/phase1/session_state.json`. The old container was locally named `isaac-lab-vscode`; this name is not a downloadable image tag. Use a compatible Isaac Sim installation with its bundled NumPy, SciPy, Kit, PhysX and OmniPBR shader. No provider-specific robot code is required. Other simulator versions/hardware require renewed physics checks.

## Restore on another instance

1. Copy the recovery ZIP to the new machine and extract it. Open a terminal in its `isaac_sim_402` directory. Use the Python bundled with Isaac Sim, not an unrelated system Python.
2. Restore into the simulator container's writable `/workspace`. Existing launchable folders are fine, but the destination must not already contain the project's saved files. The installer verifies the saved checksums before copying and refuses project-file overwrites:

```bash
/isaac-sim/python.sh scripts/install_phase1_workspace.py --restore-from session_backup/workspace
```

The installer uses the portable robot baseline as `/workspace/chemistry_lab_robot.usda`, so replay does not need the NVIDIA robot URL. To test file restoration elsewhere, append `--workspace /some/empty/folder`; the live runner still expects its actual files under `/workspace` inside Isaac Sim.

3. In the running Isaac Sim GUI's Script Editor, start a fresh particle test:

```python
LAB_MODE = 'pour_trial'
exec(open('/workspace/phase1/run.py').read())
```

This recreates the test fixture, checks containment and attempts the pour. It intentionally pauses holding the cylinder afterward. The saved position correction is 10 mm opposite the stream direction; the final commanded tilt remains -120 degrees and the configured final outlet height remains 30 mm. Require `success: true` in `/workspace/phase1/pour_trial_report.json` before claiming the pour passed.

For visual inspection of the last saved scene, open `/workspace/phase1_current_portable.usda`. This is a scene snapshot, not an automatic continuation of the experiment. Python tasks, controller objects, PhysX solver/contact caches and browser sessions do not survive shutdown. The saved numerical/controller state and logs support investigation, but exact continuation halfway through an action is not implemented. Restart from the baseline for repeatable trials.

The hand-written full workflow remains accessible with `LAB_MODE = 'experiment'` before the same start command. It is unfinished and still uses analytical chemistry rather than measured salt mass, dissolution or final solution volume. Historical transfers without valid geometry evidence cannot be resumed as verified preparation.

## State at shutdown

- The 71-action full attempt reached 34/71 with supervised recoveries; it did not complete.
- The -105 degree water trial captured 75.952 mL, retained 4.008 mL and spilled 0.040 mL; insufficient drainage failed acceptance.
- The following -120 degree configuration stopped on spilling near 115 degrees. A supervised 9.978 mm horizontal correction preserved tilt and left estimated totals of 71.728 mL captured, 4.600 mL spilled, 3.176 mL retained and 0.496 mL in flight.
- The saved 10 mm correction has not passed a clean replay. The current scene is paused, not successful.
- Liquid counts represent assigned particle mass/density, not calibrated volumetric measurements. Salt addition, dissolution, final-volume adjustment and cleaning effectiveness remain modeled. The MLLM is not connected.
- Next: fresh replay of the position correction, finish/validate preparation and cleanup, run the complete sequence repeatedly, connect and evaluate the MLLM, then record the demonstration and report.

## Save another session

With the simulator paused after a run and the command bridge active, from the Windows project directory:

```powershell
.\.venv\Scripts\python.exe scripts/lab_remote.py snapshot
.\.venv\Scripts\python.exe scripts/lab_remote.py backup
.\.venv\Scripts\python.exe scripts/package_project.py --session
```

`lab_remote.py` currently reads its SSH alias from `BREV_HOST` (default in the script) and uses the `vscode` container; run `brev refresh` in WSL and update the alias for a different instance. GUI replay and the installer do not use that SSH alias. Backups exclude command queues, temporary files, environments, credentials and Git metadata. The source and recovery archive include uncommitted project changes; no Git push is required to recover this bundle. Keep the ZIP and its `.sha256` file on your local computer.
