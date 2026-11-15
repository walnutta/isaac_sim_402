# Two-hour Brev trial

Use the official Isaac Launchable. Its current README documents Isaac Sim 6.0.1 and browser VS Code plus Kit App Streaming. The active trial target is 6.0.1; record the actual runtime separately and do not claim the earlier 6.2 robot catalog research has been verified on 6.0.1. Inspect actual runtime version before loading assets or implementing controllers.

Official deployment: https://brev.nvidia.com/launchable/deploy/now?launchableID=env-35JP2ywERLgqtD0b0MIeK1HnF46

Instructions: https://github.com/isaac-sim/isaac-launchable

## Before starting paid time

Review the displayed price, terms, GPU/RAM, disk and stop/start capability. Prefer the launchable's tested AWS setup; its current README says Crusoe is incompatible. The account-specific price and capacity are not visible without the console. A two-hour trial is a user-managed time budget, not an automatic billing cap. Set a two-hour timer at deployment and a backup reminder at 100 minutes. Startup and shader compilation can consume trial time. Closing the browser does not stop billing. Stopped disks can still cost money.

Local bundle: `dist/isaac_lab_transfer.zip`, built with `python scripts/package_project.py`. It contains the generated scene and allowlisted source files, excludes virtual environments and Git, and adds SHA-256 checksums. Review the archive before upload if you have edited any configuration to contain credentials. Keep the local copy intact.

## Deploy and connect

1. Open the official link, sign in and inspect the chosen hardware and total price. Deploy the Launchable after reviewing these details. No separate custom Docker build is needed for this route.
2. Wait until the instance and setup are ready. Open its Secure Link/Shareable URL and authenticate to reach browser VS Code.
3. Upload the ZIP into a writable project folder using browser VS Code's Explorer upload control (or drag/drop). Do not extract it into Isaac Sim's installation.
4. In VS Code's terminal, from the folder containing the uploaded archive, extract:

```bash
python3 -m zipfile -e isaac_lab_transfer.zip .
cd isaac_sim_402
python3 scripts/validate_project.py
python3 scripts/mock_execute.py
```

Use the workspace location recommended by the live environment README. Record its absolute path with `pwd`; confirm that folder is on persistent storage. Do not assume a path inside one container is visible inside another.

5. Follow the live environment README to launch Isaac Sim. The current official quick start uses `/isaac-sim/runheadless.sh`, then the same site with `/viewer` for the interactive streamed GUI. Despite its name, this launch script provides the GUI through streaming. Keep one viewer tab open.
6. In Isaac Sim use File > Open to open the extracted `scenes/chemistry_lab.usda`. Use the absolute path recorded above. If unavailable from the GUI container, use the launchable's shared workspace path documented in its README rather than moving files into a system directory.

## Session goals and evidence

0-30 minutes: reach the GUI, record actual Isaac Sim version and GPU/driver, upload/open the scene and capture an overview. If infrastructure is still broken at 30 minutes, inspect logs and reassess rather than spending the entire session blindly retrying.

30-60 minutes: run the scene for approximately ten seconds; inspect support contacts, instability and falling objects. Save screenshots and written observations. No offline check substitutes for these results.

60-100 minutes: locate Ridgeback Franka using this runtime's asset browser/catalog. Save its actual asset path, joint names and any loading errors. Test basic joint/gripper movement only if loading and stability succeed; no promise of a completed grasp within the trial.

100-120 minutes: stop experiment work, save and verify backups, then stop the instance in Brev. Verify the dashboard state. If the chosen offer lacks stop/start, back up everything before terminating it; termination deletes instance data.

## Backup before leaving

Save scene edits as `scenes/chemistry_lab_trial.usda`, leaving the generated baseline intact. Keep results inside a `session_results` folder in the extracted project. Record version, GPU/driver, asset roots, installed extensions and actual launch command in `session_results/environment.md`.

To archive project changes from the parent folder:

```bash
python3 -m zipfile -c brev_trial_results.zip isaac_sim_402
```

This archives everything under that project folder, so do not put credentials or large caches there. Download the ZIP through browser VS Code. Verify locally that the ZIP opens and contains scene edits, configs, scripts and evidence before stopping/terminating the machine. No backup helper automatically stops the instance.

Remote robot references are not embedded by saving a scene. Record their URLs and preserve any custom assets with relative references. Before migrating, use USD dependency collection/packaging if available, or copy all required referenced files while preserving structure. Portability of the code does not guarantee asset availability or identical physics across versions.
