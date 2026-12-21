# Chemistry laboratory robot in Isaac Sim

Undergraduate Honors Option prototype: a 12 x 13 m laboratory (approximately 1,679 ft?), four functional areas and a Ridgeback Franka mobile manipulator preparing nominal 100 mL of 0.1 M NaCl, then cleaning up.

The hand-authored full plan has 71 primitive actions expanding the proposed 28 workflow steps. Local validation passes; the full simulator sequence is still being debugged. Individual successful actions are not proof of complete or repeatable task success. Consult the current run report.

For the saved session, portable robot assets, exact runtime versions and restart commands, see [restore instructions](docs/restore_session.md). The recovery ZIP includes uncommitted source and simulator evidence; it does not depend on the old instance remaining available.

## Reproduce the recorded NaCl run (pre-weighed, 13 steps)

This reruns the run described in `docs/report.md`: the robot executes the plan Claude wrote (`plans/mllm_preweighed_plan.json`).

**Requirements:** Isaac Sim 6.2.0 (the run used 6.2.0-rc.14, from the Brev Isaac Launchable with the `kit` variant) on an NVIDIA RTX GPU (tested on an L40S). The simulation runs at about 0.13× real time, so a full run takes about 2.5 hours.

**To inspect the scene only:** open `scenes/nacl_preweighed_start.usda` in Isaac Sim (File > Open). It is the start state exported from Isaac Sim: tables A–C, scale, glassware, settled water and salt particles, and the robot. Pressing Play there only runs physics; the robot does not move. The robot's actions come from `lab_runtime/`, as below.

**To run the experiment:**

1. Build the runtime package from the repository: `python scripts/package_project.py --runtime` (creates `dist/lab_runtime.zip`).
2. Inside the Isaac Sim container, from the repository folder:

   ```bash
   cp scenes/chemistry_lab_robot_portable.usda /workspace/chemistry_lab_robot.usda
   mkdir -p /workspace/phase1
   /isaac-sim/python.sh -m zipfile -e dist/lab_runtime.zip /workspace/phase1
   ```

   `chemistry_lab_robot_portable.usda` is the base room with the robot embedded, so no internet assets are needed.
3. Start Isaac Sim (`/isaac-sim/runheadless.sh` on the Launchable; the GUI is at `<instance address>/viewer`). Open **Window > Script Editor** and run:

   ```python
   LAB_MODE = 'sequence'
   LAB_PLAN = '/workspace/phase1/mllm_preweighed_plan.json'
   exec(open('/workspace/phase1/run.py').read())
   ```

   The code builds the scene, lets the water and salt settle, and runs the 13 actions. Do not press Play/Stop or open another scene during the run. The on-screen panel shows the current step and measurements.
4. Results: `/workspace/phase1/sequence_report.json` is updated during the run; the final report is also saved as `/workspace/phase1/history/<run id>_sequence_report.json`.

To run the hand-written reference plan instead, use `LAB_PLAN = '/workspace/phase1/preweighed_plan.json'`.

## Run on the existing Brev machine

From a cloned repository inside the Isaac Sim container:

```bash
/isaac-sim/python.sh scripts/install_phase1_workspace.py
```

Then in **Isaac Sim > Window > Script Editor**:

```python
exec(open('/workspace/phase1/run.py').read())
```

The default is now the **isolated particle pour test**, not the full workflow. It sets an empty beaker and a cylinder preloaded with nominal 80 mL on the workbench, checks upright containment, grasps the cylinder, attempts a pour, and measures capture/spill. It pauses holding the source at the test pose; it does not return the cylinder unless `pour_trial.return_source` is enabled. This fixture does not demonstrate collection or water measurement. The panel reports measured particle counts and failures. Starting again rebuilds the scene from the baseline; pressing Play alone does not replay an experiment. Do not press Play/Stop or open another scene during execution.

To explicitly run the unfinished full workflow instead:

```python
LAB_MODE = 'experiment'
exec(open('/workspace/phase1/run.py').read())
```

The full workflow still uses analytical liquid bookkeeping; the particle backend is currently limited to the isolated test. Failed historical transfers without geometry evidence cannot be resumed as verified preparation.

Developer commands from this Windows repository use the existing authenticated WSL SSH connection, not a new machine:

```powershell
.\.venv\Scripts\python.exe scripts/lab_remote.py status
.\.venv\Scripts\python.exe scripts/lab_remote.py resume
.\.venv\Scripts\python.exe scripts/lab_remote.py backup
```

Resume preserves completed work only in the live session and checks that hand state matches the logical checkpoint. A partial failed action can require inspection or a supervised reset; these must be reported as recovery. There is no automatic cross-process restoration from a USD checkpoint.

## Architecture

| Component | Purpose |
| --- | --- |
| `lab_runtime/scene.py` | Reachable runtime layout, hollow glassware references, bottles, tray, open sink/bin, contact settings |
| `lab_runtime/robot.py` | Native planar base drives, IK from USD joint frames, grasps, placements, vessel tilts, rod and sink motions |
| `lab_runtime/skills.py` | Action contracts, shared analytical chemistry state, full-plan preflight, A* base routes |
| `lab_runtime/workflow.py` | Single sequence executor, progress panel, modeled content visuals, reports and checkpoints |
| `lab_runtime/glassware.py` | Procedural vessel assets, graduations and matching visual fill geometry |
| `lab_runtime/liquid.py` | GPU PBD particle setup, initial seeding and disjoint capture/spill accounting |
| `lab_runtime/devtools.py` | Optional authenticated-SSH/file bridge, status, capture and cancellation |
| `plans/nacl_plan.json` | Full 71-action baseline; no MLLM has generated it |
| `plans/collection_plan.json` | Earlier two-vessel diagnostic plan |
| `configs/lab_layout.json` | Original baseline dimensions, supports, semantic stations and slots |
| `configs/phase1_collection.json` | Explicit adapted physical poses and demonstration assumptions for the runtime |
| `configs/robot_spec.json` | Observed asset/joint paths and remaining validation limits |
| `scripts/build_lab_usd.py` | Deterministic standard-library baseline USDA generator |
| `scripts/mock_execute.py` | Offline entry point for the shared analytical model |

The original baseline scene is preserved. Runtime shelf heights, graspable object dimensions and slots are deliberately adapted for reach. Geometry is approximate procedural USD, not manufacturer CAD or calibrated volumetric equipment. Temporary probe scripts were consolidated into this package.

## Physical and modeled behavior

The base uses the asset's x/y/yaw planar joints, not wheel odometry or ROS navigation. The full prototype uses bounded drive interpolation and A* routes against inflated furniture rectangles. Translation drive stiffness is 50,000, damping 2,200 and force limit 2,000 N; the waypoint tolerance remains 35 mm. This does not provide a general arm collision planner.

Beaker and cylinder grasps use finger collisions and friction. The thin rod, weigh boat and reagent bottles use explicitly assisted fixed physics joints after pregrasp alignment. Joint frames preserve the current relative pose and joints are removed before release. This is not friction-grasp validation. No object teleport is used during an action; supervised resets between failed attempts are separately logged.

Preparation macros grasp, tilt and replace vessels, move the rod inside the beaker, and position/tilt tools at the sink. These motions require live validation. **Salt dose, water measurement, final solution volume, dissolution and cleaning effects are analytical bookkeeping.** Content meshes and rinse streams are illustrations, not liquid or granular physics. Caps are assumed removable; robot cap manipulation is absent. There is no force-based balance or meniscus sensor.

The chemistry model uses 0.5844 g NaCl, initially 80 mL water, mixing, an explicit adjustment to 100 mL final solution volume, mixing again, and verification/recording before cleanup empties the beaker. The recorded result is retained after disposal. The apparatus does not establish calibrated analytical preparation. Sink disposal is a simulation assumption, not real laboratory disposal advice.

The MLLM is not connected. Its intended role is to read screenshots, objects and available skills and produce JSON actions. The current hand-written plan is the baseline needed before measuring generated-plan quality. The planning contract is in `agent/planner_prompt.md`; arbitrary generated Python is not accepted.

## Local checks

```powershell
python scripts/validate_project.py
python scripts/mock_execute.py
python -m unittest discover -s scripts -p "test_*.py"
python scripts/build_lab_usd.py
```

The 41 offline tests cover plan/chemistry failures, hand and station preconditions, final-volume adjustment, recording before cleanup, nonfinite inputs, obstacle routes, USD structure, outlet/clearance checks, particle seeding, disjoint accounting and particle-floor coverage/interior height. Optional parsing/asset tests require `usd-core`; local `usd-core` does not install Isaac Sim or validate PhysX behavior.

## Results and portability

- `/workspace/phase1/experiment_report.json`: current full-workflow progress, modeled measurement, assistance, recovery and failure details.
- `/workspace/phase1/pour_trial_report.json`: isolated particle test, startup containment, capture/spill and acceptance results; inspect `success` before claiming a successful pour.
- `/workspace/pour_trial_checkpoint.usda`: particle test checkpoint, including failures.
- `/workspace/phase1/events.json`, `history/`, `evidence/`: action events, per-run logs and screenshots.
- `/workspace/experiment_checkpoint.usda`: latest exported checkpoint.
- `/workspace/experiment_solution.usda`: recorded solution state before cleanup.
- `/workspace/experiment_completed.usda`: written only after the full sequence finishes.
- `/workspace/phase1_completed.usda`, `phase1/run_report.json`: earlier collection-only result, not full experiment completion.

`lab_remote.py backup` downloads the allowlisted stages and runtime directory into `artifacts/phase1/`. Keep the `phase1/glassware` assets alongside scenes when moving to another provider. Git clone/pull plus the installer is supported; `scripts/package_project.py` also provides an optional portable ZIP. Neither route includes virtual environments or credentials. No script creates additional cloud instances.

## Dependencies and API notes

Isaac Sim supplies Kit, OpenUSD, PhysX, NumPy and SciPy. The UI panel uses bundled `omni.ui.Window`, `VStack`, `Label` and `Button`. Assisted handling uses `UsdPhysics.FixedJoint` body relationships and body-relative joint frames, excluded from articulation expansion. Rigid-body feedback uses `omni.physx.get_physx_interface().get_rigidbody_transformation()` (position plus quaternion in x/y/z/w order) to avoid treating stale USD transforms as physical measurements. Static scene transforms still use OpenUSD. No extra simulator pip dependencies are introduced.

The isolated liquid test uses bundled `omni.physx.scripts.particleUtils`, `physicsUtils` and `PhysxSchema` to create a GPU PBD particle system, particle set and water-density material. It requires an NVIDIA GPU and cannot be validated with local `usd-core`. Nominal 80 mL is represented by 10,000 particles at 2 mm spacing and assigned mass/density; this is not calibrated water or a meniscus measurement. The GPU test uses 480 physics steps/s and box floor colliders extended downward to 10 mm without changing the vessel interior floor. Earlier 120 Hz containment failed. Readback uses simulated particle positions; particles are seeded only during setup. See [NVIDIA particle configuration and limitations](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/109.0/dev_guide/particles/particles.html).

Pour control computes outlet coordinates from the measured vessel pose, checks rim clearance and collider overlap, and targets 2 mm TCP position / 2 degree orientation tolerance. The isolated test uses an assisted cylinder grasp. Feedback targets and particle accounting are acceptance checks, not proof that every trial succeeds.

`pour_trial.outlet_bias_m` shifts the pouring origin opposite the cylinder's horizontal outlet direction. The current 10 mm shift compensates for the observed spill on the far side of the beaker; the angle remains -120 degrees and the configured final outlet height remains 30 mm. This position correction needs a fresh particle replay before claiming improved transfer success. Moving only the base while compensating with the arm would leave the pouring origin unchanged, so the offset is applied to the tool target as well as the base setup.

References: [Kit UI](https://docs.omniverse.nvidia.com/kit/docs/omni.ui/2.26.5/API.html), [OpenUSD physics schema](https://openusd.org/release/api/usd_physics_page_front.html), [PhysX Python pose API](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/extensions/runtime/source/omni.physx/docs/api/python.html).

See [runtime instructions and development evidence](docs/phase1_collection.md), [experiment procedure](experiment/experiment_instruction.md), and [Brev setup/backup notes](deploy/brev/README.md).

Assisted grasps freeze the fingers at their measured contact opening and temporarily filter hand/finger contacts with the tool, avoiding redundant contacts fighting the grasp joint. Tool/world contacts stay enabled; the filter is removed on release. Robot articulation and handled bodies use 64 position / 16 velocity solver iterations.


Supervised recovery is centralized in `lab_runtime.devtools.reset_object`. It refuses to run during an active experiment or with an occupied hand. It retracts the hand, uses bundled `isaacsim.core.prims.SingleRigidPrim` to reset the actual actor pose and both velocities, checks that it settles, and logs the reset. This is explicitly a teleport between failed attempts, never an experiment action. The reset API uses scalar-first (w/x/y/z) quaternions, unlike the PhysX pose reader. This legacy API is available in the pinned 6.0.1 runtime; see [its NVIDIA API reference](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/py/source/deprecated/isaacsim.core.prims/config/python_api.html).

For assisted objects, hand/finger contacts are filtered during approach, the fixed joint attaches at the aligned pregrasp pose, and the fingers close to the nominal object width. On release the fingers open before the joint detaches. This prevents lightweight props from being knocked away, and is a deliberate assisted-grasp approximation. Beaker and cylinder contacts remain physical friction grasps.


Pour accuracy review: earlier modeled transfers are not proof of successful physical pouring. New guards target the actual low rim/neck outlet rather than vessel centers, check a vertical virtual stream footprint against the receiving aperture with a 3 mm stream-radius assumption and 3 mm margin, reject receiver tilt or incorrect source tilt, and test conservative boxes from actual collision prims against vessels and laboratory surfaces. Sampled predicted motion is checked before pouring; actual clearance is monitored during the motion. Held-vessel axis changes over 10 degrees relative to the hand stop execution. Pour-related chemical bookkeeping updates only after an accepted geometry result and successful macro completion. These checks are necessary geometry tests, not fluid dynamics, measured capture volume, or proof of zero spill.

The rejected historical run cannot be resumed as a validated run: it contains transfers without geometric evidence. A fresh run must collect an accepted geometry record for every preparation transfer. The read-only corrected pose passes static outlet/clearance checks, but its robot grasp and motion have not been demonstrated. Flow capture and spill amounts remain unimplemented.
