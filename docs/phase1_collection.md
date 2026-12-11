# Laboratory experiment runtime

## How to run

After cloning this repository into the Brev browser IDE, use its terminal:

```bash
/isaac-sim/python.sh scripts/install_phase1_workspace.py
```

Then inside **Isaac Sim**, Window > Script Editor:

```python
exec(open('/workspace/phase1/run.py').read())
```

This is the supported operator entry point. It resets a separate test scene from the original lab/robot baseline, starts physics and runs the full 71-action workflow. The full experiment is under live validation. It ignores a duplicate start while a run is active. The separate diagnostic snippets were removed; all runtime await statements are inside asynchronous functions.

Expected behavior: collect beaker, cylinder, rod, NaCl and water; move to the balance, tare and model the salt dose; transfer and mix, adjust final solution volume and record it; dispose of the weigh boat, take used tools to the sink, return everything and go back to the start. Vessel tilts and rod motion are demonstration macros. Quantities, dissolution and cleaning effects remain analytical. Rod, weigh-boat and reagent-bottle grasps use explicitly assisted fixed physics joints. Beaker and cylinder use finger friction. The progress panel shows the active action and any failure. Do not claim completion unless the full report succeeds.

Cancel through Script Editor:

```python
import builtins
builtins._phase1_run_task.cancel()
```

Cancellation pauses simulation. Do not open another scene or press Stop during a run. Starting a new run resets the trial; it is not a continuation after a failure.

## Files and feedback

- `/workspace/phase1_collection.usda`: initialized collection scene.
- `/workspace/phase1_completed.usda`: exported completed scene, only after success.
- `/workspace/phase1/run_report.json`: earlier two-vessel collection report.
- `/workspace/phase1/experiment_report.json`: current full workflow completion, modeled result, assistance and failures.
- `/workspace/experiment_checkpoint.usda`: latest exported full-workflow checkpoint.
- `/workspace/experiment_solution.usda`: solution state before cleanup.
- `/workspace/experiment_completed.usda`: written only after the full workflow finishes.
- `/workspace/phase1/events.json`: current event log.
- `/workspace/phase1/history/`: per-controller event logs.
- `/workspace/phase1/glassware/`: the referenced portable USD assets. Keep these alongside exported scenes when transferring.

The single GUI entry point also starts the optional file-based developer runner in `lab_runtime/devtools.py`. Commands arrive through authenticated SSH and execute on Kit's main event loop. No externally accessible Python command server is opened. `scripts/lab_remote.py` consolidates status, inspection, capture, cancellation, installation and project-only backup. It is not needed for normal GUI operation. Its `resume` command retries a stopped full-workflow action without resetting completed work, provided logical and physical hand states still match. This requires the existing live session; restoring a checkpoint in a fresh process is not implemented.

## Geometry and model choices

The collection scene uses hollow procedural beaker and graduated-cylinder meshes, open rims, printed volume marks and a cylinder foot. Convex wall segments and bottom/foot colliders give an open vessel collision shape rather than a filled convex hull. These are authored USD models with approximate dimensions, not manufacturer CAD or certified volumetric glassware. The rest of the laboratory remains a simplified environment.

Shelf height is 0.8 m for this small mobile arm's reach; source and placement locations differ from the original symbolic proposal. The baseline scene/configuration is preserved. The beaker is 60 mm in outer diameter and 150 mm tall. The cylinder tube is 36 mm in outer diameter, 250 mm tall overall, with a 70 mm foot. Each has an assumed 80 g mass. Geometry and physics tuning are specific to this demonstration.

The catalog Ridgeback Franka uses driven planar x/y/yaw joints, not a simulated wheel-drive controller. `navigate` interpolates those drives and checks the collection furniture/room clearance. It does not implement ROS navigation, general obstacle mapping or wheel odometry.

The arm solver uses NumPy and SciPy supplied in the Launchable. It reconstructs forward kinematics from the USD joint frames and solves inverse kinematics within the model's limits. Angular USD drive targets are degrees; prismatic targets are meters. Small approach segments and pose checks do not constitute general collision-free motion planning. Beaker and cylinder grasping uses finger drives, colliders and friction. The full prototype assists the rod, weigh boat and reagent bottles with a fixed joint after pregrasp alignment; this does not validate a friction grasp. No object teleport is used during an action. Reset between failed trials can reposition a failed object and is logged as recovery. Base A* checks inflated furniture rectangles but is not a general arm collision planner.

## Development evidence

Early cube-proxy checks achieved a 0.167 m beaker lift and placement within 0.0019 m. A cylinder proxy slipped during transport; this was a failed test, not task success. The gripper was revised to close toward zero with a limited drive force and to monitor object displacement relative to the hand. A placement validator was corrected to normalize the scaled object's basis before testing upright orientation. These early results do not validate the replacement glassware: the hollow assets require new live tests.

The hollow-glassware trial completed all six steps after a paused cylinder-carry failure was corrected and resumed. Beaker placement error was 7.92 mm; cylinder placement error was 3.47 mm, with both upright. The cylinder rose 175 mm during pickup. The report explicitly records `resumed_after_carry_fix`: this is a recovered run, not an uninterrupted successful trial. The revised cylinder carry uses 0.40 m extension rather than the unreachable 0.25 m pose. The entry point now reads installed module source directly between trials because Kit retained old code across `importlib.reload()`.

Only claim completion from the corresponding run report and logs. One successful run does not establish repeatability. Keep failure logs and the scene version used for assessment.

## Local checks

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s scripts -p "test_*.py"
```

The glassware tests check model structure and collider construction. They do not run Isaac Sim. The operator entry point and runtime modules compile with ordinary Python. The development bridge internally supports top-level await for its command messages; those messages are not operator scripts.

## Consolidated architecture

| File | Responsibility |
| --- | --- |
| `lab_runtime/scene.py` | Separate trial scene, asset references and contact settings |
| `lab_runtime/glassware.py` | Hollow vessel geometry and graduations |
| `lab_runtime/robot.py` | Base drives, IK, grasping, placement and feedback |
| `lab_runtime/skills.py` | Action contracts, preflight and skill dispatch |
| `lab_runtime/workflow.py` | Execute a validated collection plan, log and save results |
| `lab_runtime/devtools.py` | Status, screenshots and optional file-command bridge |
| `scripts/run_lab_gui.py` | One GUI start command |

The current physical plan is `plans/collection_plan.json`. The complete experiment remains specified in `experiment/experiment_instruction.md` and the offline symbolic `plans/nacl_plan.json`. Physical execution rejects unsupported skills before moving the robot; it does not silently replace weighing, pouring, stirring or cleaning with symbolic success.

Thin-wall contact tuning uses PhysxCollisionAPI contact offset 0.001 m and PhysxRigidBodyAPI solver iteration counts 32 position / 8 velocity, supplied by Isaac Sim's PhysX schemas. Finger drives are limited to 30 N. The tall cylinder uses a side grasp; the beaker uses an overhead grasp. These settings are model-specific and remain subject to repeatability testing.


## Full-workflow development status

The full plan passes 34 offline regression tests, including invalid mass/final volume, hand/station preconditions, preservation of the recorded result after cleanup, nonfinite quantities and route-obstacle checks. The live trial completed both vessel cycles without a stop before continuing to the rod. The thin rod required assisted grasping; base stiffness was increased to reduce contact-load positioning error while preserving the 35 mm navigation threshold. Consult the latest experiment report rather than treating these intermediate milestones as full task completion.

New APIs are bundled, not extra pip dependencies: `omni.ui.Window`/`VStack`/`Label`/`Button` build the progress panel; `UsdPhysics.FixedJoint` with body-relative frames supplies explicitly assisted grasps and is removed before release. References: [NVIDIA Kit UI](https://docs.omniverse.nvidia.com/kit/docs/omni.ui/2.26.5/API.html), [OpenUSD physics schema](https://openusd.org/release/api/usd_physics_page_front.html).

The collection-only diagnostic remains callable as `lab_runtime.workflow.start_collection()` in a session where no run is active. The single installed `run.py` now defaults to the isolated particle pour test. Set `LAB_MODE='experiment'` before executing it to select the unfinished full workflow. The shared analytical model is `simulate_protocol` in `lab_runtime/skills.py`; `scripts/mock_execute.py` is only its offline entry point. No MLLM API is connected yet.

Assisted grasps freeze the fingers at their measured contact opening and temporarily filter hand/finger contacts with the tool, avoiding redundant contacts fighting the grasp joint. Tool/world contacts stay enabled; the filter is removed on release. Robot articulation and handled bodies use 64 position / 16 velocity solver iterations.


The full run was paused for pour-accuracy review after action 34. The actual cylinder had slipped rotationally to approximately 104 degrees and its modeled outlet was approximately 67 mm below the beaker rim. The aperture projection missed the opening. Historical dosing/transfer actions are marked geometry-unverified in the saved report. The paused-pose audit is `phase1/pour_geometry_audit.json`. That full run has no measured fluid/spill evidence and must not be presented as a verified full experiment.

The isolated particle test adds nominal 80 mL as 10,000 GPU PBD particles, assisted cylinder grasping, measured outlet feedback, collision guards and disjoint captured/retained/spilled/in-flight/lost counts. The original 120 Hz containment test failed; a revised 480 Hz test with exterior floor depth increased to 10 mm retained every particle upright and during pickup. A positive-direction tilt crossed a wrist limit and produced an unintended intermediate inversion; joint-continuity rejection and the opposite tilt direction address this failure. The -105 degree trial captured 75.952 mL, retained 4.008 mL and spilled 0.040 mL. The outlet alignment and collider-clearance checks passed, but the transfer failed the 99% capture requirement. The return motion was stopped after this result was established. The -120 degree / 30 mm configuration then stopped near 115 degrees on the spill threshold: 55.784 mL captured and 4.192 mL spilled at that instant. The spill was mainly on the +X side of the receiver. A supervised horizontal correction moved the held source -9.978 mm in X while preserving tilt (114.99539 to 114.99555 degrees). This recovery increased total capture to 71.728 mL, with pre-existing spill still present, and does not establish comparative improvement or clean-trial success. The saved configuration adds a 10 mm upstream outlet offset while preserving the previous angle and height settings; a fresh replay remains required. Current results are saved to `phase1/pour_trial_report.json`; require `success=true` before claiming the isolated pour passed. All 41 local regression tests pass, including floor coverage and particle-accounting checks; they do not run GPU fluid physics. See the current README for replay commands and API notes.
