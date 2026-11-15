# Isaac Sim Honors Option: offline laboratory prototype

The project specifies a 12 x 13 m chemistry laboratory (156 square meters, approximately 1,679 square feet), four functional areas, and a 67-action symbolic NaCl experiment. No robot motion, grasp, or physics has been validated.

## Local workflow (Python 3.10+, no pip dependencies)

```powershell
python scripts/validate_project.py
python scripts/mock_execute.py
python -m unittest discover -s scripts -p test_offline.py
python scripts/build_lab_usd.py
```

The exporter writes `scenes/chemistry_lab.usda`, an ASCII OpenUSD scene that can later be opened in Isaac Sim. Optional `--config PATH --output PATH` arguments select files. Generation does not import Isaac Sim or OpenUSD and produces the same text on repeated runs. It does not modify an active simulator stage. OpenUSD parsing passes with usd-core 26.11; simulator behavior remains untested.

## Architecture

- `configs/lab_layout.json`: source of truth for geometry, supports, initial stations, placement slots and proxy physics metadata.
- `configs/robot_start.json`: candidate robot and starting pose; asset path and controllers remain unresolved.
- `assets/asset_manifest.json`: asset inventory. All readiness flags remain false.
- `plans/nacl_plan.json`: hand-authored baseline plan, not a trajectory.
- `scripts/mock_execute.py`: skill field contracts and symbolic preconditions/effects. Checks locations, hand occupancy, placement slots, tare, contents, mixing, concentration, recording and cleanup; stops on the first failure and exits nonzero.
- `scripts/validate_project.py`: structural references, area, initial support heights, room bounds, support containment, slots, starting pose and symbolic execution checks.
- `scripts/build_lab_usd.py`: standard-library ASCII USD exporter with static colliders, dynamic portable box proxies, mass, shared contact material, gravity, Z-up, lighting and overview camera.
- `scripts/test_offline.py`: regression tests for omitted transport/tare/final volume/recording/disposal and incorrect salt mass.
- `maps/lab_map.svg`: conceptual illustration, not a generated navigation map.

## Scope and assumptions

Storage is represented by open platforms with legs, rather than inaccessible solid cabinets. Initial objects rest on their configured supports. Workbench objects and the balance pan have separate placement slots. The sink and bin remain solid proxies; rinsing and disposal are symbolic. Physical pouring into a box-shaped beaker is not supported.

Metered salt dispensing, water measurement, final solution volume, dissolution and washing are symbolic skill effects. Manipulation skills assume a supported source and destination and a free hand; their internal grasp/use/release motion is not implemented. Bottles are assumed open and no caps or spatula are modeled. Mass values and friction are preliminary proxy values, not measured properties. The completed solution is verified and recorded, then symbolically discarded at the sink before rinsing; no sample is retained. This disposal policy is a simulation assumption, not a real-lab disposal instruction.

## USD properties introduced

A USD prim is a named scene object. `PhysicsCollisionAPI` marks collision shapes; `PhysicsRigidBodyAPI` allows portable objects to move under physics; `PhysicsMassAPI` supplies mass in kilograms. `PhysicsMaterialAPI` supplies shared friction and restitution via a physics material binding. `PhysicsScene` defines gravity. These are OpenUSD schema properties authored as text, not simulator calls. `metersPerUnit`, `kilogramsPerUnit`, and `upAxis` establish the stage conventions. `DomeLight` and `Camera` provide a basic view. See NVIDIA's Physics Simulation Fundamentals documentation for the corresponding simulator concepts.

The writer currently uses the common friction/restitution values in the configuration. It generates isolated simple primitives; there are no articulated cabinets, hollow vessels, robot, zone meshes, or liquid particles.

## Before simulator execution

Choose and document an Isaac Sim release; verify the Ridgeback Franka asset, articulation and controllers in that release. Parse/open the exported USD, inspect collision shapes and supports, run settling tests, then load the robot and validate its footprint, arm reach and grasp geometry. Add actual robot skills, collision-aware navigation, execution timeouts, reset and outcome logging. Define robot grasp frames only after choosing the asset. MLLM integration should follow a working hand-authored baseline.

Passing local checks means the implemented symbolic model is consistent. It does not establish physical feasibility or successful simulation.

## Brev trial setup

Use the official Isaac Launchable for a two-hour GUI session. Its documented runtime is Isaac Sim 6.0.1; record the actual runtime when deployed. No custom container build or local Docker installation is required for this route.

- [Setup and backup checklist](deploy/brev/README.md)
- [Simulation target](configs/simulation_target.json)
- [Session record](deploy/brev/session_target.json)
- [Robot specification](configs/robot_spec.json): catalog research is from 6.2.0 and remains unverified for the trial runtime.

Create the portable upload bundle:

```powershell
python scripts/package_project.py
```

Upload `dist/isaac_lab_transfer.zip` through the Launchable's browser VS Code. It includes the scene and project source, excluding the local virtual environment and Git history. Reserve the last 20 minutes for backup and downloading results. No cloud resources have been deployed. See the checklist for stopping the instance and checking storage charges.
