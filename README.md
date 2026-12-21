# MLLM-planned robotic preparation of 0.1 M NaCl in Isaac Sim

CSE 402 Honors Option project. A mobile manipulator (Clearpath Ridgeback base + Franka Panda arm) in NVIDIA Isaac Sim 6.2 prepares 100 mL of 0.1 mol/L NaCl in a simulated teaching lab. A multimodal LLM (Claude, `claude-opus-5-5`) looks at screenshots of the scene and writes the experiment instruction and the action sequence; the robot then executes that sequence.

0.1 mol/L × 0.100 L × 58.44 g/mol = 0.5844 g NaCl in 100 mL of water. In this version the salt starts pre-weighed in a weigh container on the scale (34 grains = 0.5875 g).

## Results

| Measure | Result |
|---|---|
| Task success | **13 / 13 steps** in one continuous run (`results/sequence_run/mllm_full_report.json`) |
| Plan quality | **100%**: all 13 MLLM-generated actions were usable without edits, in both final planner runs (0 repairs) |
| Water | 99.992 mL of 100 mL reached the cylinder; 0.008 mL spilled |
| Salt | 34 of 34 grains (0.5875 g) reached the cylinder and dissolved |
| Final concentration | 0.1005 mol/L (target 0.1000) |

## Deliverables

| Item | File |
|---|---|
| Scene (start state, exported from Isaac Sim) | `scenes/nacl_preweighed_start.usda` |
| Base room with the robot embedded | `scenes/chemistry_lab_robot_portable.usda` |
| Glassware assets | `assets/glassware/` (beaker, graduated cylinder, salt jar) |
| Experiment instruction (MLLM output) | `results/mllm/20261211T213316Z/instruction.md` |
| Initial robot position | x = −3.5 m, y = −3.2 m, yaw = −90° (facing table A), stated in the instruction above |
| Action sequence (executed) | `plans/mllm_preweighed_plan.json` |
| Demo video | `artifacts/video/nacl_mllm_full.mp4` (2 min 4 s, about 11× simulated speed) |

## The task

- **Table A (workbench):** the graduated cylinder (mixing vessel), the stirring rod lying on its rest beside it, and the scale with the weigh container holding the salt.
- **Table B:** the beaker with 100 mL of water.
- **Table C and the sink:** present but not used in this version.

The robot fetches the water beaker from table B, pours the water and then the salt into the cylinder, stirs with 4 straight back-and-forth strokes, and puts every tool back in its place.

## MLLM planning

- **Input:** five screenshots of the start scene (`results/mllm/views_preweighed/`), the system prompt `agent/sequence_prompt_preweighed.md` (goal, scene, required procedure, robot rules, skills, object/station/slot ids, start pose) and a JSON schema that restricts every field to the scene's ids.
- **Checking:** `lab_runtime/sequence.py::check_plan` checks every action against the robot's rules before any motion (one object in the hand, objects handled only at the current station, water before salt, stir only with the rod held, final places). A rejected plan goes back to the model with the error, for up to 3 repair rounds.
- **Runs:** `results/mllm/<run>/` holds each request (with the full prompt), the raw and final plans, the instruction and the metrics. The executed plan comes from run `20261211T211438Z`; run `20261211T213316Z` used the same prompt plus the start coordinates and produced the same 13 actions.
- **Reference:** `plans/preweighed_plan.json` is the hand-written plan used to test the robot before the MLLM was connected. The model never saw it.
- **Command** (bash; needs a Claude API key in `NACL_PLANNER_API_KEY`):

  ```bash
  python scripts/mllm_plan.py --sequence --scenario preweighed --images results/mllm/views_preweighed/*.png
  ```

## Reproduce the recorded run

**Requirements:** Isaac Sim 6.2.0 (the run used 6.2.0-rc.14, from the Brev Isaac Launchable with the `kit` variant) on an NVIDIA RTX GPU (tested on an L40S). The simulation runs at about 0.13× real time, so a full run takes about 2.5 hours.

**To inspect the scene only:** open `scenes/nacl_preweighed_start.usda` in Isaac Sim (File > Open). It contains tables A–C, the scale, the glassware, the settled water and salt particles, and the robot. Pressing Play there only runs physics; the robot does not move. The robot's actions come from `lab_runtime/`, as below.

**To run the experiment:**

1. Build the runtime package from the repository: `python scripts/package_project.py --runtime` (creates `dist/lab_runtime.zip`).
2. Inside the Isaac Sim container, from the repository folder:

   ```bash
   cp scenes/chemistry_lab_robot_portable.usda /workspace/chemistry_lab_robot.usda
   mkdir -p /workspace/phase1
   /isaac-sim/python.sh -m zipfile -e dist/lab_runtime.zip /workspace/phase1
   ```

3. Start Isaac Sim (`/isaac-sim/runheadless.sh` on the Launchable; the GUI is at `<instance address>/viewer`). Open **Window > Script Editor** and run:

   ```python
   LAB_MODE = 'sequence'
   LAB_PLAN = '/workspace/phase1/mllm_preweighed_plan.json'
   exec(open('/workspace/phase1/run.py').read())
   ```

   The code builds the scene, lets the water and salt settle, and runs the 13 actions. Do not press Play/Stop or open another scene during the run. The on-screen panel shows the current step and measurements.
4. Results: `/workspace/phase1/sequence_report.json` is updated during the run; the final report is also saved as `/workspace/phase1/history/<run id>_sequence_report.json`.

To run the hand-written reference plan instead, use `LAB_PLAN = '/workspace/phase1/preweighed_plan.json'`.

## Repository layout

| Path | Contents |
|---|---|
| `lab_runtime/sequence.py` | Plan checker and runner for the three-table sequence |
| `lab_runtime/robot.py` | Base driving, inverse kinematics, grasps, pours, stirring |
| `lab_runtime/scene.py` | Builds tables B and C, the scale, the rod rest and the dump tank on the base room |
| `lab_runtime/liquid.py` | GPU particle water and salt, and particle accounting |
| `lab_runtime/perception.py` | Overhead-camera detection of the cylinder rim |
| `agent/` | Planner system prompts |
| `scripts/mllm_plan.py` | MLLM planner |
| `scripts/package_project.py` | Builds the runtime package |
| `scripts/export_start_scene.py` | Exports the start scene from a running Isaac Sim |
| `plans/` | Executed MLLM plan, hand-written reference plan, earlier plans |
| `results/mllm/` | Planner runs and screenshots |
| `results/sequence_run/` | Recorded run report, event log and room overviews |
| `deploy/brev/` | Brev setup notes |

Code for the earlier phase-1 prototype (pour trials and a 71-action workflow, `lab_runtime/workflow.py`, `plans/nacl_plan.json`) is still in the repository but is not part of the submitted run.

## Limitations

- Grasps use an assisted fixed joint after the hand is aligned, not friction alone.
- Dissolution is a scripted rate model, not chemistry.
- The salt is pre-weighed: weighing by pouring overshot the target (1.02 g instead of 0.58 g) and remains unsolved.
- Waste handling (emptying the cylinder at table C, placing it in the sink) was planned correctly by the MLLM for the longer 28-action version but not executed.
- The system prompt states the required procedure, so plan quality measures correct use of the skills and ids rather than working out the procedure.
- One complete run has been recorded; repeated runs would be needed for a success rate.
