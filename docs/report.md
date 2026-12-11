# Robotic preparation of 100 mL of 0.1 M NaCl in Isaac Sim — Honors Option report

## 1. Goal

A mobile manipulator (Clearpath Ridgeback base + Franka Panda arm) in NVIDIA Isaac Sim 6.2 prepares
100 mL of 0.1 mol/L NaCl solution in a simulated teaching lab, then disposes of it.
A multimodal LLM (Claude) writes the experiment instruction and the action plan from a scene screenshot.

0.1 mol/L × 0.100 L × 58.44 g/mol = **0.5844 g NaCl** in **100 mL** water.

## 2. Scene (three tables)

| Table | Contents at start |
|---|---|
| A (workbench) | mixing cylinder; stirring rod lying horizontally on a rest; calibrated scale; empty weigh container beside the scale |
| B (supply table) | salt container (≈1.04 g NaCl as 60 grains); water beaker holding 100 mL water |
| C (dump table) | liquid dump tank; the sink counter stands right next to it |

Each table has its own camera that faces the robot head-on while it works there (A and C from the
south wall, B from the north). Pours, weighing and stirring use a close-up camera placed across
the receiving vessel from the robot. The scale's 7-segment display faces that camera.

Naming: the "cylinder" (the mixing vessel) is the wide 6 cm vessel. The "water beaker" is the
graduated 100 mL vessel that holds the water.

## 3. Sequence (28 actions)

1. Go to table B, pick up the water beaker, bring it to table A, and set it down.
2. Go back to table B, pick up the salt container, bring it to table A, and set it down.
3. Put the empty weigh container on the scale and tare it (the display reads 0.0000 g).
4. Pick up the salt container and tilt it slowly over the weigh container until the scale reads the target mass. Set the container down.
5. Pour the water from the water beaker into the cylinder. Set the beaker down.
6. Tip the weighed salt from the weigh container into the cylinder. Return the container to the scale.
7. Pick up the lying rod with a top-down grasp and turn it upright in the air. Locate the cylinder opening with the overhead camera. Lower the rod into the middle and stir 5 clockwise circular rounds. Lay the rod back down on its rest.
8. Carry the cylinder to table C and empty it into the dump tank.
9. Put the cylinder in the sink.

## 4. How it works

- **Planning (MLLM).** `scripts/mllm_plan.py --sequence` sends the scene screenshot, the objects, stations and slots, the skills, and the instructor's order to `claude-opus-5-5`. Structured JSON output is constrained to the scene's ids.
  - The model returns an instruction and an action list. `lab_runtime/sequence.py::check_plan` checks every precondition symbolically (hand state, station, slot, tare before weighing, water before salt, stir before dump, dump before sink).
  - Failures go back to the model for repair (up to 3 rounds).
- **Execution.** `lab_runtime/sequence.py::run_sequence` checks the plan before any motion, then maps each action onto robot skills in `lab_runtime/robot.py`:
  - **Driving:** A* base routes around inflated furniture. The robot turns in place in the aisle before driving.
  - **Arm:** numerical inverse kinematics (IK).
  - **Grasps:** assisted fixed-joint grasps after the hand is aligned with the object.
  - **Pours:** tilt trajectories that are checked for collisions before the arm moves.
- **Physics.**
  - **Water:** GPU position-based-dynamics (PBD) particles, 12,500 particles of 2 mm = 100 mL, 480 Hz.
  - **Salt:** solid frictional PBD grains of 2 mm. Each grain carries its physical mass, 2160 kg/m³ × (2 mm)³ = 0.01728 g.
- **Scale.** The reading is a modeled load cell: a nominal 1.2000 g for the container plus the simulated grains resting in it, minus the tare. It is shown on the scale's display.
- **Weighing.** The robot tilts the salt container in 2.5° steps. It holds an angle while grains are still running and tilts further only when the flow stops. It stops as soon as the grains on the scale plus those already falling reach the target.
- **Perception.** Before stirring, an overhead camera's segmentation and depth images find the cylinder's rim ring. A circle fit gives the rim centre, which is projected back into world coordinates.
- **Stirring.** The rod's lap radius is the cylinder's inner radius minus the rod radius minus 5 mm. The rod makes 5 clockwise laps, then leaves by backing the base away in a straight line.
- **Lying rod.** The robot picks it top-down 3.5 cm past its centre, pulls it 30 cm back off the bench, and turns it upright while rising from 1.03 m to 1.14 m. This path was checked with IK; the hanging tip stays above 0.98 m.
- **Dissolution** is a scripted rate model, not chemistry. A grain under the simulated water surface dissolves with a time constant of 60 s, six times faster while stirring.
- **Safety guard.** Every 0.5 s of simulation the run checks for these and stops if any occurs:
  - water spill above the limit
  - any object not in the hand moving more than 2 cm
  - a vessel tipping more than about 14°
  - the rod leaving its level rest

## 5. Results

**Status: steps 1–13 of the three-table sequence ran end to end in one recorded run. Steps 14–28 did not complete in the time available.**

### Run 2, three-table sequence (`results/sequence_run/part1_run2_report.json`)

| Step | Result |
|---|---|
| 1–4: fetch the water beaker from B to A | done. The full 100 mL beaker was carried and set down with **0.0 mL spilled** |
| 5–8: fetch the salt container from B to A | done |
| 9–10: weigh container onto the scale | done, placed within tolerance |
| 11: tare | scale read **0.0000 g** |
| 12–13: weigh 0.5844 g by slow pouring | the pour **overshot to 1.0195 g** (59 of 60 grains). A labeled, scripted correction returned 25 grains to the container, which stands in for removing excess with a spatula. Final reading **0.5875 g (+0.53%, 34 grains)** |
| water spilled, steps 1–13 | 0.0 mL |
| objects knocked over, steps 1–13 | none |

### What failed, and the fixes made

1. **Run 1, step 3:** about 1 mL of water left the water beaker while the robot carried it. Short base moves were forced to finish within 1 s, giving accelerations of about 1.5 m/s². **Fix:** a vessel holding water is now driven at 0.12 m/s and 12°/s with gentle acceleration. Run 2 then carried it with 0 mL spilled.
2. **Run 2, step 13 (weighing):** once the tilt passed the grains' sliding angle, the single layer of grains avalanched out together. The stop rule (stop when the grains on the scale plus those in flight reach the target) came too late. Precise dispensing would need a way to meter the flow, for example a tapping motion or a narrower spout. That work is open.
3. **Run 2, step 14:** the robot drove diagonally to the salt container's spot, and the held container hit the neighbouring water beaker, which tipped over. The safety guard stopped the run at once. **Fix:** the robot now backs out to the aisle, slides sideways, then drives straight in.
4. **Part 2 (steps 14–28, restarted from the state after step 13):** the pour planner rejected the water pour before any motion, because the IK solution changed arm configuration partway through the tilt. Retrying with other base distances did not help. A third attempt also tried other starting arm configurations, and would only accept one if the vessel provably stayed upright on the way there. Every combination was rejected for the same reason, so the robot never moved. The next step would be to plan the pour as one continuous joint-space path, so the arm cannot switch configuration midway, instead of solving each tilt angle separately.

### Earlier validated trials (previous bench layout, same physics)

These cover the actions that come after step 13.

| Measurement | Result |
|---|---|
| Salt transfer, weigh container to vessel | 34/34 grains in 3 of 3 runs |
| Water pour | 99.99 mL captured, 0.008 mL spilled |
| Camera detection of the vessel opening | 1.1 mm error |
| Clockwise stir at the wall | 1 cm smaller diameter than the opening; camera-guided centre |
| Rod exit | the early version dragged the rod tip across the rim and tipped the vessel. Fixed with a straight base retreat (not re-verified in a full run) |

The video (`artifacts/video/nacl_fallback.mp4`, 3.1 min) shows part 1 of the three-table sequence, then the earlier trial's salt transfer, water pour and stir. Each part is labeled on screen.

## 6. MLLM evaluation

| Run | Images | First pass feasible | Repairs | Plan quality (actions kept) | Tokens in / out |
|---|---|---|---|---|---|
| 20261211T100942Z (three-table sequence) | 1 | 28/28 | 0 | 100% | 3,842 / 2,771 |
| 20261211T092659Z (earlier 66-action protocol) | 7 | 66/66 | 0 | 100% | about 11k / 4.9k |

Claude's three-table plan matched the hand-written reference plan action for action, so the
executed sequence is exactly the model's plan.

The planner harness itself had a failure on the way. Two earlier runs failed because of property
order in the output schema: constrained decoding writes properties in schema order, and the old
order derailed `place` actions. This was a harness bug, not a model error; reordering the
properties fixed it.

## 7. Limitations (honest accounting)

- **Grasps** are assisted fixed joints, not friction grasps.
- **Dissolution** is scripted.
- **Salt grains** are 2 mm, much coarser than real NaCl crystals. They do not collide with the water particles.
- **Scale reading** is computed from simulated grain positions, not from contact forces.
- **Weighing** overshot; the exact mass came from a labeled, scripted correction.
- **Unfinished:** the full 28-step sequence was not completed in a single run.
- **Collisions** between the arm and the scene are not checked in general; this caused the step-14 collision.
- **Results:** one recorded trial per configuration. They do not establish repeatability.

## 8. Files

- **Code:** `lab_runtime/sequence.py`, `lab_runtime/robot.py`, `lab_runtime/scene.py`, `lab_runtime/liquid.py`, `lab_runtime/perception.py`
- **Planner:** `scripts/mllm_plan.py --sequence`, `agent/sequence_prompt.md`
- **Plans:** `plans/sequence_plan.json` (reference), `plans/mllm_sequence_plan.json` (Claude)
- **MLLM results:** `results/mllm/<run>/` (request, raw plan, final plan, instruction, metrics)
- **Run results:** `results/sequence_run/` (part 1 report and event log)
- **Video:** `artifacts/video/nacl_fallback.mp4` (part 1 + earlier trial) and `artifacts/video/nacl_part1.mp4` (part 1 only)
