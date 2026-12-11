# Robotic preparation of 100 mL of 0.1 M NaCl in Isaac Sim, planned by a multimodal LLM

## 1. Goal

A mobile manipulator (Clearpath Ridgeback base + Franka Panda arm) in NVIDIA Isaac Sim 6.2 prepares
100 mL of 0.1 mol/L NaCl solution in a simulated teaching lab. A multimodal LLM (Claude,
`claude-opus-5-5`) looks at screenshots of the scene and writes three things: the experiment
instruction, the initial robot position, and the action sequence. The robot then executes that
sequence.

0.1 mol/L × 0.100 L × 58.44 g/mol = **0.5844 g NaCl** in **100 mL** of water.

## 2. Scene and assets

The base room is `scenes/chemistry_lab_robot.usda`. `lab_runtime/scene.py` adds tables B and C,
the scale, the rod rest and the dump tank. The glassware assets are in `assets/glassware/`.

All assets load with collision physics; the dynamic objects are simulated rigid bodies. The table
below was checked on the live stage.

| Asset | Where | Physics |
|---|---|---|
| Workbench (table A) | south wall | static colliders |
| Table B (supply), table C (dump) | north aisle; east of the sink | static colliders |
| Reagent (chemical) shelf with NaCl bottle and water bottle | north-west | shelf static; bottles are rigid bodies |
| Glassware cabinet | west wall | static colliders |
| Sink station (counter, basin, faucet) | beside table C | 13 static colliders |
| Balance station, waste bin | east side | static colliders |
| Calibrated scale with 7-segment display | table A | static colliders |
| Water beaker, graduated cylinder (mixing vessel), weigh container, stirring rod | tables A and B | rigid bodies, tessellated wall colliders |
| Rod rest (two blocks with grooves) | table A, beside the cylinder | static colliders |
| Liquid dump tank | table C | static colliders |
| Water | the beaker | GPU position-based-dynamics (PBD) particles: 12,500 × 2 mm = 100 mL, 480 Hz |
| Salt | the weigh container | 34 solid PBD grains of 2 mm, 0.01728 g each (2160 kg/m³) |

The task uses tables A and B only. Table C, the sink, the shelf, the cabinet and the balance
station are present but not used.

Start state (pre-weighed scenario):
- **Table A:** the cylinder; the stirring rod lying on its rest right beside the cylinder; the
  scale with the weigh container holding the pre-weighed salt. The scale reads 0.5875 g
  (34 grains × 0.01728 g).
- **Table B:** the water beaker with 100 mL of water.

The overview images are `results/mllm/views_preweighed/` (planner input) and
`results/sequence_run/room_overview_*.png` (whole room).

## 3. MLLM planning

**Input to the model:**
- Five screenshots of the start scene: a top view; table A from the front; a top close-up of
  table A; table B; table C with the sink.
- A system prompt with the goal, the scene, the instructor's required order, the rules the robot
  follows, the skills with their fields, the object/station/slot ids, and the start pose.
- A JSON schema that restricts every field to the scene's ids.

**Checking and repair.** `lab_runtime/sequence.py::check_plan` checks every action symbolically
before any motion: hand state, current station, slot, water before salt, stir with the rod held,
and the final places. An infeasible plan goes back to the model with the error, for up to 3 repair
rounds.

**Prompts used:**
- System prompt: `agent/sequence_prompt_preweighed.md`, filled in by
  `scripts/mllm_plan.py::sequence_prompt`. The filled text is saved in each run's `request.json`.
- User message: the five images, then "These 5 screenshots show the lab scene. Write the
  experiment instruction and the full action sequence."
- Command: `.venv/Scripts/python.exe scripts/mllm_plan.py --sequence --scenario preweighed --images <5 screenshots> --install`

**Model output:**

- **Experiment instruction** (`results/mllm/20261211T213316Z/instruction.md`). It gives the mass
  calculation, materials, the six procedure steps, safety notes, and the planner's assumptions. The
  model noticed that the scale shows 0.5875 g rather than the calculated 0.5844 g, and recorded
  that in its assumptions.
- **Initial robot position:** `robot_start`, x = −3.5 m, y = −3.2 m, yaw = −90° (facing table A),
  between tables A and B.
- **Action sequence:** 13 actions, `plans/mllm_preweighed_plan.json`. This is the executed plan;
  no edits were needed.

| # | Action | # | Action |
|---|---|---|---|
| 1 | navigate table_b | 8 | pick weigh_container |
| 2 | pick water_beaker | 9 | pour weigh_container → cylinder |
| 3 | navigate table_a | 10 | place weigh_container → scale_pan |
| 4 | place water_beaker → A_water_spot | 11 | pick stirring_rod |
| 5 | pick water_beaker | 12 | stir cylinder, 4 back-and-forth strokes |
| 6 | pour water_beaker → cylinder | 13 | place stirring_rod → A_rod_rest |
| 7 | place water_beaker → A_water_spot | | |

### Plan quality

Plan quality is the share of the model's actions that were usable without edits.

| Planner run | Images | First pass feasible | Repairs | Plan quality | Tokens in / out |
|---|---|---|---|---|---|
| 20261211T211438Z (executed plan) | 5 | 13/13 | 0 | **100%** | 8,445 / 1,803 |
| 20261211T213316Z (same prompt + start pose) | 5 | 13/13 | 0 | **100%** | 8,508 / 1,786 |

Both runs produced the same 13 actions, and these match the hand-written reference plan
(`plans/preweighed_plan.json`) action for action.

The first run reported a placeholder start pose (0, 0, 0°) because the prompt did not yet state
the start coordinates. The second run's prompt adds them, and its output reports the true pose.

Earlier planner runs for the longer 28-action version (fetching and weighing the salt, dumping,
sink) were also 100% usable on the first pass (`results/mllm/20261211T100942Z`).

## 4. Execution

`lab_runtime/sequence.py::run_sequence` loads the plan, checks it, and maps each action onto robot
skills in `lab_runtime/robot.py`.

- **Driving:** A* base routes around inflated furniture. The robot turns in place in the aisle,
  slides sideways, then drives straight in. A vessel holding water is driven at 0.12 m/s.
- **Grasps:** the hand is aligned with the object, the fingers close, and then an assisted fixed
  joint holds the object. Before release the fingers open.
- **Pours:**
  - Every tilt angle is planned with inverse kinematics (IK) before the arm moves, for both tilt
    directions and five base distances.
  - A clearance check runs during the pour.
  - Water: the beaker is tilted over the cylinder. The pour succeeds if at least 97% of the water
    arrives.
  - Salt (the instructor's alignment rule): the tipping edge of the weigh container is placed over
    the cylinder centre, then moved 0.5 cm back toward the non-pouring side. The container is also
    slid along its edge so the salt pile is centred. The edge pivots on that point for the whole
    tilt.
- **Stirring rod:**
  - The robot picks the lying rod top-down on its upper half (3.5 cm past its centre). It pulls
    the rod back off the bench and turns it upright in the air.
  - It carries the rod pulled in. Over the cylinder the hand rises to 1.25 m, so the rod tip
    passes about 5.5 cm above the rim.
  - It lowers the rod straight down into the cylinder centre. An overhead camera finds the rim
    with segmentation and depth images, with 0.4 mm error.
  - It makes 4 straight back-and-forth strokes of ±14 mm along the robot's sideways axis. The rod
    surface stays 2 mm inside the glass on each side, so the rod sweeps 4.0 cm of the 4.4 cm inner
    diameter.
  - It lifts the rod straight out and lays it back on its rest.
  - The whole stir path was checked offline before running: IK, the joint margins (at least
    0.38 rad), and the rod and hand clearance to the glass.
- **Dissolution** is a scripted rate model, not chemistry. A grain under the water surface
  dissolves with a 60 s time constant, six times faster while stirring.
- **Safety guard.** Every 0.5 s of simulation the run stops if any of these happens:
  - water spilled above 0.5%
  - any object not in the hand moved more than 2 cm
  - a vessel tipped
  - the rod left its level rest

## 5. Results

**Task success: 13 / 13 steps** (one continuous recorded run of the MLLM plan, run
`20261211T211531259340Z`, plan from planner run `20261211T211438Z`). The run took 21.3 min of
simulated time and 2 h 39 min on the cloud GPU. The safety guard never stopped it.

| Measurement | Result |
|---|---|
| Water poured into the cylinder | 99.992 mL of 100.0 mL (12,499 of 12,500 particles) |
| Water spilled | 0.008 mL (1 particle), during the water pour |
| Salt poured into the cylinder | 0.5875 g of 0.5875 g (34 of 34 grains), none spilled |
| Salt dissolved | 0.5875 g, all of it |
| Final concentration | 0.1005 mol/L (target 0.1000, +0.54%) |
| Stir | 4 straight strokes, ±14 mm (4.0 cm sweep in the 4.4 cm bore), 20.8 s of stirring |
| Cylinder centre from the overhead camera | 0.37 mm from its true position |
| Final positions | water beaker on its spot on table A, weigh container on the scale (reads 0.0000 g), rod on its rest beside the cylinder |

| # | Action | Simulated time (s) |
|---|---|---|
| 1 | Go to table B | 32.1 |
| 2 | Pick up the water beaker | 39.0 |
| 3 | Go to table A | 97.5 |
| 4 | Set the water beaker down on table A | 43.7 |
| 5 | Pick up the water beaker | 39.6 |
| 6 | Pour the water into the cylinder | 211.7 |
| 7 | Set the water beaker down on table A | 95.5 |
| 8 | Pick up the weigh container | 66.7 |
| 9 | Pour the salt into the cylinder | 182.1 |
| 10 | Set the weigh container down on the scale | 71.0 |
| 11 | Pick up the stirring rod | 134.8 |
| 12 | Stir: 4 back-and-forth strokes | 98.7 |
| 13 | Set the stirring rod down on its rest | 158.2 |

Demo video: `artifacts/video/nacl_mllm_full.mp4` (2 min 4 s; 2,788 frames played at about 10×
simulated speed). It shows one continuous run from the start
scene, with the current step and live measurements shown on screen.

### Scope versus the original task

The task: the robot starts in front of the workbench, visits other locations to collect materials,
does the experiment at the workbench, and finishes by handling the waste.

| Part of the task | In the final recorded run |
|---|---|
| Defined start in front of the workbench | yes: x = −3.5 m, y = −3.2 m, facing table A |
| Collect materials from other locations | yes, one collection trip: the robot drives to table B and brings the water beaker back to the workbench. At the workbench the base moves between four work spots (the water spot, the cylinder, the scale and the rod rest). The salt is pre-weighed on the workbench scale, so the second trip of the longer version, for the salt container, is not needed. |
| Experimental operations at the workbench | yes: pour the water, pour the salt, stir, put the tools back |
| Handle the experimental waste | **not executed** |

**Waste handling:**
- **Planned:** the longer 28-action version of the task ends by carrying the cylinder to table C,
  emptying it into the dump tank, and putting it in the sink. Claude planned these steps correctly
  (`results/mllm/20261211T100942Z`), and the executor has code paths for them.
- **Not executed, because of the compute budget:** one full run takes about 2.5 h on a rented
  cloud GPU.
- **Not validated:** the dump and sink steps were never run with the final 15 cm cylinder, so they
  are not claimed here.

## 6. Experiments: what failed and the fixes

Each fix was verified in a later run.

| Problem | Cause | Fix |
|---|---|---|
| Water pour rejected before any motion | the IK solution changed arm configuration partway through the tilt (joint 7 limit) | plan both tilt directions and several base distances before moving. Then 100 mL was poured with 0 mL spilled |
| Water leaked through the beaker floor at the start | the particle floor plate reached into the table, so the beaker popped up | the beaker starts 7 mm higher; the particles are seeded 2 mm above the floor |
| Carry unreachable for the side-gripped beaker | the arm extension was too short | 0.40 m extension for side grasps |
| Rod could not reach into a 25 cm cylinder | arm workspace | cylinder resized to 15 cm (still holds 100 mL) |
| Salt pour: 24/34 grains, then 29/34 | the grains rolled to the far wall; the pouring edge reached the aim point only above 60° of tilt | the instructor's alignment rule, the along-edge correction, a pivot on the lip at every angle, and re-planning from the actual base pose. Result: **34/34** |
| Stir clipped the cylinder (moved it 53 mm) | the rod tip was below the rim while driving in | upright carry pulled in and high; the rod passes over the rim and goes straight down |
| Rod pick failed | unseeded IK chose an arm configuration with joint 7 at its limit; the descent then failed and the arm shoved the base 12 cm | seeded rod-pick configuration, checked offline |
| Stir path near a joint limit | planning down from the carry drifted joint 6 onto its 3.0 rad limit | plan outward from the best-conditioned stirring pose; pass height chosen automatically |
| Weighing by pouring overshot (1.02 g instead of 0.58 g) | the single grain layer avalanched once past the sliding angle | scenario changed to pre-weighed salt on the tared scale |

## 7. Limitations and possible improvements

- **Grasps** are assisted fixed joints, not friction grasps. Improvement: contact-rich grasping
  with tuned friction.
- **Dissolution** is scripted. Salt grains are 2 mm and do not interact with the water particles.
  Improvement: a particle-level solubility model.
- **Scale reading** is computed from the simulated grain positions, not from contact forces.
- **Metered dispensing** (weighing by pouring) is unsolved. Improvement: a tapping motion or a
  narrow spout.
- **MLLM role:** the model plans once, open loop. The prompt states the instructor's procedure,
  so the plan-quality score measures grounding and correct skill use more than procedure
  discovery. Improvements:
  - a goal-only prompt, which measures how many repairs the model needs without the procedure
  - camera-based step verification by the MLLM after each action, with re-planning on failure
- **Motion planning** is per-skill IK with offline checks, not a general collision-aware planner.
  Improvement: a sampling or optimisation planner over the full scene.
- **Repeatability:** one recorded run of the final configuration. Repeated runs would establish a
  success rate.
- **Speed:** the simulation runs at about 0.13× real time because of the 12,500 particles at
  480 Hz.

## 8. Files

- **Scene:** `scenes/chemistry_lab_robot.usda`, `lab_runtime/scene.py`, `assets/glassware/`
- **Planner:** `scripts/mllm_plan.py`, `agent/sequence_prompt_preweighed.md`
- **MLLM runs:** `results/mllm/20261211T211438Z/`, `results/mllm/20261211T213316Z/` (request with
  the full prompt, raw plan, final plan, instruction, metrics); screenshots in
  `results/mllm/views_preweighed/`
- **Plans:** `plans/mllm_preweighed_plan.json` (executed), `plans/preweighed_plan.json` (reference)
- **Execution code:** `lab_runtime/sequence.py`, `lab_runtime/robot.py`, `lab_runtime/liquid.py`,
  `lab_runtime/perception.py`
- **Run results:** `results/sequence_run/mllm_full_report.json`, `results/sequence_run/mllm_full_events.json`
- **Video:** `artifacts/video/nacl_mllm_full.mp4`
