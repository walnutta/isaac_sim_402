# Isaac Sim Honors Option — offline starter package

This starter project follows the assignment to build a 1,500–2,000 ft² enclosed laboratory, map its functional areas, define a robot start pose, author an experiment instruction, and create an ordered navigation/manipulation sequence. **It is an offline plan, not a finished Isaac Sim simulation.**

## Already prepared

- `configs/lab_layout.json`: 12 m × 13 m = 156 m² ≈ 1,679 ft² lab with four required areas, equipment, waypoints and interaction poses.
- `configs/robot_start.json`: proposed robot starting pose, orientation and coordinate frame.
- `experiment/experiment_instruction.md`: full NaCl procedure, including material collection, instrument operation, washing and disposal.
- `plans/nacl_plan.json`: ordered skill-level robot action sequence with object and station references.
- `assets/asset_manifest.json`: proxy asset inventory and expected replacements.
- `agent/planner_prompt.md`: MLLM planning instructions for future connection.
- `scripts/validate_project.py`: offline structural validation.
- `scripts/mock_execute.py`: limited symbolic dry run of carried-object ordering, NOT simulator results.
- `scripts/build_lab_usd.py`: future Isaac Sim Script Editor geometry generator; untested until Isaac Sim is available.
- `maps/lab_map.svg`: readable area layout diagram.

## Run locally (Python 3.10+; no pip install needed)

```bash
python scripts/validate_project.py
python scripts/mock_execute.py
```

Open `maps/lab_map.svg` in a browser. Edit the JSON files in VS Code.

## Major work still requiring Isaac Sim

1. Run `build_lab_usd.py` in Isaac Sim and save a real loadable `.usd` scene, updating its `CONFIG_PATH` if necessary.
2. Assign physics/colliders/materials, import real glassware and robot USD assets, and validate asset availability and paths.
3. Tune waypoints to actual robot reach, footprint, accessibility and navigation.
4. Implement robot skills: drive, IK grasp, pick, place, weigh, measure, pour, stir, rinse, dispose, and verify outcomes.
5. Add real MLLM integration, screenshots, JSON parsing and plan repair. Record initial vs refined plans and success metrics.
6. Record demo video and report.

## Important scope choices

- The proposed robot is **Ridgeback Franka**; verify that its USD and controllers are supported by the installed Isaac Sim version.
- A single arm carries one object at a time. The plan uses repeated trips. Moving vessels, liquid contents, chemistry and cleaning are **symbolic** until implemented.
- No model meshes or textures are included: all asset manifest entries are proposed proxies.
- The lab map shows four functional zones; open central aisles are kept for movement. USD geometry generator builds outer walls only.
- This is a project foundation and cannot be submitted as evidence of a working simulation.
