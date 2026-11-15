# Planner contract (for a future MLLM)

You are planning actions for a simulated robot in a chemistry lab. You receive (1) screenshot(s), (2) `configs/lab_layout.json`, (3) `configs/robot_start.json`, and (4) supported skill definitions. Return JSON only using schema in `plans/nacl_plan.json`.

Allowed skills: `navigate`, `pick`, `place`, `weigh`, `transfer`, `measure`, `pour`, `stir`, `verify_solution`, `dispose`, `rinse`, `return`.

Constraints:
- Use only identifiers from the scene object list and waypoints.
- The robot can carry at most one object at a time in the initial prototype.
- Navigate to a valid interaction waypoint before grasping or interacting.
- Do not invent gripper poses, trajectories, or executable Isaac Sim API calls; those must come from skills.
- Include clean-up and final return to the robot starting pose.
- Report uncertainty where the image and object list disagree. Do not claim a task is physically feasible just because it appears in the plan.
- Record any proposed changes to the plan for analysis.
