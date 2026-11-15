# Planner contract for a future MLLM

Receive scene screenshots, lab_layout.json, robot_start.json and the implemented skill contract in scripts/mock_execute.py. Return a JSON plan with schema_version 2 and an actions array. Every action needs a unique id and a skill with all fields required by FIELDS in mock_execute.py. plans/nacl_plan.json is the baseline example, not a formal JSON Schema.

Only use configured object IDs, navigation waypoints and compatible placement slots. Transport objects explicitly between stations. Carry at most one item. Tare the weigh boat on the balance pan before metered symbolic salt dispensing. Model final solution volume separately from measured water. Verify and record the result before simulated solution disposal and cleanup. Return reusable objects clean to their initial stations, dispose of the empty weigh boat, and return the robot to its start.

Weigh, measure, transfer, pour, stir and adjust_volume are symbolic macros with internal manipulation omitted. Never invent robot trajectories or claim physical feasibility. Bottle caps, liquid physics and powder dispensing are outside this baseline. Flag conflicts with screenshots. Generated plans must pass offline validation before any simulator execution. Preserve original and repaired plans separately for evaluation.
