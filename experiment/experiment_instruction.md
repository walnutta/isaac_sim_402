# Prepare nominal 100 mL of 0.1 M NaCl in the simulation

Target salt mass: 0.1 mol/L x 0.100 L x 58.44 g/mol = 0.5844 g.

1. Collect the beaker, graduated cylinder, stirring rod, NaCl bottle and distilled-water bottle at their individual workbench slots.
2. Carry NaCl to the balance. Put the weigh boat on the balance pan, tare it and model dispensing 0.5844 g NaCl.
3. Carry the boat to the workbench and transfer its modeled salt into the beaker.
4. Model measuring 80 mL distilled water in the graduated cylinder, pouring it into the beaker and stirring to a mixed state.
5. Adjust modeled final solution volume to 100 mL, then mix again. This is an explicit analytical final-volume operation, not a measured addition of 100 mL water and not a reading from the beaker. No calibrated volumetric apparatus is physically simulated.
6. Verify modeled salt mass, final volume and mixing. Record 0.1 M before emptying the solution for cleanup.
7. Carry and dispose of the empty weigh boat in the open bin. Carry the beaker to the sink, model emptying and rinsing, and return it to storage. Rinse and return the cylinder and rod. Return reagent bottles and the robot to their starting locations.

The full plan has 71 primitive actions. Physical handling uses the robot, rigid bodies and finger contacts; chemical quantities and cleaning effects use analytical bookkeeping. Demonstration macros tilt vessels, move the rod and position objects at the sink; their success must be checked live. Rod, weigh-boat and reagent-bottle grasps use a disclosed fixed physics joint. Force-based weighing, physical salt/water transfer, washing effects, bottle cap manipulation and fluid/granular simulation are unfinished. Visible content meshes are illustrations of model state, not sensed quantities. Sink disposal is a simulation policy, not real laboratory disposal advice. This demonstrates a nominal concentration calculation, not calibrated analytical preparation.

The full runner is under live validation. Consult experiment_report.json for actual progress and failures. A paused/recovered run must not be reported as an uninterrupted successful experiment.
