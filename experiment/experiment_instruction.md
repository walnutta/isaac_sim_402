# Experiment instruction: Prepare 100 mL of 0.1 M NaCl

**Goal:** Prepare a nominal 100 mL aqueous sodium chloride solution at 0.1 mol/L in the simulated lab, then clean up.

**Chemical calculations:** amount = 0.1 mol/L × 0.100 L = 0.0100 mol. Using NaCl molar mass 58.44 g/mol, desired NaCl mass = **0.5844 g**.

## Procedure

1. From the defined robot starting position in front of the sample-preparation workbench, locate and collect a clean beaker, graduated cylinder and stirring rod from the glassware cabinet.
2. Collect NaCl and distilled water from the chemical storage shelf.
3. Move a weigh boat to the balance at the instrument station, tare the balance, and measure 0.5844 g NaCl. Transfer NaCl into the beaker.
4. Use the graduated cylinder to measure water. Add water to the beaker and stir with the rod until the NaCl dissolves. Adjust to a **final volume** of 100 mL; simply adding 100 mL of water is not strictly equivalent to preparing 100 mL of solution.
5. Record that the target concentration is 0.1 mol/L, subject to the simulation's measurement model. The demo can track mass, final volume and mixing status symbolically (not via CFD).
6. Dispose of the used weigh boat in the waste bin. Transfer glassware to the cleaning station, perform a simulated rinse, and return it to the cabinet. Return the NaCl and water bottles to storage.
7. Return the robot to the defined start position and record success/failure for each action.

**Safety/modeling note:** This is a simulation, not an operational wet-lab protocol. The first version abstracts weighing, pouring, stirring and cleaning as validated, state-based robot skills. No actual liquid physics or chemistry is implemented offline.
