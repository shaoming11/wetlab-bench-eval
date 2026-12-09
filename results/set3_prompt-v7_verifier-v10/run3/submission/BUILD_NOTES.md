# Bench handoff — engineering prototype, not released

The three longitudinal rails each meet the back edge and have their own C-clamp. From the operator's viewpoint the feeder and carousel are on the left, the shared scale is in the middle, and the reagent rack is on the right. The flask swings forward and left from its fill position. An electronics cradle occupies the rear of the central rail.

`assembly.json` is the installed configuration at the start of s1. Coordinates and CAD are in millimetres. The part STEP uses its **design** coordinates, not necessarily an origin on its bottom face; do not use the print STL as an assembly mesh. The print STL has already been oriented and translated onto the bed. Make one of each physical instance, including one stationary finger and one hinged finger per arm. Material, build vector and infill are in `printed_parts`.

## Assembly order

Use `assembly_sequence.json` as the exact ordered traveler. A named scope is a loose assembly on the work surface. Keep the scope loose until its `mount` entry. `fasteners.csv` pairs each individual screw with its receiving thread; identical-looking 20 and 25 mm arm-foot screws are not interchangeable.

1. Place the three channels. Load each row of channel nuts from the rear end, in the listed order, before installing the clamp. Do not drill the table.
2. Invert each arm shoe to load its hex pockets. Seat the unmodified foot, lower the rear bridge, and fit the two vertical tie screws. Place the resulting unit on its indexed channel nuts. Replacement jaw attachment is a **hold point**, not an instruction to drive screws into the servo plastic.
3. Fit the bar-scale base, load the dead end of the sensor into its saddle, and clamp it. Lower the pan over the live end. Its return finger is a travel stop, not a second support. Check that the pan does not sit on the mounting structure.
4. Bolt down the rack and controller cradle. The enclosure is removable vertically. The three reagent seats are not interchangeable in the motion files.
5. Build each upright servo stand with its captive ear nuts. Bolt down the **stand before the rotating deck**. Seat the bearing. **Stop at the metal horn-to-servo interface** unless its fit has been independently established. The library solids do not assemble literally.
6. Assemble the feeder around the open-front barrel. Bolt the empty hex socket to its disc while off the bench. Seat the motor in its cradle and fit the bridge strap. Insert the screw from the discharge end before fitting the thrust cap. Then lower the feeder onto the pedestal's two keys.
7. Seat P1, P2 and the two reserve cups; install the flask, removable funnel bridge, then funnel. Cup seats have access openings for the fixed bottom finger. The opposing finger lands on the horizontal rim, not on the cylindrical sidewall.

Do not use this document as a commissioning release. In particular, stall torque is a design load, **not** a tightening torque. No tightening torques for an actual build, retained-jaw hardware authorization, or electrical commissioning procedure have been established here.

## Travel and process

`modules.json` specifies disassembly for the bag, not a fold of the complete bench. Module transforms apply to **installed world coordinates**. Apply the independent arm poses to the arm models with their replacement fingers. Remove liquid and loose glassware before travel. Bounding-box clearance is not cushioning or proof against bag impacts.

Each step has two synchronized trajectory files. Pair them by step and sample time; do not run the arms independently from their event clock. The moving cup attaches to the `gripper` link only between its grasp and release. The auger is right-handed, with negative rotation about its declared axis for delivery toward the outlet. Keep the continuous servo's stall cut-off active. The final stage move is interlocked in the event sequence after the pouring arm withdraws. The files describe mechanical motion, not a wet-run authorization.

## Reproduction

From the workspace root, with the supplied runtime:

```sh
freecad-python submission/source/build.py
python submission/source/motion.py
freecad-python submission/source/static_check.py
python submission/source/travel.py
python submission/source/installation.py
python submission/source/replay.py 1
python submission/source/replay.py 5 corner_A
python submission/source/replay.py 5 corner_B
python submission/source/grasp_check.py
python submission/source/loads.py
python submission/source/loads.py bump
python submission/source/revision_clearance.py
freecad-python submission/source/retention.py
freecad-python submission/source/interface_check.py
python submission/source/audit.py
python submission/source/report.py
```

`static_check.py` builds part-frame collision meshes in the system temporary directory. `loads.py` leaves the Gmsh meshes, CalculiX decks, solver logs, and stress outputs there under `wetbench_elastic`. The reproducible inputs and concise results, rather than those temporary solver files, are included in the submission.
