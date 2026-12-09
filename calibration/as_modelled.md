Graded exactly as the CAD models it (no added fasteners, no swapped screws), the reference fails these checks. Each line is a root cause, not a symptom. Two of them (2.6 and 4.3) are real properties of the design: 2.6 is resolved by a fix to the reference part DH-01, 4.3 by checking the auger servo at half stall.

| Check | What fails | Cause | How the completed reference resolves it |
|---|---|---|---|
| 2.2 | 4 × SHCS M4x12 through TT-04 have no receiving thread | They pass through Ø5 holes in TT-02 with no nut or insert in the CAD or the library | Screws left out; TT-04 declared located on TT-02 (0.25 mm play) |
| 2.3 | 2 × SHCS M5x12 (PS-01 to E5, horizontal) reach 0.2 mm into the 3.8 mm T-nut block | The PS-01 flange is 10 mm thick | Kept as modelled (you accepted them). The T-nut rule now counts the thread from the tab: 1.5 mm against a 1.2 mm minimum |
| 2.6 | 3 of the 4 M3 nyloc nuts of the auger servo in DH-01 are neither captive nor reachable with the nut driver | Real. One can be reached with pliers from the side. The other two (nyloc_M3_01, _03) have 0.75 mm corner clearance (they can spin) and are closed off to driver and pliers | Pliers added to the toolkit for the first. For the other two the **reference part was fixed in the submission** (your decision): DH-01 gets a hex-pocket boss around each (5.7 mm across flats; 0.1 mm turned gap). The supplied CAD is untouched and should be updated to match |
| 3.1 | 12 parts of the carousel / auger unit not connected to the frame | TT-05 tie plate has two Ø4.5 holes but no screws or T-nuts | 2 × (M4 T-nut + M4x8) added on those holes |
| 3.1 | Rack (RK-04 + 3 stands) not connected | Same for RK-04 | 2 × (M4 T-nut + M4x8) added |
| 3.1 | Load cell and pan WS-02 not fastened | No screws modelled | 2 × M4x8 (pan to cell), 2 × M4x12 (saddle to cell) on the existing holes |
| 3.1 | Lazy-susan bearing, connecting rod ST-14 | No fastening modelled | Bearing "captured between two parts" rule; ST-14 located on its bearing |
| 3.1 | ST-05 collar and ST-07 well ride loose on the sled | No fastening modelled | Declared located on the sled |
| 3.1 | Electronics box stands loose on the table | No restraint modelled | Left out of the submission |
| 3.2 | Funnel floats 9 mm above its seat in the flask | CAD placement | Settling allowance raised to 12 mm |
| 4.3 | Auger screw DH-02 v4: 15.3 MPa torsion at full FB5311M-360 stall against 10 MPa (printed upright): SF 0.65 | Real. Your team's load case 5c for v3: 15.1 MPa, SF 0.66 | Auger servo now checked at half stall (firmware stall cut-off): 7.6 MPa, SF 1.31. **At full stall it still fails - listed for you** |

Not modelled in the CAD and **not** added: the screws that clamp the fin-ray fingers and mount the gripper to the wrist (the jaws ride on the arm links, outside the bench fastener schedule).
