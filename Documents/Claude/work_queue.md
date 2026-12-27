# Work queue: TransformClassLibrary   (updated 2026-12-27)
Next IDs: Q007 · S001 · W012 · D006 · T001 · B011 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Both confirmed by Sean, 2026-12-27 (D005).*
- **G1 The library installs and runs from a fresh copy, without another library added by hand.** Done when: one demo runs from start to end on a fresh copy, and a release is out.
- **G2 The transforms give correct positions and angles.** Done when: tests with known answers pass for every live function.

## Names
- **DataClean**: DataCleanClassLibrary, the IVSG library that loads and cleans mapping-van data.
- **ENU, LLA**: east-north-up coordinates in meters; latitude, longitude, altitude.
- **Live functions**: those in `Functions/` and `Functions/TimeRelated/`, not in `FunctionsScripts_unUsed/`.
- **GeoSep**: the GPS field with the height of sea level above the ellipsoid; about -34 m at the test track.
- **Sample drive**: the made-up drive with known answers from `fcn_Transform_fillSampleDrive`.

## Priorities
*As of: 2026-12-27 04:41*
*One card per topic, its open W- and T-items inside, ranked in the user's order (#1 first); 7 cards or fewer recommended. Only this repo's own work. Fields and rules: skill session-handoff, cards.md.*

### #1 GPS heights are correct
*Two functions convert GPS positions to ENU and give heights 34.5 m apart. On the repo's own recording, neither matches the van's other receiver; adding GeoSep to the altitude does, within 0.5 m.*
- **Status:** Waiting
- **Goal:** G2
- **What:** make both converters use the height that Sean chooses.
- **Why:** every height in a map made with this library is off, by 34 m or 69 m on that recording if the recommended reading is right.
- **How:** one line in each function; then the check for B001 moves from "Fail conditions" into the BUG cases of both test scripts.
- **Then:** the release (card #2).
- **Next by:** Sean
- **Next:** answer Q005 (which height is right).
- **Sean's part:** Light: one question
- **Duration:** Claude 10 min, Sean 3 min
- **Can start:** after Q005
- **Waits on:** Sean's answer to Q005, asked in the Kit's chat
- **As of:** 2026-12-27 04:41
- **W-items:**
  - W004 (Claude, waiting): both converters give the chosen height (B001); next: change `fcn_Transform_fillGPSENUFields.m` and `fcn_Transform_convertLLA2ENU.m`

### #2 The library is released
*Both demos run from a fresh copy with no download, and all 27 live tests pass. The height answer is still open. DataClean's LiDAR step, which it asked this library to take, is in the demos.*
- **Status:** Waiting
- **Goal:** G1
- **What:** ask Sean for the merge and the release, once the heights are settled.
- **Why:** Sean wants this library released before DataClean (D002).
- **How:** skill `merge-and-release`; the receipt for DataClean's request gets its Done line with the last commit.
- **Then:** Sean merges and releases.
- **Next by:** Claude
- **Next:** after Q005, run all tests and prepare the release request.
- **Sean's part:** Light: the review of the merge, and the release
- **Duration:** Claude 30 min (estimate), Sean 20 min
- **Can start:** after card #1
- **Waits on:** Sean's answer to Q005
- **As of:** 2026-12-27 04:41
- **W-items:**
  - W010 (Claude, waiting): request REQ_DataCleanClassLibrary_W003, taken; the LiDAR-to-vehicle step is in both demos already; next: add Done to the receipt with the last commit before the release
  - W011 (Claude, waiting): `CLAUDE.md` matches the repo as it is now; the new text is ready. Resumes when: Sean answers Q006

### #3 The set-aside functions are repaired or removed
*`FunctionsScripts_unUsed/` holds older functions and five incomplete calibration functions, moved there on 2026-12-27. No live function needs them.*
- **Status:** Someday
- **Goal:** G1
- **What:** decide what to keep, repair that, and remove the rest.
- **Why:** 14 of their 19 test scripts stop, and a reader cannot tell what still works.
- **How:** list who uses each one, then ask Sean.
- **Then:** Sean approves any removal.
- **Next by:** Claude
- **Next:** list the callers of each function in other IVSG repos, through RepoCensus.
- **Sean's part:** Light: which functions to keep
- **Duration:** Claude 1 h (estimate), Sean 10 min
- **Can start:** someday
- **As of:** 2026-12-27 04:41
- **W-items:**
  - W009 (Claude, someday): each set-aside function works or is gone; the list of failures is in Item notes

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q005** (asked through the Kit's chat, 2026-12-27) Which height should this library use when it converts GPS positions to ENU? Measured on the repo's 20 s recording, average height above the base station; the van's Hemisphere receiver gives -8.37 m. (A) Altitude plus GeoSep: -8.88 m. (B) Altitude as it is: +25.57 m. (C) Altitude minus GeoSep: +60.03 m. (D) Something else, for example if the base station's 344.189 m is a height above sea level. (W004)
- **Q006** (asked in this repo's chat) May Claude update `CLAUDE.md` to match the repo as it is now? The new text is in Claude's work folder, `scratch\claude_md_proposed.md`. (A) Yes. (B) No: it stays as it is, and its Commands, Related repos and Gotchas sections describe the state before 2026-12-27. (W011)

### Tests to run
*T-step ranges and the design file they are in.*
- none

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- **B001 GPS heights are off, differently in two functions** (2026-12-27 4:28 AM, found by Claude). Symptom: on the sample drive, heights are 34.454 m too high in `fcn_Transform_convertLLA2ENU` and 68.908 m too high in `fcn_Transform_fillGPSENUFields`. Expected: the true height, if Q005 is A. Repro: the last lines of both test scripts. Status: open, waits on Q005.

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- none

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

**W004.** Numbers from `claudeRun_w004_heights.m` in Claude's work folder, 2026-12-27. Each SparkFun point was compared with the nearest Hemisphere point, 0.7 to 0.8 m away on average: altitude as it is, 33.9 m too high; minus GeoSep, 68.4 m too high; plus GeoSep, 0.5 m lower. Assumed, not shown: that 344.189 m and the Hemisphere's altitude are heights above the ellipsoid.

**W009.** Moved to the set-aside folder on 2026-12-27, because they call functions that are not in this repo, and no demo uses them: `fcn_Transform_CalculateAnglesOffsets`, `fcn_Transform_calculateYawAndPitchOffset`, `fcn_Transform_createCalibrateMatrix`, `fcn_Transform_computeTansformationBetweenTwoPlanes`. `fcn_Transform_constructOrthonormalBasis_VehicleXaxis` went with them: its only helper was already there. Of the missing functions, `fcn_Transform_calculateRollOffset` (removed in a5b7106) and `fcn_GPSDataPreprocess` (removed in aa5982b) are in git history.
Test runs of 2026-12-27, between about 4:35 AM and 4:45 AM; none of these functions was changed, only moved or, for two, a called name. 5 of 19 passed: ENUToVehicleCoord, SensorCoordToENU_vehicle, determineSensorTypeOrVehicle, generateVehiclePoseDuplicates, predictWheelVelocity. 14 stopped: five ENUToSensorCoord_... scripts and the PITCH-testing one call the missing `fcn_Transform_findVehiclePoseinENU`; four SensorCoordToENU_... scripts stop inside `determineTransformMatrix`, in sensor cases that no longer work; the `determineTransformMatrix` test lacks its parameters; ENUToSensorCoord fails a check at line 404, and encoderCounts at line 27 (not looked into); the two-planes test needs GeomClassLibrary.
In `fcn_Transform_determineTransformMatrix.m`, the "vehicle" case takes angles in radians (line 240) and the other cases in degrees (line 394).

## Finished (newest first)
- 2026-12-27 W007: README corrected: setup, dependencies, axes, a table of the current functions.
- 2026-12-27 W008: the 61 MB data file stays, as a recorded exception (D003).
- 2026-12-27 W006: `fcn_Transform_runAllTests` finds and runs the tests; every live function has a test that needs no other library; 27 of 27 pass in 8 s.
- 2026-12-27 W002: both demos run from a fresh copy; neither downloads or deletes anything, or changes a file in the repo.
- 2026-12-27 W001: no live function, test or demo calls DataClean. All six copied DataClean functions now have this library's name, not only the two of D002, because the point-cloud demo needs the other four.
- 2026-12-27 W003: no live function calls a missing function; four that did are set aside (W009).
- 2026-12-27 W005, as B002 to B010, each fixed with a test that would catch it again:
  - B002 `estimateVehiclePoseinENU` stopped with only its 3 required inputs.
  - B003 `estimateVehiclePoseinENU` used the base station input as a figure number.
  - B004 `CalculateAnglesofRotation` stopped when given a figure number.
  - B005 `CalculateTransformation_LiDARVelodyneToENU` stopped at every call.
  - B006 `transformLiDARToENU` looked for a field name that the data does not have.
  - B007 `transformVehicleToLiDAR` stopped at every call (a capital letter).
  - B008 The plots of `CalculateTransformation_VehicleToENU` and `convertLLA2ENU` stopped.
  - B009 `CalculateAngleBetweenVectors` gave wrong angles for more than one pair of vectors.
  - B010 `synchronizeGPSToLiDARTime` stopped with its debug print on.
- 2026-12-27 `CLAUDE.md` and the records filled in from the code (skill bc-setup), a43601d.
- 2026-12-27 Project set up from Claude_BrennanStarterKit (core, matlab).
