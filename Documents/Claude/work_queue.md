# Work queue: TransformClassLibrary   (updated 2026-12-27)
Next IDs: Q010 · S001 · W013 · D012 · T002 · B012 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Both confirmed by Sean, 2026-12-27 (D005).*
- **G1 The library installs and runs from a fresh copy, without another library added by hand.** Done when: one demo runs from start to end on a fresh copy, and a release is out.
- **G2 The transforms give correct positions and angles.** Done when: tests with known answers pass for every live function.

## Names
- **DataClean**: DataCleanClassLibrary, the IVSG library that loads and cleans mapping-van data.
- **ENU, LLA**: east-north-up coordinates in meters; latitude, longitude, altitude.
- **Live functions**: those in `Functions/` and `Functions/TimeRelated/`, not in `Archive/`.
- **GeoSep**: the GPS field with the height of sea level above the ellipsoid; about -34 m at the test track.
- **Sample drive**: the made-up drive with known answers from `fcn_Transform_fillSampleDrive`.

## Priorities
*As of: 2026-12-27 05:28*
*One card per topic, its open W- and T-items inside, ranked in the user's order (#1 first); 7 cards or fewer recommended. Only this repo's own work. Fields and rules: skill session-handoff, cards.md.*

### #1 The library is released
*The repo follows template v1.10, with a menu of three panel demos; GPS heights are corrected, and all 32 tests pass. The release and everything shared with DataClean are paused until the related repos are compared (D008). Left after that: Sean's look at the demos, the release check, `CLAUDE.md`, and the release request.*
- **Status:** Paused
- **Goal:** G1
- **What:** run the release check, then ask Sean for the merge and the release.
- **Why:** Sean wants this library released before DataClean (D002).
- **How:** skill `merge-and-release`; the receipt for DataClean's request gets its Done line with the last commit.
- **Then:** Sean merges and releases.
- **Next by:** Sean
- **Next:** T001, a look at the three demos; it does not have to wait for the end of the pause.
- **Sean's part:** Light: T001, one question, the word that ends the pause, the review of the merge, and the release
- **Duration:** Claude 15 min (estimate), Sean 30 min
- **Can start:** T001 now; the rest when Sean ends the pause
- **Waits on:** Sean's word that ends the pause (D008)
- **As of:** 2026-12-27 05:28
- **W-items:**
  - T001 (Sean, light): the pace, clarity and look of the three demos
  - W012 (Claude, waiting): the release check, `fcn_DebugTools_testRepoForRelease`, passes; everything else on `Documents/Claude/w012_template_change_list.md` is done; next: ask Sean, in this repo's chat, for the one download of DebugTools that it needs, when the pause ends
  - W010 (Claude, waiting): request REQ_DataCleanClassLibrary_W003, taken; the LiDAR-to-vehicle step is in demo 3 and in `fcn_Transform_makePointCloudMap`; next: add Done to the receipt with the last commit before the release
  - W011 (Claude, waiting): `CLAUDE.md` matches the repo as it is now; the new text is ready. Resumes when: Sean answers Q006

### #2 The set-aside functions are repaired or removed
*`Archive/` holds older functions and five incomplete calibration functions, off the path (D010). No live function needs them.*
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
- **Q006** (asked in this repo's chat) May Claude update `CLAUDE.md` to match the repo as it is now? The new text is in Claude's work folder, `scratch\claude_md_proposed.md`. (A) Yes. (B) No: it stays as it is, and its Commands, Related repos and Gotchas sections describe the state before 2026-12-27. (W011)

### Tests to run
*T-step ranges and the design file they are in.*
- **T001 The three demos, on screen** (about 5 minutes). Setup, in MATLAB: `cd('C:\Users\snb10\Desktop\GitHubRepos\IVSG\FeatureExtraction\DataTransforms\TransformClassLibrary'); script_demo_Transform`, with the branch `claude/2026-12-27-kit-add` checked out; then press Enter in the menu for each demo. Claude has checked, hidden, that every panel opens, steps back and forward, and prints nothing. To judge:
  - 1. Pace: is each panel long enough to read, and is the moving part (panel 6 of demo 2, panel 5 of demo 3) neither too fast nor too slow?
  - 2. Clarity: does a student who has not seen this library follow demo 1, on GeoSep?
  - 3. Look: colors, text sizes, and anything that covers something else.

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- none known in the live functions
- **B011 `fcn_transform_encoderCounts` gives 39.5 times too many counts** (2026-12-27, about 5:00 AM, found by Claude; a set-aside function, W009). Symptom: one wheel turn at 1000 counts per revolution gives 39478 counts. Expected: 1000. Cause: line 83 (and 88) multiplies the wheel's angular speed in rad/s by 2π; it should divide by 2π. Its test script does not catch it: the expected values in it are wrong too, and its author left a question about them. Status: open, not fixed: the function is in `Archive/`, not part of the release (D010), and the README says that it is wrong.

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- none

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

**W004.** Numbers from `claudeRun_w004_heights.m` in Claude's work folder, 2026-12-27. Each SparkFun point was compared with the nearest Hemisphere point, 0.7 to 0.8 m away on average: altitude as it is, 33.9 m too high; minus GeoSep, 68.4 m too high; plus GeoSep, 0.5 m lower. The 344.189 m is a WGS84 height (D007). Assumed, not shown: that the Hemisphere's altitude is one too, and that the 0.5 m left over is antenna mounting height.

**W009.** All in `Archive/` since 2026-12-27, about 5:05 AM; before that, in `Functions/FunctionsScripts_unUsed/`. Moved to the set-aside folder on 2026-12-27, because they call functions that are not in this repo, and no demo uses them: `fcn_Transform_CalculateAnglesOffsets`, `fcn_Transform_calculateYawAndPitchOffset`, `fcn_Transform_createCalibrateMatrix`, `fcn_Transform_computeTansformationBetweenTwoPlanes`. `fcn_Transform_constructOrthonormalBasis_VehicleXaxis` went with them: its only helper was already there. Of the missing functions, `fcn_Transform_calculateRollOffset` (removed in a5b7106) and `fcn_GPSDataPreprocess` (removed in aa5982b) are in git history.
Test runs of 2026-12-27, between about 4:35 AM and 4:45 AM; none of these functions was changed, only moved or, for two, a called name. 5 of 19 passed: ENUToVehicleCoord, SensorCoordToENU_vehicle, determineSensorTypeOrVehicle, generateVehiclePoseDuplicates, predictWheelVelocity. 14 stopped: five ENUToSensorCoord_... scripts and the PITCH-testing one call the missing `fcn_Transform_findVehiclePoseinENU`; four SensorCoordToENU_... scripts stop inside `determineTransformMatrix`, in sensor cases that no longer work; the `determineTransformMatrix` test lacks its parameters; ENUToSensorCoord fails a check at line 404 (not looked into), and encoderCounts at line 27 (B011); the two-planes test needs GeomClassLibrary.
In `fcn_Transform_determineTransformMatrix.m`, the "vehicle" case takes angles in radians (line 240) and the other cases in degrees (line 394).

## Finished (newest first)
- 2026-12-27 W012, all but the release check: template v1.10 (6b4f0d3). Checked after that, 5:30 AM: a fresh copy of the branch, unpacked outside the repo, runs the main demo, the menu and all three demos. Motion compensation in `fcn_Transform_makePointCloudMap` brings the largest point error from 0.91 m to 0.05 m on a made-up drive at 10 m/s; kept as a test.
- 2026-12-27 W004, B001: GPS heights. Cause: `convertLLA2ENU` did not use GeoSep, and `fillGPSENUFields` subtracted it. Fix: both add it, in one shared function, `fcn_Transform_convertAltitudeToEllipsoidHeight`, which stops or warns when GeoSep is missing, NaN, zero or of the unexpected sign (D006). Guard: `script_test_fcn_Transform_fillGPSENUFields` compares both with the Hemisphere receiver on the 20 s recording (-0.51 m and -0.50 m on average, 1 m allowed).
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
