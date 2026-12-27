# Work queue: TransformClassLibrary   (updated 2026-12-27)
Next IDs: Q005 · S001 · W009 · D002 · T001 · B001 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 (draft) The library installs and runs from a fresh copy, without another library added by hand.** Done when: one demo runs from start to end on a fresh copy, and a release is out.
- **G2 (draft) The transforms give correct positions and angles.** Done when: tests with known answers pass for every live function.

## Names
- **DataClean**: DataCleanClassLibrary, the IVSG library that loads and cleans mapping-van data.
- **ENU, LLA**: east-north-up coordinates in meters; latitude, longitude, altitude.
- **Live functions**: the ones directly in `Functions/`, not in `FunctionsScripts_unUsed/`.
- **GeoSep**: a GPS field that one of the two converters subtracts from the altitude.

## Priorities
*As of: 2026-12-27 04:17*
*One card per topic, its open W- and T-items inside, ranked in the user's order (#1 first); 7 cards or fewer recommended. Only this repo's own work. Fields and rules: skill session-handoff, cards.md.*

### #1 The library runs from a fresh copy and can be released
*The main demo stops at its first library line, and the other one needs DataClean added by hand. Some live functions call functions that are not in this repo.*
- **Status:** Waiting
- **Goal:** G1
- **What:** repair the demo, cut or settle the need for DataClean, and find or replace the missing functions.
- **Why:** nobody can install this library as the README describes, and a release would not work.
- **How:** settle Q002 first, then the demo, then the missing functions.
- **Then:** Claude asks Sean for a release once the demo and tests pass.
- **Next by:** Sean
- **Next:** answer Q002 (how the two libraries are separated) and Q003 (first goal).
- **Sean's part:** Light: two questions, then the review of the merge
- **Duration:** Claude: not estimated until Q002 is answered; Sean 5 min
- **Can start:** after Q002 and Q003
- **Waits on:** Sean's answers to Q002 and Q003
- **As of:** 2026-12-27 04:17
- **W-items:**
  - W001 (Claude, waiting): the live functions no longer need DataClean's names; next: apply the answer to Q002
  - W002 (Claude, waiting): `script_demo_DataTransforms.m` runs; next: restore the setup lines lost before line 41 and add the two setup functions
  - W003 (Claude, waiting): every function that live code calls exists; next: run MATLAB's dependency report and compare it with the list in Item notes

### #2 The transforms give correct results
*Reading the code turned up four places that look wrong. None has been run, so none is a confirmed bug.*
- **Status:** Waiting
- **Goal:** G2
- **What:** test the four suspected errors, and fix the ones a test confirms.
- **Why:** a height or pose error here passes silently into every map built with the library.
- **How:** one small test with a known answer per suspicion, failing first, then the fix.
- **Then:** confirmed errors become B-items with their tests kept.
- **Next by:** Sean
- **Next:** answer Q003 (first goal); Claude then starts with the height test of W004.
- **Sean's part:** Light: one question
- **Duration:** Claude 1 h (estimate), Sean 2 min
- **Can start:** after Q003
- **Waits on:** Sean's answer to Q003
- **As of:** 2026-12-27 04:17
- **W-items:**
  - W004 (Claude, waiting): the two LLA-to-ENU converters give the same height; next: run both on one point with a known GeoSep
  - W005 (Claude, waiting): optional inputs and field names work in the pose and LiDAR functions; next: the three small tests in Item notes

### #3 Tests cover the live functions and run together
*Of the 17 test scripts in `Functions/`, 8 need DataClean and raw data that is not here, and 7 test functions that were set aside as unused.*
- **Status:** Waiting
- **Goal:** G2
- **What:** a runner, and tests that need only small data kept in this repo.
- **Why:** today a change to a live function cannot be checked on a fresh copy.
- **How:** made-up GPS positions with known answers, instead of raw van data.
- **Then:** the runner's result goes with each release request.
- **Next by:** Claude
- **Next:** write one test for the GPS frame from three made-up antenna positions.
- **Sean's part:** Unattended: none until the merge
- **Duration:** Claude 1 to 2 h (estimate), Sean 0 min
- **Can start:** after Q003
- **Waits on:** Sean's answer to Q003
- **As of:** 2026-12-27 04:17
- **W-items:**
  - W006 (Claude, waiting): live functions have tests that need no DataClean, and one runner calls them all

### #4 README and stored files match the code
*The README describes eight older functions and none of the live ones. One data file is three times the size limit.*
- **Status:** Waiting
- **Goal:** G1
- **What:** correct the README, and settle the large file.
- **Why:** a new user follows the README and gets a demo that stops and functions that were set aside.
- **How:** README text after card #1 settles what stays; the file as Q001 says.
- **Then:** Sean reviews the README in the merge.
- **Next by:** Sean
- **Next:** answer Q001 (the 61 MB file).
- **Sean's part:** Light: one question, then reading the README changes
- **Duration:** Claude 45 min (estimate), Sean 10 min
- **Can start:** after card #1
- **Waits on:** Sean's answer to Q001, and card #1 for the README
- **As of:** 2026-12-27 04:17
- **W-items:**
  - W007 (Claude, waiting): the README matches the code; the wrong lines are in Item notes
  - W008 (Claude, waiting): the 61 MB data file is an approved exception or has moved; next: apply the answer to Q001

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to. Asked through the Kit's chat (2026-12-27).*
- **Q001** May the 61 MB file `Data/MappingVanRawData_Example_20s.mat`, already in git and over the 20 MB limit, stay in this repo? No code or README line here names it. (A) Move it to the git-ignored `LargeData/`: new copies of the repo no longer hold it as a file, but it stays in the git history. (B) Keep it, as an approved exception recorded in `style_exceptions.md`. (W008)
- **Q002** How should this library stop depending on DataClean, so that it can be released first? The live functions need only two small DataClean functions, both already copied in `Functions/TimeRelated/`. (A) Keep those two here under this library's own names, and make demo and tests use saved data: this library then needs no DataClean and one release. (B) Move all six `fcn_DataClean_...` functions to DataClean and list DataClean as a required library: one owner per function, but the two libraries may keep needing each other, with two releases each. (W001)
- **Q003** What is the first goal for this library? (A) Make it run from a fresh copy and release it (card #1). (B) Check that the results are correct (cards #2 and #3). (C) Another goal, in Sean's words. The answer also confirms or replaces the two draft goals.
- **Q004** Is the vehicle frame x forward, y left, z up? The README says only "ISO convention", and the code takes the axes from calibration files. (A) Yes. (B) No: Sean gives the axes.

### Tests to run
*T-step ranges and the design file they are in.*
- none

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- none confirmed; suspicions from reading are W002 to W005

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- none

## Item notes
*Longer records of cards, by ID, when a card would grow too long. All from reading, 2026-12-27; no MATLAB was run.*

**W001.** `fcn_DataClean_pullDataFromFieldAcrossAllSensors` is called by `fcn_Transform_convertLLA2ENU.m:127` and `fun_Transform_extractENUCoordinatesFromGPS.m:133-161`; it calls `fcn_DataClean_findMatchingSensors` (line 184). Not in this repo at all: `fcn_DataClean_loadRawDataFromDirectories`, `fcn_DataClean_cleanData`, `fcn_DataClean_mergeRawDataStructures`, which the demos or the eight data-based test scripts call.

**W002.** Commit 5221339 (2025-11-25) replaced the line `ith_library = 1;` and the first library's name with a broken comment (`script_demo_DataTransforms.m:40`). `fcn_INTERNAL_clearUtilitiesFromPathAndFolders` and `fcn_INTERNAL_initializeUtilities` (lines 78, 83) are defined only in the other demo. Line 147 and two test scripts call `fun_DataClean_extractENUCoordinatesFromGPS`; here that function is named `fun_Transform_...`. The point-cloud demo adds folders under another person's Windows user folder (lines 148-149).

**W003.** Called by live functions, no definition found in this repo:
- `fcn_Transform_calculateRollOffset` (`fcn_Transform_CalculateAnglesOffsets.m:58`)
- `fcn_GPSDataPreprocess` (`fcn_Transform_calculateYawAndPitchOffset.m:73`)
- `fcn_GPS_Calibration_constructOrthonormalBasis` and `fcn_GPS_Calibration_calculateRollPitchYaw` (`fcn_Transform_createCalibrateMatrix.m:75`, `:110`)
- `fcn_Transform_computeRotationBetweenTwoPlanes` and `fcn_Transform_FitTransformationSVD` (`fcn_Transform_computeTansformationBetweenTwoPlanes.m:98`, `:123`); a similar `fcn_Transformation_FitTransformationSVD` is in the unused folder
- `fcn_Transform_calculateTransformation_LiDARVelodyneToVehicle` (`fcn_Transform_transformVehicleToLiDAR.m:64`): the file is spelled with a capital C, and MATLAB function names are case-sensitive.

**W004.** `fcn_Transform_fillGPSENUFields.m:72-74` subtracts GeoSep from the altitude before converting; `fcn_Transform_convertLLA2ENU.m:134-135` does not. The same data would then get two different heights, GeoSep apart. Which one is right depends on what the Altitude field holds. Test: one point, altitude 344.189, GeoSep -34 (a made-up value), through both.

**W005.** Three suspicions, each with its test:
- `fcn_Transform_estimateVehiclePoseinENU.m:153-157`: the eighth input, the base station, is stored in the figure number, so it is ignored. Test: give a base station and check that the plot's position moves.
- `fcn_Transform_CalculateAnglesofRotation.m:93-94`: with three inputs it reads a fourth. Test: call it with three inputs; an index error confirms it.
- `fcn_Transform_transformLiDARToENU.m:141` reads the field `LiDAR_Velodyne_Rear`; the rest of the code uses `Lidar_Velodyne_Rear`. Test: call it with a structure from the point-cloud demo.

**W006.** Need DataClean and `LargeData/2024-10-21/One Loop`: the tests for GPS frame, LiDARVelodyneToENU, RearRightGPSToENU, VehicleToENU, estimateVehiclePoseinENU, findVehiclePoseinENU, transformLiDARToENU, extractENUCoordinatesFromGPS. None of the eight has an `assert`. Test functions in the unused folder: ENUToSensorCoord, ENUToVehicleCoord, determineSensorTypeOrVehicle, determineTransformMatrix, generateVehiclePoseDuplicates, encoderCounts, predictWheelVelocity. Left over: CalculateAngleBetweenVectors (no `assert`) and the two-planes test, which calls a missing function (W003).

**W007.** README lines that do not match the code: 93-95 and 121 (the main demo installs everything and runs without errors); 117 (DebugTools as the only dependency); 128-843 (seven of the eight functions described are in the unused folder, and `fcn_Transform_findVehiclePoseinENU` exists only as an `_OLD` file); 322 (`script_demo_Transforms` does not exist); 703 (`script_test_fcn_Transform_SensorCoordToENU` does not exist).

## Finished (newest first)
- 2026-12-27 `CLAUDE.md` and the records filled in from the code (skill bc-setup); see git log.
- 2026-12-27 Project set up from Claude_BrennanStarterKit (core, matlab).
