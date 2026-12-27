# TransformClassLibrary   (project code TRNSF)
<!-- Kit v0.9 (DRAFT), roles per KIT-D029. Made from Claude_BrennanStarterKit profiles: core, matlab on 2026-12-27. Fill in every <...>; delete sections that don't apply. Keep under ~100 lines: this file loads in every session in this repo. -->

**Owner: Sean Brennan (sbrennan@psu.edu)**   <!-- The repo owner (KIT-D029): reviews and merges into main (in branch mode Claude makes its own claude/ branches, KIT-D053; in owner-commits mode the owner makes them), approves exceptions, deletions and copies between repos. Skills say "the repo owner" and mean this person. -->

**Session marker: 🔀 TransformClassLibrary**   <!-- One icon per project, from the list in the kit README; no two projects share one (KIT-D022). Every message starts with it, then the time. A second session on this project at the same time adds its role: 🔀 TransformClassLibrary·UI. -->

**This file and `Documents/Claude/` are this project's rules and record.** Nothing else holds project rules (no copies in a Claude app project, no stray how-we-work files). If another document disagrees with this one, say so to the user.

## Never open   <!-- KIT-D042. Files and folders Claude must never read, search, copy or check, even when asked indirectly. Each line here ALSO gets deny rules in .claude/settings.json, so Claude Code enforces it: "Read(/<path>)", "Edit(/<path>)" and "Bash(*<distinctive part of the name>*)" (a single leading / means "from the repo root"; use /<folder>/** for a whole folder). Never "//C:/...": with the colon it matches nothing (sandbox test 2026-12-07). The Read rule stops Claude's file tools and cat; only the Bash rule stops Windows type and Get-Content; the rule in the global CLAUDE.md covers everything else (scripts, MATLAB, wildcard names). Delete this section only if the repo has no such files. -->
- (none: Sean Brennan, 2026-12-27)

## Git
- GitHub: ivsg-psu/FeatureExtraction_DataTransforms_TransformClassLibrary
- **Git mode: branch mode**   <!-- "branch mode" (default: Claude commits and pushes only claude/… branches; the repo owner merges into main) or "owner commits" (opt-out: Claude never commits). The two modes differ in .claude/settings.json. To switch modes, the repo owner runs the kit's update_repo_kit.ps1 -GitMode branch (or owner): it changes this line and the settings together, keeping the repo's own rules. Details: skill git-workflow. -->
- File sizes: under 20 MB may be committed; over 20 MB goes to `LargeData/` (never committed) unless the repo owner approves an exception, recorded in `Documents/Claude/style_exceptions.md` (KIT-D030). (GitHub warns at 50 MB and refuses 100 MB.) No `LargeData/` folder yet. One tracked file is over the limit: `Data/MappingVanRawData_Example_20s.mat`, 61 MB (Q001).

## Purpose
Moves mapping-van data between coordinate frames: LiDAR, rear-right GPS antenna, vehicle body and ENU (east, north, up). It also estimates the vehicle's pose from three GPS antennas (from `Functions/fcn_Transform_transformVehicleToENU.m:5-17`). Older functions, now in `Functions/FunctionsScripts_unUsed/`, predict wheel velocity and encoder counts (from README.md:73). Users outside IVSG: waiting on Sean.

State: in development ("alpha testing", README.md:883). Neither demo runs from a fresh copy of this repo (see Commands). All statements in this file come from reading; no MATLAB was run (2026-12-27).

## Start here
- State: `Documents/Claude/handoff.md`, `work_queue.md`, `decisions.md` (the kit's start-up hook, installed on each computer, shows Claude the top of the handoff and the open work at session start).
- Paths on this computer (where this repo is, Claude's work folder `Project_TransformClassLibrary`, git, MATLAB version): `CLAUDE.local.md`, one per computer, not committed. If it is missing, ask the user and create it from the kit's template.
- Design and reference docs: `Documents/Documentation_TransformClassLibrary_<topic>.md`.
- Using the Claude app instead of Claude Code: paste `Documents/Claude/claude_app_project_instructions.md` into the app project's instructions.

## Commands
- Main demo, `script_demo_DataTransforms.m`: does not run. In a fresh workspace it stops at line 41, because the lines that set `ith_library` are missing; it also has no copy of the two setup functions it calls (lines 78 and 83) (W002).
- Point-cloud demo, `script_demo_generatePointcloudMap.m`: needs DataCleanClassLibrary added by hand (lines 23-26), parsed bag data in `C:\MappingVanData\ParsedBags` (line 175), and a file name typed in for each lap (line 340), so it cannot run hidden. Read Gotchas first: it deletes and writes files.
- Full test suite: none, there is no runner. Test scripts are `Functions/script_test_*.m`, run one at a time with `Functions` and `Data` and their subfolders on the path (W006).
- Rebuild or batch command: none.

## Layout (only what differs from the profile's standard)
- `Functions/`: the live functions and their test scripts (from the file list).
- `Functions/TimeRelated/`: six functions named `fcn_DataClean_...` for trimming and aligning sensor times (from the file list).
- `Functions/FunctionsScripts_unUsed/`: older functions, set aside in commit 5221339. Not unused in fact: seven of the README's eight functions are only here, and so are functions that live code calls (`fcn_Transform_calculateYawAndPitchOffset.m:89`, `:106`).
- `Data/Config/`: the calibration files the point-cloud demo loads (from `script_demo_generatePointcloudMap.m:187-189`). `Data/` holds the same GPS files again, and an older LiDAR calibration (2024-10-23) that `fcn_Transform_CalculateTransformation_LiDARVelodyneToENU.m:94` loads.
- `Releases/`: one zip, `TransformClass_v2023_07_24.zip`.
- `Scripts for development/`: two early wheel and encoder scripts.

## Single sources ("one list in one place")
- None yet. Two lists are held in several places: the library versions to install (both demos, `script_demo_DataTransforms.m:40-74` and `script_demo_generatePointcloudMap.m:81-116`), and the test-track base station `[40.86368573 -77.83592832 344.189]` (both demos, `fcn_Transform_convertLLA2ENU.m:85`, `fcn_Transform_estimateVehiclePoseinENU.m:152` and eight test scripts).   <!-- Other files point to the list instead of copying it (example: "what never goes to the student repo: README.md, 'What stays in this repo'"). -->

## Conventions for this repo
- ENU positions: meters, `[xEast, yNorth, zUp]` (from `fcn_Transform_transformVehicleToENU.m:31-32`).
- GPS frame: origin at the rear-right antenna, y toward the rear-left antenna, z = front × left, x = y × z (from `fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem.m:143-160`).
- Vehicle frame: x forward, y left, z up. UNCONFIRMED (Q004): the README says only "ISO convention" (README.md:393), and the code takes the axes from calibration files.
- Angles differ by age of the code: the live functions give roll, pitch and yaw in radians (from `fcn_Transform_CalculateAnglesofRotation.m:128-130`); the older ones take the pose in degrees (from `FunctionsScripts_unUsed/fcn_Transform_determineTransformMatrix.m:394-396`), and sensor-position changes in centimeters (line 305).
- Transform names say `M_transform_<from>_to_<to>`; many are MATLAB `se3` objects, not 4x4 matrices (from `fcn_Transform_CalculateTransformation_VehicleToENU.m:149-150`).
- MATLAB toolboxes: `se3`, `lla2enu` and `pointCloud` need toolboxes. Which ones: not checked.

## Related repos
- Change requests to any repo go to the shared folder `%USERPROFILE%\Desktop\Claude\Requests\<that repo>\`, never into that repo (skill `change-requests`, KIT-D052).   <!-- kit line: update_repo_kit.ps1 keeps it current -->
- DataCleanClassLibrary: both demos and eight test scripts call its loading and cleaning functions (from `script_demo_DataTransforms.m:126-139`). The live functions themselves need only `fcn_DataClean_pullDataFromFieldAcrossAllSensors` and the `fcn_DataClean_findMatchingSensors` it calls; both are in `Functions/TimeRelated/` here. That DataClean needs this library too comes from a RepoCensus note, not from code here (Q002).
- DebugTools: input checks (from `fcn_Transform_CreateTransformationMatrix.m:73`) and the demos' path setup.
- GeometryClass (GeomClassLibrary): plane fitting (from `fcn_Transform_computeTansformationBetweenTwoPlanes.m:95`).
- BreakDataIntoLaps: used by the point-cloud demo (from `script_demo_generatePointcloudMap.m:320`).
- PathClass, LineFitting, FindCircleRadius and PlotRoad: installed by both demos, but a search found no call to them in this repo's code.
- Paths of these repos on this computer: waiting on Sean.

## Glossary
- ENU: east, north, up coordinates in meters around a base station. LLA: latitude, longitude, altitude (from `fcn_Transform_fillGPSENUFields.m:4-14`).
- Mapping van: the vehicle whose GPS and LiDAR data this library transforms (from `script_demo_generatePointcloudMap.m:167`).
- Vehicle pose: `[x, y, z, roll, pitch, yaw]` of the vehicle origin in ENU (from `fcn_Transform_estimateVehiclePoseinENU.m:38-39`).
- GeoSep: the GPS field that `fcn_Transform_fillGPSENUFields.m:72-73` subtracts from the altitude; probably the geoid separation (a guess from the name).
- ROI: region of interest, the x, y, z limits outside which LiDAR points are dropped (from `script_demo_generatePointcloudMap.m:277-293`).

## Gotchas
- `script_demo_generatePointcloudMap.m` changes files at every run: it clears the workspace (line 76), deletes the whole `Utilities/` folder (lines 120 and 380) and downloads seven libraries again (line 632).
- The same demo asks DataClean's merge function to save data and images, overwriting, under `Data/RawDataMerged/`, which git does not ignore (lines 197-216; that function was not read). It then writes `.mat` and `.ply` files to `D:\MappingVanData\PointcloudMap\Output` (lines 341-346).
- `Functions/FunctionsScripts_unUsed/VehiclePose_PITCH_testing/Data_LLA_GPS.m:1204` saves `GPSdata_LLA.mat` in the current folder; run from its own folder, it overwrites a tracked file.
- `Functions/TimeRelated/` holds functions with DataClean's name prefix. If DataClean has the same names, whichever folder is earlier on the MATLAB path wins, with no message (not checked in DataClean).
- `script_test_fcn_Transform_findVehiclePoseinENU.m` exists twice, in `Functions/` and in `FunctionsScripts_unUsed/VehiclePose_PITCH_testing/`, with different content.
- `load("Data\...")` in `fcn_Transform_CalculateTransformation_LiDARVelodyneToENU.m:94` works only when MATLAB's current folder is the repo's root.
