# W012: change list for moving TransformClassLibrary to IVSG template v1.10

2026-12-27 04:47 ET. Survey by reading, against the Templates repo (release line v1.10, 2026-12-24; bootstrap v1.8). Nothing on this list is done yet: the repo owner approves it first (skill repo-migration §2). Short name of this repo, as in its functions and flags: `Transform`.

## Survey
| Finding | Rule | Strength |
|---|---|---|
| Neither demo has the template's settings, bootstrap, release line or menu; no `dependencies.json`, `Installer/` or `DemoScripts/` | template v1.3 to v1.10 | MUST |
| Two demo scripts in the root folder; the template has one, named after the short name | DemoScripts rules §1, §2 | MUST |
| The current functions, tests and demos call no other library | dependencies: `[]` | none needed |
| `FunctionsScripts_unUsed/` is inside `Functions/`, so it is on the path and in the release check; 14 of its 19 test scripts stop | MUST 7; "no releases of repos that have known issues" (Sean, 2026-12-27, passed on by the Kit) | MUST |
| `fcn_Transform_CalculateAngleBetweenVectors` reads the flags of another library (`MATLABFLAG_GEOMETRY_...`) | MUST 4 | MUST |
| `Releases/TransformClass_v2023_07_24.zip`, a code zip | MUST 8 | MUST |
| `.DS_Store` files tracked, in the root folder and in `Functions/` | files not to commit | SHOULD |
| Names that differ from `fcn_Transform_...`: `fcn_Path_convertXYtoSXY`, `fun_Transform_extractENUCoordinatesFromGPS` | MUST 1; renames are outside a migration | later |
| README: no release notes section in the template's form | README checklist | SHOULD |

## Changes
### Part A: no name, input or result changes, nothing removed
1. `dependencies.json`: new, `[]`.
2. `Installer/fcn_DebugTools_autoInstallRepos.m`: new, a verbatim copy from the Templates repo.
3. Main demo: the template's header, version lines, settings (`Transform`, 2025b, `Functions`, `Data`, `DemoScripts`), standard installer section, release check section, menu section, and the bootstrap block v1.8, verbatim.
4. `Functions/`: `fcn_Transform_demoPanels`, `fcn_Transform_demoMenu` and `fcn_Transform_demoIcon` with their test scripts, copied from the Templates repo and renamed.
5. `DemoScripts/`: three demos as panels, each on the made-up drive, with a unit on every number and no dotted lines:
   - 5.1 `script_demo_Transform_gpsHeights`: from altitude and GeoSep to the height above the ellipsoid
   - 5.2 `script_demo_Transform_vehiclePose`: from three antennas to position, roll, pitch and yaw
   - 5.3 `script_demo_Transform_lidarToMap`: from LiDAR scans to one map (the step taken over from DataClean)
6. `Documents/Documentation_Transform_DemoExplanation_<topic>.md`: one per demo, each with a picture of its last panel in `Images/`.
7. `fcn_Transform_CalculateAngleBetweenVectors`: this library's own flags.
8. `.gitignore`: `Data/answersSoFar_*.mat`.
9. README: setup, folders, dependencies and release notes to match, in its own layout; version lines in the files that change.

### Part B: names change
10. `script_demo_DataTransforms.m` becomes `script_demo_Transform.m`.
11. `script_demo_generatePointcloudMap.m` becomes a function, `fcn_Transform_makePointCloudMap`, with a test script. Its settings become Name=Value options. Demo 5.3 shows it. Reason: a panel demo cannot also be the tool that loads, computes and saves recorded data.

### Part C: files moved off the path, or removed
12. `Functions/FunctionsScripts_unUsed/`: see Q008.
13. `Releases/TransformClass_v2023_07_24.zip` and the two `.DS_Store` files: see Q009.

### Then
14. The release check, `fcn_DebugTools_testRepoForRelease`. It needs DebugTools, which the installer downloads from ivsg-psu into the git-ignored `Utilities/`; the download needs Sean's yes in this repo's chat.

## Left for later
- Renaming `fcn_Path_convertXYtoSXY` and `fun_Transform_extractENUCoordinatesFromGPS`; Name=Value inputs for the older functions.
