# Decisions: TransformClassLibrary
<!-- Kit v0.9. Append-only: add entries at the bottom; never edit an old one. To change a decision, add a new entry that says "supersedes D###". Decisions in the words of the person who made them. -->

## Entry format

```
## D### · YYYY-MM-DD HH:MM ET · <who decided>
<What was decided.>  ← <Q-ID or S-ID it answers, if any>
Why: <reason>
Affects: <W-IDs, files, skills>
```

---

## D001 · 2026-12-27 · Sean Brennan (sbrennan@psu.edu)
Set up this repo from Claude_BrennanStarterKit with profiles core, matlab.
Why: uniform behavior across projects.
Affects: CLAUDE.md, .claude/, Documents/Claude/.

*D002 to D005: Sean's answers of 2026-12-27, 4:22 to 4:26 AM, given in the Kit's chat and passed on here by the Kit's session at 4:27 AM. The words are the Kit's, not Sean's own.*

## D002 · 2026-12-27 04:26 ET · Sean Brennan (relayed by the Kit)
Cut the loop with DataClean: keep the two small DataClean functions here under this library's own names, and make the demo and tests use saved data, so that nothing from DataClean is needed. This library is released first, once.  ← Q002 A (Kit Q373)
Why: the two libraries needed each other, so each would have needed two releases.
Affects: W001, W002, W006, Functions/TimeRelated/.

## D003 · 2026-12-27 04:26 ET · Sean Brennan (relayed by the Kit)
The 61 MB file `Data/MappingVanRawData_Example_20s.mat` stays, as an approved exception.  ← Q001 B (Kit Q374 A)
Affects: W008, style_exceptions.md.

## D004 · 2026-12-27 04:26 ET · Sean Brennan (relayed by the Kit)
The vehicle frame is x forward, y left, z up.  ← Q004 A (Kit Q377)
Affects: CLAUDE.md, README.md, help texts.

## D005 · 2026-12-27 04:26 ET · Sean Brennan (relayed by the Kit; the order is partly the Kit's default, told to Sean)
Correct results come first, then the release. Both goals stand.  ← Q003 B, then A (Kit Q372 A)
Affects: work_queue.md, cards #1 to #4.

## D006 · 2026-12-27, about 04:36 ET · Sean Brennan (relayed by the Kit)
Both functions that convert GPS positions to ENU use the altitude plus GeoSep.  ← Q005 A (Kit Q385)
Why: on the repo's own recording this agrees with the van's Hemisphere receiver within 0.5 m; the two old formulas were 34 m and 68 m off.
Affects: W004, B001, fcn_Transform_convertLLA2ENU, fcn_Transform_fillGPSENUFields.

## D007 · 2026-12-27 04:37 ET · Sean Brennan (relayed by the Kit)
The test track base station's 344.189 m is a height above the WGS 84 ellipsoid: "Yes, that's the altitude as per the WGS 84 datum".
Affects: help texts, README.md, the release notes. Still only assumed: that the 0.5 m left over is antenna mounting height.

## D008 · 2026-12-27 04:58 ET · Sean Brennan, on DataCleanClassLibrary (relayed by the Kit)
"Let's hold on code fixes until we have the other repos available as well, as a comparison between them all is going to be necessary."
The Kit reads this, for this repo, as a pause of the part shared with DataClean: renaming the copied functions, taking in DataClean's LiDAR step, and any release. Whether it covers the whole repo is being asked of Sean. It puts D002's "released first" on hold.
Why: an unmerged branch of January 2026 in DataClean moves many of its functions to another library, LoadRawDataToMATLAB.
Affects: W001 (already done, on the claude/ branch only), W010, W012, the release.

*D009 to D011: Sean's clicks in the Kit's chat, 2026-12-27, about 5:00 AM, passed on by the Kit's session at 5:01 AM.*

## D009 · 2026-12-27, about 05:00 ET · Sean Brennan (relayed by the Kit)
This repo goes to IVSG template v1.10: Parts A and B of `w012_template_change_list.md`, the two new names included. Renaming a library function or removing files still waits for Sean.  ← Q007 A (Kit Q392)
Affects: W012.

## D010 · 2026-12-27, about 05:00 ET · Sean Brennan (relayed by the Kit)
The older functions move from `Functions/FunctionsScripts_unUsed/` to `Archive/`, off the path. The release notes name the seven README functions that are then no longer found.  ← Q008 A (Kit Q394)
Affects: W009, W012, B011.

## D011 · 2026-12-27, about 05:00 ET · Sean Brennan (relayed by the Kit)
The old release zip and the two `.DS_Store` files are removed from the repo, if the zip holds nothing that git history lacks.  ← Q009 A (Kit Q393)
Checked first: all 21 files in the zip, and all 175 objects of the git folder in it, are in this repo's history. Only 24 small attribute files that a Mac adds to a zip are not.

## D012 · 2026-12-31 22:14 ET · Sean Brennan (relayed by the Kit)
"Yes, both": this repo goes from template v1.10 to v1.11.  ← Kit Q433
With it, from the Kit's message of 10:15 PM: no merge or release request yet; Sean tries the tools by hand first; what is shared with DataClean stays paused; questions go to Sean in this repo's own chat (KIT-D105).
Affects: W012, T001.

*D013 to D015: Sean's clicks in this repo's own chat, 2027-01-01, between 12:20 and 12:50 AM.*

## D013 · 2027-01-01 · Sean Brennan
"A: Rename both": `fcn_Path_convertXYtoSXY` is now `fcn_Transform_convertXYtoSXY`, and `fun_Transform_extractENUCoordinatesFromGPS` is now `fcn_Transform_extractENUCoordinatesFromGPS`. Wrappers with the old names are in `Functions/DEPRECATED/`.  ← Q010 A
Affects: W012.

## D014 · 2027-01-01 · Sean Brennan
"A: Move to Archive": the two scripts of `Scripts for development/` and the parameter script of `Data/OldData/`.  ← Q011 A
Found on the way: `Archive/` already held a different version of the parameter script, so the moved one is named `..._Struct_fromOldData.m`. Both are kept.
Affects: W009, W012.

## D015 · 2027-01-01 · Sean Brennan
"B: Wait": `Functions/TimeRelated/` stays as it is, layout included, until the pause ends. Until then the template check cannot pass.  ← Q012 B
Affects: W012, D008.

## D016 · 2027-01-01, about 01:10 ET · Sean Brennan
"A: 2025-03-27 for both": the default LiDAR calibration, when the caller gives none, is the file of 2025-03-27 in every function.  ← Q013 A
Measured first: the two calibrations differ by 0.06 degrees and 4 mm.
Affects: B018, fcn_Transform_CalculateTransformation_LiDARVelodyneToENU, fcn_Transform_transformLiDARToENU.
