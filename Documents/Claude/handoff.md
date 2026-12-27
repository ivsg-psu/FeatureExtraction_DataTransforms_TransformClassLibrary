# Handoff — 2026-12-27 04:42 ET
Was doing: correct results first, then the release (D005). W001 to W003 and W005 to W008 are finished; W004 (GPS heights, B001) waits on Sean's answer to Q005. Branch `claude/2026-12-27-kit-add`.
Files touched (uncommitted): none; for the commit, see git log.
Running now: nothing
Next step: when Q005 is answered, change the height line in `Functions/fcn_Transform_fillGPSENUFields.m` (line 73) and `Functions/fcn_Transform_convertLLA2ENU.m` (the GPSLLA_array line), move the B001 check in both test scripts from "Fail conditions" to the BUG cases, and run `fcn_Transform_runAllTests`. Then the release request (skill merge-and-release).
Open questions: Q005 (which height; asked through the Kit), Q006 (may Claude update `CLAUDE.md`; asked in this repo's chat)
Waiting on the user: Q005, Q006; no T-steps
Gotchas found this session: `CLAUDE.md` still describes the repo before 2026-12-27 in Commands, Layout, Related repos and Gotchas (Q006); trust `README.md` and the work queue there.
Commit message ready: none
Context not carried over: none. Not tested: the point-cloud demo on a real recording, and its one-map-per-lap option (needs the BreakDataIntoLaps library).
