# Handoff — 2027-01-01 00:21 ET
Was doing: W012, the move to IVSG template v1.11 (D012). Done: everything except what Q010 to Q012 decide. 32 of 32 tests pass; every panel of the three demos was checked hidden. Branch `claude/2026-12-27-kit-add`.
PAUSED (D008): the release, and everything shared with DataClean, until Sean has compared the related repos. Change nothing in `Functions/TimeRelated/` (unless Q012 is answered A) and nothing of W010 until then.
No release or merge request: seven known faults are open (B013 to B019), and nobody has used the demos by hand (Sean's rule of 2026-12-30).
Files touched (uncommitted): none; for the commit, see git log.
Running now: nothing
Next step: act on Sean's answers to Q010 to Q012, then run the template check again. Then, if Sean says so, W013 (fix B013 to B018). Tools in Claude's work folder, `scratch\`: `claudeRun_v111.m` (converts a file's layout and checks that no line is lost; it starts from `v111_before\`, so do not run it over newer edits), `claudeRun_tests.m`, `claudeRun_demosAll.m`.
Open questions: Q006, Q010, Q011, Q012
Waiting on the user: Q006, Q010 to Q012, T001, and the word that ends the pause
Gotchas found this session: `CLAUDE.md` still describes the repo before 2026-12-27 in Commands, Layout, Related repos and Gotchas (Q006); trust `README.md` and the work queue there; the proposed text says v1.10 and needs v1.11. GPS results saved before 2026-12-27 have heights 34.5 m or 68.9 m too high.
Commit message ready: none
Context not carried over: none. Not tested: `fcn_Transform_makePointCloudMap` on a real recording with three antennas, and its one-map-per-lap option (needs the BreakDataIntoLaps library).
