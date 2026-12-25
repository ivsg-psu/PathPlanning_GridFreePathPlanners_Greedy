# Decisions: Greedy
<!-- Kit v0.9. Append-only: add entries at the bottom; never edit an old one. To change a decision, add a new entry that says "supersedes D###". Decisions in the words of the person who made them. -->

## Entry format

```
## D### · YYYY-MM-DD HH:MM ET · <who decided>
<What was decided.>  ← <Q-ID or S-ID it answers, if any>
Why: <reason>
Affects: <W-IDs, files, skills>
```

---

## D001 · 2026-12-20 · Sean Brennan (sbrennan@psu.edu)
Set up this repo from Claude_BrennanStarterKit with profiles core, matlab.
Why: uniform behavior across projects.
Affects: CLAUDE.md, .claude/, Documents/Claude/.

## D002 · 2026-12-23, about 04:10 ET · Sean Brennan
Greedy's facts: no files Claude must never open; no large data yet; the repo is for IVSG and outside users of its public libraries; points are (x, y) in meters, x right, y up, no z; goal G1 is right as drafted.  ← Q002 A, Q003 A, Q004 A, Q005 A, Q006 A
Why: they were blanks in CLAUDE.md that the repo could not answer.
Affects: CLAUDE.md, work_queue.md.

## D003 · 2026-12-23, about 04:10 ET · Sean Brennan
Claude may read four related repos on this computer, read only: Templates, DebugTools, MapGenClassLibrary and VGraph.  ← Q009 A (replaces Q008)
Why: the demo and the template check need them.
Affects: CLAUDE.local.md.

## D004 · 2026-12-23, about 04:10 ET · Sean Brennan
Remove the string-replace call from the demo.  ← Q010 A
Why: it was left over from renaming Laps to Greedy, and it rewrote files at every run.
Affects: W001, script_demo_Greedy.m.

## D005 · 2026-12-23, about 04:12 ET · Sean Brennan
Fix all the README mismatches found under W002.  ← Q011 A
Why: goal G1.
Affects: W002, README.md.

## D006 · 2026-12-23, about 04:23 ET · Sean Brennan
Claude may do the whole update unattended, and commit and push it on claude/2026-12-20-kit-add. Until Sean has seen the comparison picture, the demos use the new planner only.  ← Q013 A
Why: Sean asked for an unattended run with the fewest requests.
Affects: W001, W002, W004.

## D007 · 2026-12-23, about 04:23 ET · Sean Brennan
The hidden test of the demo may download the libraries it lists from GitHub into Utilities.  ← Q014 A
Why: it tests the first-run install that a new user sees.
Affects: W004, Utilities/ (git-ignored), Installer/.

## D008 · 2026-12-23 04:49 ET · Sean Brennan
"B: Show both": the demos show the old planner beside the new one.  ← Q012 B (ends the condition in D006)
Why: not stated.
Affects: DemoScripts/script_demo_Greedy_oldAndNew.m (demo 5), T001.

## D009 · 2026-12-23 05:05 ET · Sean Brennan
"A: Remove all three": Documents/LapsLibrary.pptx, Images/fcn_Greedy_greedyPlanner.fig and script_test_fcn_Greedy_all_stdout.txt leave the repo.  ← Q015 A
Why: nothing uses them; git history keeps them.
Affects: W005, .gitignore (the test log is now ignored).

## D010 · 2026-12-23 05:05 ET · Sean Brennan
"Please hold merge requests until tomorrow. Continue in unattended mode hereafter."
Why: not stated.
Affects: W004 (no merge request before 2026-12-24).

## D011 · 2026-12-24 02:40 ET · Sean Brennan
"Sean reviewed demos for Card #1 - these pass."  ← T001
Why: Sean watched the five demos on screen.
Affects: T001 (closed), W004.

## D012 · 2026-12-24, about 02:42 ET · Sean Brennan
Greedy keeps listing PathClass until Sean publishes a new MapGen release; Claude removes and tests it afterwards.  ← Q016 A
Why: without it, a new user's install lacks PathClass and MapGen cannot make its maps.
Affects: W006, dependencies.json, README.md.

## D013 · 2026-12-24, about 02:42 ET · Sean Brennan
The release is prepared inside this merge, named Greedy_v2026_12_24. Claude may run the DebugTools release check, fix what it finds in Greedy's own files, commit and push on claude/2026-12-20-kit-add. Sean merges and publishes.  ← Q017 A, Q018 A
Why: one merge is enough, and Sean is away while Claude works.
Affects: W004, README.md, script_demo_Greedy.m.

## D014 · 2026-12-25 01:01 ET · Sean Brennan
"Let's go ahead and release a new version now so that the dependency gets scanned correctly."
Why: the release of 2026-12-24 still lists PathClass.
Affects: W008, README.md, script_demo_Greedy.m. Claude named the release Greedy_v2026_12_25, after the date.
