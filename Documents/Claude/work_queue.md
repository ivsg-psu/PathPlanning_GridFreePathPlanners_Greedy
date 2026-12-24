# Work queue: Greedy   (updated 2026-12-24)
Next IDs: Q019 · S001 · W008 · D014 · T002 · B003 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 Anyone who clones this repo can run the greedy planner demo and its tests by following the README, without the run changing their files unexpectedly.** Done when: the README matches the code, and a demo run leaves no unexplained changes in git. (Sean, Q006 A, 2026-12-23)

## Names
*Names a cold reader (who knows the user's projects but not this session) would not know.*
- **greedy planner**: `fcn_Greedy_greedyPlanner`, the one main function of this repo.
- **old planner**: `fcn_Greedy_greedyPlanner_OLD`, the version before the November 2025 rewrite, kept for comparison.
- **MapGen, VGraph, PathClass, DebugTools**: the IVSG libraries for maps, visibility graphs, paths, and setup.
- **the template**: the Errata_MATLAB_Templates repo, whose layout every IVSG repo follows.

## Priorities
*As of: 2026-12-24 02:48*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 The template update is on main, and released
*The repo was moved to template v1.8 on the branch `claude/2026-12-20-kit-add`, together with the Claude setup files. Sean watched the five demos and passed them. The release notes are in the README, and the DebugTools release check has been run.*
- **Status:** Now
- **Goal:** G1
- **What:** Merge the branch, then publish the release `Greedy_v2026_12_24`, so that other repos get the new planner file.
- **Why:** Other repos install a library's newest release, not its branch or `main`.
- **How:** Sean opens the pull request, pastes the merge message Claude posted in the chat, and merges; then Sean pastes the release notes into GitHub's "Draft a new release".
- **Then:** Repos that use Greedy pick up the release at their next demo run. Claude starts its next work on a new branch.
- **Next by:** Sean
- **Next:** Review and merge the pull request, then publish the release.
- **Sean's part:** Light: review, merge, publish
- **Duration:** Claude 0 min, Sean 15 min
- **Can start:** now
- **As of:** 2026-12-24 02:45
- **ID:** W004

### #2 Greedy lists only the libraries it uses itself
*MapGen needs PathClass, but MapGen's release of 2025-11-21 does not say so, so Greedy lists PathClass for it. MapGen's own repo already has the list; on 2026-12-24 at 2:43 AM the newest release was still the one of 2025-11-21. Sean chose to keep PathClass until MapGen's next release.*
- **Status:** Waiting
- **Goal:** G1
- **What:** Take PathClass out of `dependencies.json`, the README and the comment in `script_demo_Greedy.m`.
- **Why:** The template's rule is that each library lists its own needs, so a change in one place is enough.
- **How:** After MapGen's next release, remove the entry, delete nothing else, and run the demos hidden.
- **Then:** Claude commits it with the next batch.
- **Next by:** MapGenClassLibrary
- **Next:** Publish a release that includes its `dependencies.json`.
- **Sean's part:** Unattended: nothing here; Sean publishes MapGen's release
- **Duration:** Claude 5 min
- **Can start:** after MapGen's next release
- **Waits on:** a MapGen release newer than 2025-11-21
- **As of:** 2026-12-24 02:45
- **ID:** W006

### #3 The demo player's timing test passes every time
*One test of the demo player, copied from the template, counts how many frames are drawn in 0.3 s. It failed in one of two full test runs on 2026-12-24, and in the first 2 of 10 runs on its own, with no change in the code. The planner and the five demos do not use what it tests.*
- **Status:** Blocked
- **Goal:** G1
- **What:** Make test case 20017 of `script_test_fcn_Greedy_demoPanels` independent of how busy the computer is.
- **Why:** A test that fails at random hides real failures, and may stop someone at the release check.
- **How:** The template's owner repo fixes it; Claude then copies the fixed test script here.
- **Then:** Claude runs the test script and commits it with the next batch.
- **Next by:** Templates
- **Next:** Answer request REQ_Greedy_W007.
- **Sean's part:** Unattended: nothing here
- **Duration:** Claude 5 min
- **Can start:** after the fix is in a template release
- **Waits on:** Templates (REQ_Greedy_W007)
- **As of:** 2026-12-24 02:48
- **ID:** W007

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- (none)

### Tests to run
*T-step ranges and the design file they are in.*
- (none)

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- 

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- 

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

**W001: what the string-replace function did** (read in DebugTools, 2026-12-23). `fcn_DebugTools_replaceStringInDirectory` looks only at files directly in the folder it is given, not in subfolders, whose names contain the last text given. Here that was "Greedy", so two files: `script_demo_Greedy.m` and `script_test_fcn_Greedy_all_stdout.txt`. Neither held the old text, so no words would have changed, but it writes each file back anyway, which can change line endings. The call is gone from the demo.

**W002: README claims that did not match the code** (found 2026-12-22, all fixed 2026-12-23): the demo's name; the repo's address and title; "installs only the first time"; "usually" the last two points; "every function has a test script"; the "point and patch association" line. The MATLAB version line and the list of libraries were out of date too, and were corrected.

## Finished (newest first)
- 2026-12-24 T001 Sean watched the five demos on screen: "these pass." (D011)
- 2026-12-23 W005 Three leftover files removed from the repo: a Laps presentation, an unused figure file and the test log (Q015 A). Git now ignores the test log.
- 2026-12-23 B002 The planner's test case 20001 (an obstacle with a notch) stopped with an error in the released MapGen, which must be told that a notch is meant. Fixed in the test script.
- 2026-12-23 B001 `fcn_Greedy_greedyPlanner` stopped with an error when asked to plot a map with no route. Fixed; guarded by test case 20003.
- 2026-12-23 W002 The README matches the code (Q011 A).
- 2026-12-23 W001 Running the demo no longer replaces text in the repo's files or saves over its images (Q010 A).
- 2026-12-23 W003 Answered REQ_BoundedAStar_W005 with a receipt: a read-only check of how the greedy planner is called, and by which files. No code changed.
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
