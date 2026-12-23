# Work queue: Greedy   (updated 2026-12-23)
Next IDs: Q016 · S001 · W007 · D008 · T002 · B003 · L001 · R001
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
*As of: 2026-12-23 04:41*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 Sean has watched the four demos and is happy with how they look
*The main demo now opens a menu of four demos. Claude played them hidden and checked every panel's picture and numbers. Nobody has yet seen them on a screen.*
- **Status:** Now
- **Goal:** G1
- **What:** Run the demo menu once and judge the look, the pace and the wording. The steps are under "Tests to run".
- **Why:** The demos are the first thing a new user sees, and only a person can judge whether they are clear.
- **How:** `script_demo_Greedy`, then click each demo.
- **Then:** Claude fixes what Sean notes; then the branch is ready to merge.
- **Next by:** Sean
- **Next:** Run T001.
- **Sean's part:** Light: watch four demos, about 25 s each
- **Duration:** Claude 5 min for fixes, Sean 10 min
- **Can start:** now
- **As of:** 2026-12-23 04:41
- **ID:** T001

### #2 The template update is on main
*The repo was moved to template v1.8 on the branch `claude/2026-12-20-kit-add`, together with the Claude setup files. It is pushed, not merged.*
- **Status:** Waiting
- **Goal:** G1
- **What:** Merge the branch, then publish a release, so that other repos get the new planner file.
- **Why:** Other repos install a library's newest release, not its branch or `main`.
- **How:** Claude posts the merge request; after the merge, Claude writes the release notes for Sean to publish.
- **Then:** Repos that use Greedy pick up the release at their next demo run.
- **Next by:** Sean
- **Next:** Finish T001, then ask for the merge request.
- **Sean's part:** Light: review and merge the pull request, publish the release
- **Duration:** Claude 5 min, Sean 15 min
- **Can start:** after T001
- **Waits on:** T001
- **As of:** 2026-12-23 04:41
- **ID:** W004

### #3 The repo holds only files it uses
*Three tracked files look left over: a Laps presentation, a figure file nothing links to, and a test log. Claude removes nothing without Sean's word.*
- **Status:** Waiting
- **Goal:** G1
- **What:** Remove the leftover files from the repo, or say why they stay.
- **Why:** The template keeps only images and documents in use, so that a new user is not misled by another repo's files.
- **How:** `git rm` in a commit that Sean reviews; git history keeps the files.
- **Then:** Claude updates `CLAUDE.md` if the test log goes.
- **Next by:** Sean
- **Next:** Answer Q015.
- **Sean's part:** Light: one answer
- **Duration:** Claude 5 min, Sean 1 min
- **Can start:** when Q015 is answered
- **Waits on:** Q015
- **As of:** 2026-12-23 04:41
- **ID:** W005

### #4 Greedy lists only the libraries it uses itself
*MapGen needs PathClass, but MapGen's release of 2025-11-21 does not say so, so Greedy lists PathClass for it. MapGen's own repo already has the list; it is not in a release yet.*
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
- **As of:** 2026-12-23 04:41
- **ID:** W006

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q012** What should become of the old planner, `fcn_Greedy_greedyPlanner_OLD`? The demos no longer use it. (A) Leave the demos with the new planner only; the old file and the test's comparison stay. (B) Put the comparison back into the demos. The picture Sean asked for: `Documents/Documentation_Greedy_PlannerComparison.md`.
- **Q015** May Claude remove three leftover files from the repo (git history keeps them): `Documents/LapsLibrary.pptx` (not opened; its name is another repo's), `Images/fcn_Greedy_greedyPlanner.fig` (nothing links to it), and `script_test_fcn_Greedy_all_stdout.txt` (a test log that grows at each full test run)? (A) Remove all three. (B) Remove only the first two; keep the log. (C) Keep all.

### Tests to run
*T-step ranges and the design file they are in.*
- **T001** The demo menu, on screen. Code has checked that it runs and that its numbers are right; Sean judges the look.
  - In MATLAB: `close all; clear functions; clc`, open `script_demo_Greedy.m` from this repo and press Run. Then click demos 1 to 4.
  - Is each demo clear to someone who has not seen the planner before?
  - Is the pace right, and are the cost labels readable where they sit close together (demo 1, panels 4 and 5)?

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
- 2026-12-23 B002 The planner's test case 20001 (an obstacle with a notch) stopped with an error in the released MapGen, which must be told that a notch is meant. Fixed in the test script.
- 2026-12-23 B001 `fcn_Greedy_greedyPlanner` stopped with an error when asked to plot a map with no route. Fixed; guarded by test case 20003.
- 2026-12-23 W002 The README matches the code (Q011 A).
- 2026-12-23 W001 Running the demo no longer replaces text in the repo's files or saves over its images (Q010 A).
- 2026-12-23 W003 Answered REQ_BoundedAStar_W005 with a receipt: a read-only check of how the greedy planner is called, and by which files. No code changed.
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
