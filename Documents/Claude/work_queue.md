# Work queue: Greedy   (updated 2026-12-23)
Next IDs: Q009 · S001 · W004 · D002 · T001 · B001 · L001 · R001
<!-- Kit v0.9. The kit's startup hook shows Claude this file from the top down to the Item notes, Finished or Done section, each line cut at about 260 characters: keep the important parts near the top, and every card shown (the start-up text ends with "cut for length" when it is not; long sections go below Item notes). The priorities are cards: skill session-handoff and its cards.md (template, fields, rules; Kit W084). Claude updates the ID ledger in the same edit that assigns an ID. -->

## Goals
*Two to five goals: what will be true, for whom, and what shows it is reached. Every card names one. Claude drafts them marked (draft); the user confirms.*
- **G1 (draft) Anyone who clones this repo can run the greedy planner demo and its tests by following the README, without the run changing their files unexpectedly.** Done when: the README matches the code, and a demo run leaves no unexplained changes in git. (source: `README.md`:24, 97-110 for the first half; the second half is Claude's proposal)

## Names
*Names a cold reader (who knows the user's projects but not this session) would not know.*
- **greedy planner**: `fcn_Greedy_greedyPlanner`, the one main function of this repo. (source: `README.md`:158-160)
- **old planner**: `fcn_Greedy_greedyPlanner_OLD`, the version before the November 2025 rewrite, kept for comparison. (source: `Functions/fcn_Greedy_greedyPlanner.m`:87-93; `script_demo_Greedy.m`:226-227)
- **MapGen, VGraph, DebugTools**: the IVSG libraries for maps, visibility graphs, and setup and input checks. (source: `README.md`:135-139)

## Priorities
*As of: 2026-12-22 22:43*
*One card per open W- or T-item, ranked in the user's order (#1 first). Status is Now, Waiting, Paused, Blocked or Someday; Next by is the user's first name, Claude, or a repo. Fields and rules: skill session-handoff, cards.md.*

### #1 Running the demo does not change repo files unexpectedly
*The demo calls a string-replace function on the whole repo folder and saves over two images. Claude read the call, not the function, which lives in the DebugTools library and is not on this PC (no `Utilities/` folder). Sean, 2026-12-22: the demo must not be run until that function has been read.*
- **Status:** Blocked
- **Goal:** G1
- **What:** Find out what line 125 of `script_demo_Greedy.m` changes, then decide whether it and the image saves (lines 257-261) stay in the demo.
- **Why:** The line looks like a one-time renaming step (Laps to Greedy) left in the demo. If it still runs each time, it could edit files, including the kit's, without the user noticing.
- **How:** Read `fcn_DebugTools_replaceStringInDirectory` in a copy of DebugTools that Sean provides or approves (not from the web); only then run the demo on a clean branch and look at `git status`.
- **Then:** Claude proposes a fix; Sean decides.
- **Next by:** Sean
- **Next:** Give the path of a DebugTools copy Claude may read (Q008).
- **Sean's part:** Light: give the path, then decide whether the line stays
- **Duration:** Claude 5 min plus the demo's run time, Sean 5 min
- **Can start:** when a DebugTools copy is available to read
- **Waits on:** the function's code, which is not on this PC
- **As of:** 2026-12-22 22:42
- **ID:** W001

### #2 The README matches the code
*The README tells people to run `script_demo_Laps`, which is not in this repo. A check against the code found more mismatches, listed in Item notes. Sean asked to leave the README as it is for now.*
- **Status:** Now
- **Goal:** G1
- **What:** Correct `README.md` line 211 to `script_demo_Greedy`, and decide on the other mismatches under W002 in Item notes.
- **Why:** A new user who follows the README's example gets an error at the first step.
- **How:** Fix wrong content only; keep the README's layout and voice.
- **Then:** Sean reviews the wording in the pull request.
- **Next by:** Sean
- **Next:** Say when this may start, and which mismatches to fix.
- **Sean's part:** Light: pick the fixes and review them
- **Duration:** Claude 5 min, Sean 10 min
- **Can start:** now
- **As of:** 2026-12-22 22:43
- **ID:** W002

## Waiting on the user
*Only what is still undecided or untested; answered items come off as soon as they are read. A BUG answer closes the test and the fix becomes a card.*
### Questions
*Self-contained: files, items, options (recommended first), what each leads to.*
- **Q002** Which files in this repo must Claude never open? (A) None: the Never-open section of `CLAUDE.md` is deleted. (B) Sean names them: Claude lists them and proposes the deny rules.
- **Q003** Where is `LargeData/` backed up? (A) No large data yet: `CLAUDE.md` says so. (B) Sean names the place.
- **Q004** Who is this repo for? (A) IVSG and outside users of its public libraries. (B) IVSG only. The answer completes Purpose in `CLAUDE.md`.
- **Q005** Are these units and axes right: (x, y) in meters, x right, y up, no z? (A) Yes: the UNCONFIRMED mark in `CLAUDE.md` comes off. (B) No: Sean gives the right ones.
- **Q006** Is draft goal G1 (above) right? (A) Yes: the draft mark comes off. (B) No: Sean rewords it.
- **Q007** Which MATLAB version is on this computer, and where is it installed? The answer goes in `CLAUDE.local.md` (not committed).
- **Q008** Which related repos may Claude read, with their full paths? (A) None for now. (B) Sean lists them; they go in `CLAUDE.local.md`.

### Tests to run
*T-step ranges and the design file they are in.*
- 

## Bugs (open)
*Full B-items are kept here until closed (skill debugging).*
- 

## Rules learned (to place into the kit)
*`L### (<who>, YYYY-MM-DD HH:MM) "<their words>" → proposed layer: global / skill / project`*
- 

## Item notes
*Longer records of cards, by ID, when a card would grow too long.*

**W002: README claims that do not match the code** (read on 2026-12-22; nothing was run)
- Line 211 names `script_demo_Laps`; this repo's demo is `script_demo_Greedy.m`.
- Line 109 says the install happens only the first time. The demo clears its setup flags on every run (`script_demo_Greedy.m`:48-50, 99), so the installer checks GitHub each time and downloads any newer library.
- Line 87 says the start and finish are "usually" the last two points. The planner always takes the last two rows (`fcn_Greedy_greedyPlanner.m`:232-235).
- Lines 186 and 216 say every function has a test script. `fcn_Greedy_greedyPlanner_OLD` has none of its own; the planner's test script calls it.
- Line 123 describes "point and patch association" code, which is not in this repo.
- Lines 106 and 244 give the wrong repo address (`PathPlanning_GridFreePlanners_Greedy`). The address in `script_demo_Greedy.m`:9 is right: `https://github.com/ivsg-psu/PathPlanning_GridFreePathPlanners_Greedy`. (source: the output of `git push`, 2026-12-22 22:43) The README's title (lines 1 and 15) uses the same wrong name, and the link text on line 244 starts with `hhttps`. The image file on line 19 really has that name, so its link must stay unless the file is renamed too.
- Not checkable from this repo: line 101 (MATLAB 2020b or higher, because of DebugTools).

## Finished (newest first)
- 2026-12-23 W003 Answered REQ_BoundedAStar_W005 with a receipt: a read-only check of how the greedy planner is called, and by which files. No code changed.
- 2026-12-20 Project set up from Claude_BrennanStarterKit (core, matlab).
