# Greedy   (project code GREDY)
<!-- Kit v0.9 (DRAFT), roles per KIT-D029. Made from Claude_BrennanStarterKit profiles: core, matlab on 2026-12-20. Fill in every <...>; delete sections that don't apply. Keep under ~100 lines: this file loads in every session in this repo. -->

**Owner: Sean Brennan (sbrennan@psu.edu)**   <!-- The repo owner (KIT-D029): reviews and merges into main (in branch mode Claude makes its own claude/ branches, KIT-D053; in owner-commits mode the owner makes them), approves exceptions, deletions and copies between repos. Skills say "the repo owner" and mean this person. -->

**Session marker: 🐞 Greedy**   <!-- One icon per project, from the list in the kit README; no two projects share one (KIT-D022). Every message starts with it, then the time. A second session on this project at the same time adds its role: 🐞 Greedy·UI. -->

**This file and `Documents/Claude/` are this project's rules and record.** Nothing else holds project rules (no copies in a Claude app project, no stray how-we-work files). If another document disagrees with this one, say so to the user.

## Git
- **Git mode: branch mode**   <!-- "branch mode" (default: Claude commits and pushes only claude/… branches; the repo owner merges into main) or "owner commits" (opt-out: Claude never commits). The two modes differ in .claude/settings.json. To switch modes, the repo owner runs the kit's update_repo_kit.ps1 -GitMode branch (or owner): it changes this line and the settings together, keeping the repo's own rules. Details: skill git-workflow. -->
- File sizes: under 20 MB may be committed; over 20 MB goes to `LargeData/` (never committed) unless the repo owner approves an exception, recorded in `Documents/Claude/style_exceptions.md` (KIT-D030). (GitHub warns at 50 MB and refuses 100 MB.) `LargeData/` is backed up by the repo owner, by hand: there is no large data yet, and Sean names the backup place when the first large file arrives (Q003 A, 2026-12-23); Claude reminds them after major data changes and weekly.

## Purpose
- Demonstrates a "greedy" path planner in MATLAB. (source: `README.md`:24)
- Given an N-by-N cost graph and a table of map points, it returns a route from start to finish around polygon obstacles, and the route's length. (source: `Functions/fcn_Greedy_greedyPlanner.m`:1-47, 381-387)
- For IVSG students and researchers, and for outside users of the group's public libraries. (source: Sean, Q004 A, 2026-12-23)

## Start here
- State: `Documents/Claude/handoff.md`, `work_queue.md`, `decisions.md` (the kit's start-up hook, installed on each computer, shows Claude the top of the handoff and the open work at session start).
- Paths on this computer (where this repo is, Claude's work folder `Project_Greedy`, git, MATLAB version): `CLAUDE.local.md`, one per computer, not committed. If it is missing, ask the user and create it from the kit's template.
- Design and reference docs: `Documents/Documentation_Greedy_<topic>.md`.
- Using the Claude app instead of Claude Code: paste `Documents/Claude/claude_app_project_instructions.md` into the app project's instructions.

## Commands
- Demo: `script_demo_Greedy`, in the repo root. It installs the libraries, sets the path and opens the demo menu. The first run needs internet access. (run hidden by Claude, 2026-12-23)
- One function's tests: `script_test_fcn_Greedy_<name>`, after the demo has run once in the same MATLAB session. (all four run by Claude, 2026-12-23)
- Full test suite: `script_test_all_functions` from the repo root, after the same setup. About 90 s. It writes its log to `script_test_fcn_Greedy_all_stdout.txt`, which git ignores. (run hidden by Claude, 2026-12-23)
- The suite runs each `%%` section of a test script on its own, so every test case must make its own variables: a script that passes when run whole can still fail there.
- Release check (about 2 min; it runs the full test suite too): the section "Check if repo is ready for release" in `script_demo_Greedy.m`. It warns that DebugTools is listed but not called; this is expected (only `script_test_all_functions` and the old planner call it). (run hidden by Claude, 2026-12-24)
- Hidden demo test: `setenv('MATLABFLAG_GREEDY_DEMO_MENU_RESPONSES','1|2|3|4|5|q')`, then the demo.

## Layout (only what differs from the profile's standard)
- The repo follows the IVSG template; its release is on the `IVSG template release` line of `script_demo_Greedy.m`.
- `Functions/`: one planner; its earlier version `fcn_Greedy_greedyPlanner_OLD.m`, which demo 5 and the planner's test script call, for comparison (Sean, Q012 B, 2026-12-23); and three demo helpers copied from the Templates repo (`fcn_Greedy_demoPanels`, `_demoMenu`, `_demoIcon`: a fix goes to Templates, not here).
- `Data/`: only `README_DATA.md`, an unfilled template. (source: file listing; that file)
- `Utilities/`: created by the installer to hold the dependency libraries; git-ignored. (source: `Installer/fcn_DebugTools_autoInstallRepos.m`:21-26; `.gitignore`)

## Single sources ("one list in one place")
- Dependency libraries and their subfolders: `dependencies.json`. The README's "Dependencies" says what each is for.
- The demos in the menu: `demoList` in `script_demo_Greedy.m` (EDIT HERE).   <!-- Other files point to the list instead of copying it (example: "what never goes to the student repo: README.md, 'What stays in this repo'"). -->

## Conventions for this repo
- Units and coordinates: 2D points (x, y) in meters; x to the right and y up; no z. (source: Sean, Q005 A, 2026-12-23)
- `pointsWithData` has 5 columns: x, y, point ID, obstacle ID (-1 for start and finish), start/finish flag (1 start, 2 finish, 0 other). (source: header of `fcn_Greedy_greedyPlanner.m`)
- `figNum` is the planner's last, optional, positional input: a number plots; `[]` does not plot; `-1` skips input checks and plots for speed. (source: `fcn_Greedy_greedyPlanner.m`)

## Related repos
- Change requests to any repo go to the shared folder `%USERPROFILE%\Desktop\Claude\Requests\<that repo>\`, never into that repo (skill `change-requests`, KIT-D052).   <!-- kit line: update_repo_kit.ps1 keeps it current -->
- Which of these may be read from this computer, and where they are: `CLAUDE.local.md` (Sean, Q009 A, 2026-12-23).
- Errata_MATLAB_Templates: the template this repo follows, and the source of the demo helpers and the bootstrap block.
- Errata_Tutorials_DebugTools: installer and path setup; also called by `script_test_all_functions` and the old planner.
- PathPlanning_MapTools_MapGenClassLibrary: makes and plots the obstacle maps.
- PathPlanning_GridFreePathPlanners_VGraph: point table, visibility graph and cost graph.
- PathPlanning_PathTools_PathClassLibrary: needed by MapGen, which lists it itself; not by this repo's own code.
- BoundedAStar holds an older copy of this planner, and asked about it (W003).

## Glossary
- vGraph (visibility graph): N-by-N matrix; 1 where one point can see another, 0 where not.
- cGraph (cost graph): the same size, holding the cost to go from the row's point to the column's point; `Inf` where there is no way.
- polytope: a polygon obstacle in the map. Concave or non-convex: with a notch.
- greedy: at each step the planner takes the open point with the lowest cost, and it stops as soon as the finish is in sight. (source: `fcn_Greedy_greedyPlanner.m`)

## Gotchas
- Every demo run checks GitHub for newer libraries, may replace folders in `Utilities/`, and copies the installer over itself. A changed `Installer/` file is expected: commit it.
- The start and finish must be the last two rows of `pointsWithData`, in that order; the planner does not check this.
- The returned `cost` is the route's length, not the sum of `cGraph` costs. With no route, `cost` and `route` are empty.
- A visibility graph is not a cost graph: its 0 for "blocked" would read as a free move.
- For an obstacle with a notch, tell both libraries: MapGen's `is_nonconvex` = 1 (it stops with an error otherwise) and VGraph's `isConcave` = 1.
- The old planner can fail: it did not finish on two maps with a notch, and stopped with an error on one ordinary map. So demo 5's maps are fixed: run any new map with a time limit. (source: `Documents/Documentation_Greedy_PlannerComparison.md`)
