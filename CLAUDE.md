# Greedy   (project code GREDY)
<!-- Kit v0.9 (DRAFT), roles per KIT-D029. Made from Claude_BrennanStarterKit profiles: core, matlab on 2026-12-20. Fill in every <...>; delete sections that don't apply. Keep under ~100 lines: this file loads in every session in this repo. -->

**Owner: Sean Brennan (sbrennan@psu.edu)**   <!-- The repo owner (KIT-D029): reviews and merges into main (in branch mode Claude makes its own claude/ branches, KIT-D053; in owner-commits mode the owner makes them), approves exceptions, deletions and copies between repos. Skills say "the repo owner" and mean this person. -->

**Session marker: 🐞 Greedy**   <!-- One icon per project, from the list in the kit README; no two projects share one (KIT-D022). Every message starts with it, then the time. A second session on this project at the same time adds its role: 🐞 Greedy·UI. -->

**This file and `Documents/Claude/` are this project's rules and record.** Nothing else holds project rules (no copies in a Claude app project, no stray how-we-work files). If another document disagrees with this one, say so to the user.

## Never open   <!-- KIT-D042. Files and folders Claude must never read, search, copy or check, even when asked indirectly. Each line here ALSO gets deny rules in .claude/settings.json, so Claude Code enforces it: "Read(/<path>)", "Edit(/<path>)" and "Bash(*<distinctive part of the name>*)" (a single leading / means "from the repo root"; use /<folder>/** for a whole folder). Never "//C:/...": with the colon it matches nothing (sandbox test 2026-12-07). The Read rule stops Claude's file tools and cat; only the Bash rule stops Windows type and Get-Content; the rule in the global CLAUDE.md covers everything else (scripts, MATLAB, wildcard names). Delete this section only if the repo has no such files. -->
- **Waiting on Sean** (Q002): no files named yet, so nothing is protected by a deny rule.

## Git
- **Git mode: branch mode**   <!-- "branch mode" (default: Claude commits and pushes only claude/… branches; the repo owner merges into main) or "owner commits" (opt-out: Claude never commits). The two modes differ in .claude/settings.json. To switch modes, the repo owner runs the kit's update_repo_kit.ps1 -GitMode branch (or owner): it changes this line and the settings together, keeping the repo's own rules. Details: skill git-workflow. -->
- File sizes: under 20 MB may be committed; over 20 MB goes to `LargeData/` (never committed) unless the repo owner approves an exception, recorded in `Documents/Claude/style_exceptions.md` (KIT-D030). (GitHub warns at 50 MB and refuses 100 MB.) `LargeData/` is backed up by the repo owner, by hand: **where is waiting on Sean** (Q003; git tracks no `LargeData/` files now); Claude reminds them after major data changes and weekly.

## Purpose
- Demonstrates a "greedy" path planner in MATLAB. (source: `README.md`:24)
- Given an N-by-N cost graph and a table of map points, it returns a route from start to finish around polygon obstacles, and the route's length. (source: `Functions/fcn_Greedy_greedyPlanner.m`:1-47, 381-387)
- For whom: **waiting on Sean** (Q004; the repo does not say).

## Start here
- State: `Documents/Claude/handoff.md`, `work_queue.md`, `decisions.md` (the kit's start-up hook, installed on each computer, shows Claude the top of the handoff and the open work at session start).
- Paths on this computer (where this repo is, Claude's work folder `Project_Greedy`, git, MATLAB version): `CLAUDE.local.md`, one per computer, not committed. If it is missing, ask the user and create it from the kit's template.
- Design and reference docs: `Documents/Documentation_Greedy_<topic>.md`.
- Using the Claude app instead of Claude Code: paste `Documents/Claude/claude_app_project_instructions.md` into the app project's instructions.

## Commands
*Read from the code; Claude has not run any of these.*
- Demo: `script_demo_Greedy`, in the repo root. It also sets up the path and needs internet access. **Do not run it yet: see Gotchas (W001).** This also holds up the test commands below, which need its path setup. (source: `script_demo_Greedy.m`:39-119)
- Full test suite: run the demo once in the same MATLAB session (it sets the path), then `script_test_all_functions` from the repo root. It appends its log to `script_test_fcn_Greedy_all_stdout.txt`, a tracked file. (source: `Functions/script_test_all_functions.m`:46-47, 149, 283-303)
- One function's tests: `script_test_fcn_Greedy_greedyPlanner`, after the same path setup. (source: that file)
- Rebuild or batch command: none found in the repo.

## Layout (only what differs from the profile's standard)
- `Functions/`: one planner, its earlier version `fcn_Greedy_greedyPlanner_OLD.m`, one test script and the test-suite runner. The demo and the test script call the old version for comparison. (source: file listing; `script_demo_Greedy.m`:226-227; `script_test_fcn_Greedy_greedyPlanner.m`:109-110)
- `Data/`: only `README_DATA.md`, an unfilled template. (source: file listing; that file)
- `Utilities/`: created by the installer to hold the dependency libraries; git-ignored. (source: `Installer/fcn_DebugTools_autoInstallRepos.m`:21-26; `.gitignore`)

## Single sources ("one list in one place")
- Dependency libraries and their subfolders: `dependencyURLs` and `dependencySubfolders` in `script_demo_Greedy.m`:62-83 (no EDIT HERE block). The README repeats the list; the two agree as of 2026-12-22. (source: both files compared)   <!-- Other files point to the list instead of copying it (example: "what never goes to the student repo: README.md, 'What stays in this repo'"). -->

## Conventions for this repo
- Units and coordinates (**UNCONFIRMED**, Q005): 2D points (x, y) in meters; x to the right and y up, as plotted; no z. (source: axis labels `x [m]`, `y [m]` in `fcn_Greedy_greedyPlanner.m`:410-411; the axis directions are Claude's inference from MATLAB's default plot)
- `pointsWithData` has 5 columns: x, y, point ID, obstacle ID (-1 for start and finish), start/finish flag (1 start, 2 finish, 0 other). (source: `fcn_Greedy_greedyPlanner.m`:19-32)
- `figNum` is the last, optional input: a number plots; `[]` does not plot; `-1` skips input checks and plots for speed. (source: `fcn_Greedy_greedyPlanner.m`:104-120, 166-174)

## Related repos
- Change requests to any repo go to the shared folder `%USERPROFILE%\Desktop\Claude\Requests\<that repo>\`, never into that repo (skill `change-requests`, KIT-D052).   <!-- kit line: update_repo_kit.ps1 keeps it current -->
- Read access from this computer: **waiting on Sean** (none approved in `CLAUDE.local.md`).
- Errata_Tutorials_DebugTools: installer, path setup, input checks. (source: `script_demo_Greedy.m`:105-125; `fcn_Greedy_greedyPlanner.m`:151)
- PathPlanning_MapTools_MapGenClassLibrary: makes and plots the obstacle maps. (source: `script_demo_Greedy.m`:198-213; `fcn_Greedy_greedyPlanner.m`:420)
- PathPlanning_GridFreePathPlanners_VGraph: point table, visibility graph and cost graph. (source: `script_demo_Greedy.m`:217-232)
- PathPlanning_PathTools_PathClassLibrary, PathPlanning_PathTools_GetUserInputPath, FieldDataCollection_VisualizingFieldData_PlotRoad: installed by the demo, but no code in this repo calls their functions by name; the libraries above may need them (not checked). (source: `script_demo_Greedy.m`:73-83; a search of the planner, test and demo files)

## Glossary
- vGraph (visibility graph): N-by-N matrix; 1 where one point can see another. (source: `fcn_Greedy_greedyPlanner.m`:12-15)
- cGraph (cost graph): the same size, holding the cost to go from the row's point to the column's point. (source: `README.md`:86; `fcn_Greedy_greedyPlanner.m`:12-17, 314-317)
- polytope: a polygon obstacle in the map. (source: `script_demo_Greedy.m`:196-213)
- greedy: at each step the planner takes the open point with the lowest cost. (source: `fcn_Greedy_greedyPlanner.m`:277-281)

## Gotchas
- **Do not run the demo until `fcn_DebugTools_replaceStringInDirectory` has been read** (W001; Sean, 2026-12-22). The demo calls it on the whole repo folder, so it may change files. It is not on this PC (no `Utilities/` folder), so which files it would change is not known. The demo also saves over two images in `Images/`. (source: `script_demo_Greedy.m`:124-125, 257-261)
- Every demo run checks GitHub for newer libraries, may replace folders in `Utilities/`, and copies the installer over itself. (source: `script_demo_Greedy.m`:48-50, 96-111; `Installer/fcn_DebugTools_autoInstallRepos.m`:291-415)
- The start and finish must be the last two rows of `pointsWithData`, in that order; the planner does not check this. (source: `fcn_Greedy_greedyPlanner.m`:145-155, 232-237)
- The returned `cost` is the route's length, not the sum of `cGraph` costs. (source: `fcn_Greedy_greedyPlanner.m`:383-387)
- The old planner hangs on non-convex obstacles; its test is switched off for that reason. (source: comment in `script_test_fcn_Greedy_greedyPlanner.m`:189-193)
- Parts of the README do not match the code (W002).
