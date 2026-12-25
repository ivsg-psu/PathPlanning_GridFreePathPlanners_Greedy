# Handoff — 2026-12-24 23:07 ET
Was doing: W004 is finished: template v1.10 with a menu of five demos is on main (d8470c6) and released as Greedy_v2026_12_24. This record is on branch claude/2026-12-24-records, not merged; it can go with the next batch.
Files touched (uncommitted): see `git status`. CLAUDE.local.md is git-ignored and never committed.
Running now: nothing
Next step: when MapGen has a release newer than 2025-11-21, take PathClass out of dependencies.json, the README and the comment in script_demo_Greedy.m, on this branch, and run the demos hidden (W006).
Open questions: none
Waiting on the user: publish a new MapGen release, from MapGen's own session (W006)
Gotchas found this session: see Gotchas in CLAUDE.md. The release check warns that DebugTools and PathClass are listed but not called: expected (the old planner and script_test_all_functions use DebugTools; PathClass is W006). A demo run replaces libraries in Utilities when a newer release is out, so do not run it beside tests that use them.
Commit message ready: none
Context not carried over: none
