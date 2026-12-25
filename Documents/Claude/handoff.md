# Handoff — 2026-12-24 22:58 ET
Was doing: W004, template v1.10 with a menu of five demos, on branch claude/2026-12-20-kit-add. Sean passed the demos (T001); the release notes for Greedy_v2026_12_24 are in README.md; the fixed demo player from Templates is in (W007 done). All tests pass.
Files touched (uncommitted): see `git status`. CLAUDE.local.md is git-ignored and never committed.
Running now: nothing
Next step: after Sean merges the pull request, `git fetch origin`; new work starts on a new claude/ branch from origin/main. If the release is not published yet, post the release notes again.
Open questions: none
Waiting on the user: merge the pull request, then publish the release Greedy_v2026_12_24 (W004); publish a new MapGen release (W006)
Gotchas found this session: see Gotchas in CLAUDE.md. The release check warns that DebugTools and PathClass are listed but not called: expected (the old planner and script_test_all_functions use DebugTools; PathClass is W006). A demo run replaces libraries in Utilities when a newer release is out, so do not run it beside tests that use them.
Commit message ready: none
Context not carried over: none
