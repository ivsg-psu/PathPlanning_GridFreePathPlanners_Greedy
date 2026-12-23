# The old and the new greedy planner on the same maps

*Made for Sean's question of 2026-12-23 ("can Claude generate a test image of the output results?"), to decide what becomes of `fcn_Greedy_greedyPlanner_OLD` (Q012).*

**Status:** results from 2026-12-23, Sean Brennan (drafted with Claude).

## Review now

- Q012, below: what to do with the old planner.

## 1. The picture

![Four maps with the old planner's route in orange, the new planner's in magenta, and the shortest possible route dotted](../Images/PlannerComparison_fourMaps.png)

- **Top left:** both planners go almost the same way.
- **Top right:** they differ. Here the new one is a little shorter.
- **Bottom left:** both take the same detour; neither finds the shortest route.
- **Bottom right:** an obstacle with a notch. The old planner never finished; the new one did.

## 2. All the maps

Route lengths in meters. The shortest route is from MATLAB's own `shortestpath`.

| Map | Old planner | New planner | Shortest |
|---|---|---|---|
| Halton map from point 1 | 1.0056 | 1.0060 | 1.0055 |
| Halton map from point 40 | 1.0154 | 1.0388 | 1.0070 |
| Halton map from point 80 | 1.0275 | 1.0186 | 1.0070 |
| Halton map from point 120 | 1.0197 | 1.0408 | 1.0051 |
| Halton map from point 160 | 1.2715 | 1.0471 | 1.0108 |
| Halton map from point 200 | 1.0460 | 1.0509 | 1.0346 |
| Halton map from point 240 | **stopped with an error** | 1.0040 | 1.0010 |
| Halton map from point 280 | 1.0094 | 1.0094 | 1.0094 |
| Four boxes (demo 3) | 11.8885 | 11.8885 | 10.8060 |
| Obstacle with a small notch (demo 4) | **did not finish** | 10.1037 | 8.7417 |
| Obstacle with a deep notch | **did not finish** | 16.0308 | 11.3080 |

## 3. What this shows

- **The new planner always finished:** 11 of 11 maps. The old one finished 8 of 11, and one of its failures was an ordinary map with no notch.
- **Neither is always shorter.** Of the 8 maps both finished, the old route was shorter on 4, the new one on 2, and 2 were equal. The old planner's worst route was 26% longer than the shortest; on the same maps the new planner's worst was 10%.
- **The old planner's `route` starts with the start point twice**, on every map it finished.

Eleven maps are few: they show that the old planner can fail, not how often it does.

## 4. How it was checked

Claude ran both planners hidden in MATLAB R2025b, with the libraries `script_demo_Greedy` installs. The Halton maps are made as in demo 2, with 30 points each, starting from the point named. The new planner's cost graph was the movement distance plus the distance to the finish. The old planner ran from a copy with a loop counter added, so it stopped after 20000 turns instead of hanging; its method was not changed.

## Open questions

### Question list

**Q012** What should become of the old planner, `fcn_Greedy_greedyPlanner_OLD`? The demos do not use it now; only the planner's test script calls it, for a comparison.
- (A) *Recommended.* Leave the demos with the new planner only. The old file and the test's comparison stay.
- (B) Put the comparison back into the demos, on a map where the old planner works.

## Change log

- 2026-12-23, Claude: first version.
