# Demo: compare the old and the new planner

*Script `DemoScripts/script_demo_Greedy_oldAndNew.m`; it shows `fcn_Greedy_greedyPlanner_OLD` (before November 2025) beside `fcn_Greedy_greedyPlanner`. Menu option 5 of `script_demo_Greedy`.*

## How to run it

After `script_demo_Greedy` has run once (it installs the libraries and sets the path), type:
```
script_demo_Greedy_oldAndNew
```
To open it at a panel, for example panel 3:
```
demoStartPanel = 3; script_demo_Greedy_oldAndNew
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 3 | The goal, on the first map | Each map has 30 obstacles |
| 2 of 3 (3 steps) | Both routes, one map per step | Map 1: the old planner's route is shorter (1.015 m against 1.039 m). Maps 2 and 3: the new one's is (1.019 m against 1.027 m, and 1.047 m against 1.271 m) |
| 3 of 3 | The summary: how much longer each route is than the shortest one | On map 3 the old route is 25.8% too long, the new one 3.6% |

## The idea

Both planners take the cheapest move they can see. They differ in what they are given and in how they find the route back:

- **The old planner** takes the visibility graph and works out the costs itself. It adds up the distance already moved, and pieces the route together from the points it visited.
- **The new planner** takes a cost graph, so the user chooses what a move costs. It remembers which point led to which, so it always finds its way back.

```
[costOld, routeOld] = fcn_Greedy_greedyPlanner_OLD(vGraph, pointsWithData, startPointData, finishPointData, polytopes, -1);
[costNew, routeNew] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, -1);
```

The old `route` has five columns, and starts with the start point twice; the new one has two, x and y.

**The three maps are fixed on purpose.** On some other maps the old planner stops with an error or never finishes. The results on eleven maps are in [Documentation_Greedy_PlannerComparison.md](Documentation_Greedy_PlannerComparison.md).

## The last panel

![The last panel of the demo: bars that show how much longer each planner's route is than the shortest, on three maps](../Images/DemoExplanation_oldAndNew_lastPanel.png)

## Try this

- Change `firstSeeds` to `[1 120 280]`: three more maps that both planners finish.
- Use new code with `fcn_Greedy_greedyPlanner` only: the old planner is kept for comparison.

## Where it is tested

`Functions/script_test_fcn_Greedy_greedyPlanner.m` tests the new planner, and runs the old one in case 10001. The old planner has no test script of its own.
