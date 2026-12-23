# Demo: plan a route through a field of many obstacles

*Script `DemoScripts/script_demo_Greedy_manyObstacles.m`; it shows `fcn_Greedy_greedyPlanner` on a map made by the MapGen library. Menu option 2 of `script_demo_Greedy`.*

## How to run it

After `script_demo_Greedy` has run once (it installs the libraries and sets the path), type:
```
script_demo_Greedy_manyObstacles
```
To open it at a panel, for example panel 4:
```
demoStartPanel = 4; script_demo_Greedy_manyObstacles
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 5 | The goal: cross a field of obstacles from left to right | The map is 1 m by 1 m |
| 2 of 5 | The setup: 30 obstacles with 161 corners | Each corner is a place where the route may turn |
| 3 of 5 | The 3074 pairs of points that can see each other | Nearly every open space is crossed by a possible move |
| 4 of 5 (7 steps) | One choice per step: the moves in sight, and the one taken | The planner looks at 30 to 54 moves at a time, never at all 3074 |
| 5 of 5 | The summary: a route of 7 moves, 1.019 m long | The straight line, 1.000 m, is blocked; the route stays close to it |

## The idea

MapGen makes the map: it cuts the square into tiles around a set of points, drops the tiles at the edge, and shrinks the rest so there is room to pass. VGraph finds which corners see each other and what each move costs. The planner needs only the result:

```
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData);
```

Because the planner looks only at the moves in front of it, it does little work even on a map with thousands of possible moves.

## The last panel

![The last panel of the demo: 30 obstacles, the straight line from start to finish, and the greedy route close to it](../Images/DemoExplanation_manyObstacles_lastPanel.png)

## Try this

- Make another map: change `seedRange`, for example to `[1 30]` or `[160 189]`.
- Make the obstacles larger: `desiredRadius = 0.08;`.

## Where it is tested

`Functions/script_test_fcn_Greedy_greedyPlanner.m`, case 10001, uses a map of the same kind.
