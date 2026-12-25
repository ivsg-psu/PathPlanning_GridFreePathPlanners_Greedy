# Demo: plan a route around an obstacle with a notch

*Script `DemoScripts/script_demo_Greedy_concaveObstacle.m`; it shows `fcn_Greedy_greedyPlanner` on a concave (non-convex) obstacle. Menu option 4 of `script_demo_Greedy`.*

## How to run it

After `script_demo_Greedy` has run once (it installs the libraries and sets the path), type:
```
script_demo_Greedy_concaveObstacle
```
To open it at a panel, for example panel 3:
```
demoStartPanel = 3; script_demo_Greedy_concaveObstacle
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 5 | The goal: go around an obstacle, starting in front of its notch | The finish is on the other side |
| 2 of 5 | The setup: the five corners | Corner 1 is the inside of the notch |
| 3 of 5 (4 steps) | One choice per step, with the cost of each move in sight | Corner 1 costs least (6.73), so the planner walks into the notch, then has to come out by corner 2 |
| 4 of 5 | The greedy route, 10.10 m, and the shortest, 8.74 m | The shortest route skips the notch |
| 5 of 5 | The summary | The notch is a dead end, but the planner still reaches the finish |

## The idea

The inside corner of a notch can be close to the finish in a straight line and still lead nowhere. A greedy planner cannot tell, so it goes in. It then takes the cheapest move from there, which leads out again.

Both libraries must be told that the notch is meant:

```
polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes, isNonconvex);   % isNonconvex = 1
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, isConcave, -1);   % isConcave = 1
```

Without the first, MapGen stops with an error.

## The last panel

![The last panel of the demo: the greedy route goes into the notch and out again; the shortest route skips it](../Images/DemoExplanation_concaveObstacle_lastPanel.png)

## Try this

- Start below the obstacle, `startXY = [-1.5 -2.5];`: the finish is then in sight at once, and the planner goes straight to it.
- Make the notch deeper: change the first and last vertex from `[0 0]` to `[2 0]`. The way in and out is longer (13.32 m in all), and the shortest route is still 8.74 m.

## Where it is tested

`Functions/script_test_fcn_Greedy_greedyPlanner.m`, case 20001: the same map, with its route and length checked.
