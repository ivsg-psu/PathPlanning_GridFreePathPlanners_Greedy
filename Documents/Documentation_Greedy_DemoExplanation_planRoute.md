# Demo: plan a route around three obstacles, one choice at a time

*Script `DemoScripts/script_demo_Greedy_planRoute.m`; it shows `fcn_Greedy_greedyPlanner`. Menu option 1 of `script_demo_Greedy`.*

## How to run it

After `script_demo_Greedy` has run once (it installs the libraries and sets the path), type:
```
script_demo_Greedy_planRoute
```
To open it at a panel, for example panel 5:
```
demoStartPanel = 5; script_demo_Greedy_planRoute
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 6 | The goal: three obstacles, a start and a finish | The straight line from start to finish is blocked |
| 2 of 6 | The setup: the 12 corners, each with an ID | The route may turn only at these corners |
| 3 of 6 | The visibility graph: every two points that can see each other | It has every move the planner could make |
| 4 of 6 | The cost of each move from the start | A cost is the move's own length plus the straight distance from its end to the finish |
| 5 of 6 (3 steps) | The three choices, one per step | Corner 1 (9.56), then corner 2 (8.25), then the finish, as soon as it is in sight |
| 6 of 6 | The summary: the route, 9.75 m long | Going from the start straight to corner 2 would be a little shorter (9.72 m): the planner took corner 1 because its cost, 9.56, was lower |

## The idea

A greedy planner stands at a point, looks at the moves it can make, and takes the one that costs least. Then it looks again from there. It stops as soon as the finish is in sight.

The cost of each move is up to you: it is the input `cGraph`. Here it is the length of the move plus the distance still to go, both from the VGraph library. A move that is blocked costs `Inf`.

```
costOfMoving = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', -1);
costToFinish = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', -1);
cGraph = costOfMoving + costToFinish;
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData);
```

The planner takes the last two rows of `pointsWithData` as the start and the finish. `cost` is the length of the route, not the sum of the costs in `cGraph`.

## The last panel

![The last panel of the demo: three obstacles, their visibility graph, and the greedy route from the start by corners 1 and 2 to the finish](../Images/DemoExplanation_planRoute_lastPanel.png)

## Try this

- Use only the distance to the finish: `cGraph = costToFinish;`. The planner then goes straight from the start to corner 12, the point in sight nearest to the finish, and the route is a little longer (9.99 m).
- Move the finish, for example `finishXY = [9 5];`: the planner still goes below the first obstacle, although above is now shorter.

## Where it is tested

`Functions/script_test_fcn_Greedy_greedyPlanner.m`.
