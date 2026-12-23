# Demo: see when the greedy route is not the shortest

*Script `DemoScripts/script_demo_Greedy_notShortest.m`; it compares `fcn_Greedy_greedyPlanner` with MATLAB's own `shortestpath`. Menu option 3 of `script_demo_Greedy`.*

## How to run it

After `script_demo_Greedy` has run once (it installs the libraries and sets the path), type:
```
script_demo_Greedy_notShortest
```
To open it at a panel, for example panel 2:
```
demoStartPanel = 2; script_demo_Greedy_notShortest
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 5 | The map: four boxes between the start and the finish | There is a way above the first box and a way below it |
| 2 of 5 | The two first moves, with their costs | Both cost 10.75 m. The dotted lines show what the cost supposes: straight on to the finish, through whatever is there |
| 3 of 5 | The greedy route, 11.89 m | It goes below, meets the tall box, and has to climb over it |
| 4 of 5 | The shortest route, 10.81 m | It goes above. The greedy route is 10% longer |
| 5 of 5 | The summary | One early move decided the rest |

## The idea

The cost of a move holds the straight distance still to go. That is a guess: it does not know about obstacles further on. From the start, the tall box is hidden behind the first one, so the two ways look equal, and the planner takes the one with the lower point ID.

A planner that compares whole routes finds the shorter way. MATLAB's own does it with the same visibility graph:

```
edgeWeights = costOfMoving;
edgeWeights(isinf(edgeWeights)) = 0; % digraph reads 0 as "no edge"
[shortestIDs, shortestLength] = shortestpath(digraph(edgeWeights), startID, finishID);
```

## The last panel

![The last panel of the demo: the greedy route below the first box, and the shorter route above it](../Images/DemoExplanation_notShortest_lastPanel.png)

## Try this

- Take away the tall box: delete the row `5 -3 6 0.5` from `boxes`. The way below is then as short as the way above, and the greedy route is a shortest one.
- Move the start up a little, `startXY = [0 0.2];`: the way above now costs less, and the planner takes it.

## Where it is tested

`Functions/script_test_fcn_Greedy_greedyPlanner.m`, case 20002, checks on a small cost graph that the planner takes the cheapest first move even when the route is then longer.
