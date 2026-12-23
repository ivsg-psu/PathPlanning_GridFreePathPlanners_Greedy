%% script_demo_Greedy_planRoute
% Demo: plan a route around three obstacles with fcn_Greedy_greedyPlanner,
% and see each choice the planner makes on the way.
%
% How to run: first run script_demo_Greedy from the repo root (it installs
% the libraries and puts this repo's folders on the path), then either
% choose this demo from its menu, or type:
%       script_demo_Greedy_planRoute
% To open it at a chosen panel (as its explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 5; script_demo_Greedy_planRoute
%
% It shows its work as panels in one figure, played by
% fcn_Greedy_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Explained in: Documents/Documentation_Greedy_DemoExplanation_planRoute.md
%
% This script was written on 2026_12_23 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.1 (2026-12-22)

% REVISION HISTORY:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script, in the style of the Templates repo's demos

% TO-DO:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2; % how long each step shows while playing

%% Check that this repo is set up
% Demo scripts use the repo's functions, so the path must be set first.
if ~exist('fcn_Greedy_greedyPlanner','file') || ~exist('fcn_Greedy_demoPanels','file') || ...
        ~exist('fcn_VGraph_costCalculate','file') || ~exist('fcn_MapGen_polytopesFillFieldsFromVertices','file')
    error('Run script_demo_Greedy first, from the repo root: it installs the libraries and puts this repo''s folders on the path.');
end

%% The goal, and the panel to start at
% The menu sets demoMenuChoice just before it runs this script, so the
% figure carries the option's number. A reader (or an explanation file)
% may set demoStartPanel to open the demo at that panel.
if exist('demoMenuChoice','var')
    demoLabel = sprintf('Demo %s', demoMenuChoice);
    clear demoMenuChoice
else
    demoLabel = 'Demo';
end
goalText = sprintf('%s: plan a route around three obstacles', demoLabel);
if exist('demoStartPanel','var')
    startPanel = demoStartPanel;
    clear demoStartPanel
else
    startPanel = 1;
end

%% The work: every result the panels show, computed first
% The map: three obstacles, a start and a finish, in meters
clear polytopes
polytopes(1).vertices = [1 1; 3 0.5; 3.5 2.5; 1.5 3; 1 1];
polytopes(2).vertices = [5 3; 7 2.5; 7.5 4.5; 5.5 5; 5 3];
polytopes(3).vertices = [4.5 -1.5; 6.5 -1; 6 0.5; 4 0; 4.5 -1.5];
polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes);
startXY  = [-0.5 1];
finishXY = [9 2];

% The points the route may use: every corner, then the start, then the
% finish (the planner takes the last two rows as the start and finish)
pointsWithData = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);

% Which points can see each other
isConcave = [];
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, (isConcave), (-1));

% The cost of each move: its own length, plus the distance still to go
% from its end. Blocked moves cost Inf
costOfMoving = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('movement distance'), (-1));
costToFinish = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('distance from finish'), (-1));
cGraph = costOfMoving + costToFinish;

% The function this demo shows
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData);

% The IDs of the points on the route, to show each choice
[~, routeIDs] = ismember(route, pointsWithData(:,1:2), 'rows');
numMoves = length(routeIDs)-1;

% What the drawing function needs, in one structure
sceneData.Polytopes = polytopes;
sceneData.PointsWithData = pointsWithData;
sceneData.VGraph = vGraph;
sceneData.CGraph = cGraph;
sceneData.RouteIDs = routeIDs;
sceneData.Cost = cost;

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
closingLine = ['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.'];
panels = [ ...
    fcn_INTERNAL_makePanel({'Panel 1 (goal): get from the start to the finish without crossing an obstacle'}, ...
    1, secondsPerStep, drawStage(1)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): the route may turn only at the obstacles'' corners: %.0f of them, each with an ID', ...
    size(pointsWithData,1)-2)}, 1, secondsPerStep, drawStage(2)); ...
    fcn_INTERNAL_makePanel({'Panel 3: the visibility graph (from the VGraph library) joins every two points that can see each other'}, ...
    1, secondsPerStep, drawStage(3)); ...
    fcn_INTERNAL_makePanel({'Panel 4: each move gets a cost: its own length, plus the straight distance from its end to the finish'; ...
    'These are the moves from the start, with their costs in meters.'}, 1, 2*secondsPerStep, drawStage(4)); ...
    fcn_INTERNAL_makePanel({'Panel 5: the planner takes the cheapest move it can see, then looks again from there'}, ...
    numMoves, 2*secondsPerStep, drawStage(5)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 6 (summary): the route has %.0f moves and is %.2f m long.', numMoves, cost); ...
    'Notice: the planner compares single moves, never whole routes. That makes it simple, but not always best.'; ...
    closingLine}, 1, secondsPerStep, drawStage(6))];

%% Play the panels
fcn_Greedy_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Greedy_planRoute', StartPanel=startPanel);


%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% fcn_INTERNAL_makePanel
function panel = fcn_INTERNAL_makePanel(lines, numSteps, secondsPerStep, drawFunction)
% One panel, with the fields fcn_Greedy_demoPanels reads
panel.Lines = lines;
panel.Nsteps = numSteps;
panel.Seconds = secondsPerStep;
panel.DrawFcn = drawFunction;
end % Ends fcn_INTERNAL_makePanel

%% fcn_INTERNAL_drawScene
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex)
% Draws one stage (1 the goal, 2 the corners, 3 the visibility graph, 4 the
% costs of the moves from the start, 5 one choice per step, 6 the route).
stepLines = {};
pointsWithData = sceneData.PointsWithData;
routeIDs = sceneData.RouteIDs;
startID = size(pointsWithData,1)-1;
finishID = size(pointsWithData,1);
fcn_INTERNAL_setAxes(demoAxes, [-1.5 10 -2.8 6]);
fcn_INTERNAL_drawObstacles(demoAxes, sceneData.Polytopes, [0.6 0.7 0.9], 'Obstacles');

if stage >= 3
    fcn_INTERNAL_drawEdges(demoAxes, sceneData.VGraph, pointsWithData, '-', 'Color', [0.7 0.88 0.7], 'LineWidth', 1, ...
        'DisplayName', 'The visibility graph');
end

% The point the planner stands at, and the moves it can choose from
currentID = [];
if 4 == stage
    currentID = startID;
    nextID = [];
    routeSoFar = [];
elseif 5 == stage
    currentID = routeIDs(stepIndex);
    nextID = routeIDs(stepIndex+1);
    routeSoFar = routeIDs(1:stepIndex+1);
end
if ~isempty(currentID)
    optionIDs = find(isfinite(sceneData.CGraph(currentID,:)));
    if 5 == stage
        optionIDs = setdiff(optionIDs, routeIDs(1:stepIndex)); % never back to a point already used
    end
    isOption = false(size(sceneData.VGraph));
    isOption(currentID, optionIDs) = true;
    isOption = isOption | isOption';
    fcn_INTERNAL_drawEdges(demoAxes, isOption, pointsWithData, '-', 'Color', [0 0.3 0.9], 'LineWidth', 1.5, ...
        'DisplayName', 'Moves to choose from');
end
if 5 == stage
    plot(demoAxes, pointsWithData(routeSoFar,1), pointsWithData(routeSoFar,2), '-', 'Color', [0.8 0 0.6], 'LineWidth', 4, ...
        'DisplayName', 'The route so far');
    if nextID == finishID
        stepLines = {sprintf('From %s the finish is in sight, so the planner goes straight to it.', fcn_INTERNAL_pointName(currentID, startID))};
    else
        stepLines = {sprintf('From %s, corner %.0f is the cheapest: %.2f m', fcn_INTERNAL_pointName(currentID, startID), ...
            nextID, sceneData.CGraph(currentID, nextID))};
    end
end
if 6 == stage
    plot(demoAxes, pointsWithData(routeIDs,1), pointsWithData(routeIDs,2), '-', 'Color', [0.8 0 0.6], 'LineWidth', 4, ...
        'DisplayName', sprintf('The greedy route, %.2f m', sceneData.Cost));
end
if stage >= 2
    fcn_INTERNAL_labelCorners(demoAxes, pointsWithData, 'k');
end
fcn_INTERNAL_drawEnds(demoAxes, pointsWithData(startID,1:2), pointsWithData(finishID,1:2));

% The costs last, so they stay readable above every line
if ~isempty(currentID)
    currentXY = pointsWithData(currentID,1:2);
    for optionID = optionIDs
        labelXY = currentXY + 0.62*(pointsWithData(optionID,1:2)-currentXY);
        labelColor = 'w';
        if isequal(optionID, nextID)
            labelColor = [1 0.85 0.95];
        end
        text(demoAxes, labelXY(1), labelXY(2), sprintf('%.2f', sceneData.CGraph(currentID,optionID)), ...
            'BackgroundColor', labelColor, 'EdgeColor', [0.4 0.4 0.4], 'HorizontalAlignment', 'center', 'FontSize', 8);
    end
end
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene

%% fcn_INTERNAL_pointName
function pointName = fcn_INTERNAL_pointName(pointID, startID)
% The words for a point: "the start", or "corner 4"
if pointID == startID
    pointName = 'the start';
else
    pointName = sprintf('corner %.0f', pointID);
end
end % Ends fcn_INTERNAL_pointName

%% fcn_INTERNAL_drawEdges
function fcn_INTERNAL_drawEdges(demoAxes, isEdge, pointsWithData, varargin)
% Draws every pair of points marked in isEdge as one line object (NaN
% between the pieces), so the legend has one entry. varargin holds the
% line's look, as plot takes it.
[fromIndex, toIndex] = find(triu(isEdge==1, 1));
edgeX = [pointsWithData(fromIndex,1)'; pointsWithData(toIndex,1)'; nan(1,length(fromIndex))];
edgeY = [pointsWithData(fromIndex,2)'; pointsWithData(toIndex,2)'; nan(1,length(fromIndex))];
plot(demoAxes, edgeX(:), edgeY(:), varargin{:});
end % Ends fcn_INTERNAL_drawEdges

%% fcn_INTERNAL_drawEnds
function fcn_INTERNAL_drawEnds(demoAxes, startXY, finishXY)
% The start (green) and the finish (red), each with its name
plot(demoAxes, startXY(1), startXY(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(demoAxes, finishXY(1), finishXY(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
text(demoAxes, startXY(1), startXY(2)+0.45, 'start', 'HorizontalAlignment', 'center');
text(demoAxes, finishXY(1), finishXY(2)+0.45, 'finish', 'HorizontalAlignment', 'center');
end % Ends fcn_INTERNAL_drawEnds

%% fcn_INTERNAL_labelCorners
function fcn_INTERNAL_labelCorners(demoAxes, pointsWithData, textColor)
% Writes the point ID of each obstacle corner just outside its obstacle
for ith_point = 1:size(pointsWithData,1)
    obstacleID = pointsWithData(ith_point,4);
    if obstacleID > 0
        sameObstacle = pointsWithData(:,4)==obstacleID;
        centerXY = mean(pointsWithData(sameObstacle,1:2), 1);
        awayDirection = pointsWithData(ith_point,1:2) - centerXY;
        labelXY = pointsWithData(ith_point,1:2) + 0.35*awayDirection/norm(awayDirection);
        text(demoAxes, labelXY(1), labelXY(2), sprintf('%.0f', pointsWithData(ith_point,3)), ...
            'HorizontalAlignment', 'center', 'Color', textColor, 'FontWeight', 'bold');
    end
end
end % Ends fcn_INTERNAL_labelCorners

%% fcn_INTERNAL_setAxes
function fcn_INTERNAL_setAxes(demoAxes, axisLimits)
% The same limits and labels at every step, so the map never moves
grid(demoAxes, 'on');
axis(demoAxes, 'equal');
xlim(demoAxes, axisLimits(1:2));
ylim(demoAxes, axisLimits(3:4));
xlabel(demoAxes, 'x [m]');
ylabel(demoAxes, 'y [m]');
end % Ends fcn_INTERNAL_setAxes

%% fcn_INTERNAL_drawObstacles
function fcn_INTERNAL_drawObstacles(demoAxes, polytopes, faceColor, displayName)
% Fills each obstacle, with one legend entry for all of them
for ith_poly = 1:length(polytopes)
    obstaclePatch = patch(demoAxes, polytopes(ith_poly).xv, polytopes(ith_poly).yv, faceColor, ...
        'FaceAlpha', 0.5, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1.5, 'DisplayName', displayName);
    if ith_poly > 1
        set(obstaclePatch, 'HandleVisibility', 'off');
    end
end
end % Ends fcn_INTERNAL_drawObstacles
