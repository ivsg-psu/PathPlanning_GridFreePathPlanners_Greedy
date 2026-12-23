%% script_demo_Greedy_concaveObstacle
% Demo: plan a route around an obstacle with a notch (a concave, or
% non-convex, obstacle) with fcn_Greedy_greedyPlanner.
%
% How to run: first run script_demo_Greedy from the repo root (it installs
% the libraries and puts this repo's folders on the path), then either
% choose this demo from its menu, or type:
%       script_demo_Greedy_concaveObstacle
% To open it at a chosen panel (as its explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Greedy_concaveObstacle
%
% It shows its work as panels in one figure, played by
% fcn_Greedy_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Explained in: Documents/Documentation_Greedy_DemoExplanation_concaveObstacle.md
%
% This script was written on 2026_12_23 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.1 (2026-12-22)

% REVISION HISTORY:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script, on the map of test case 20001 in
%   % script_test_fcn_Greedy_greedyPlanner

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
goalText = sprintf('%s: plan a route around an obstacle with a notch', demoLabel);
if exist('demoStartPanel','var')
    startPanel = demoStartPanel;
    clear demoStartPanel
else
    startPanel = 1;
end

%% The work: every result the panels show, computed first
% The map: one obstacle with a notch, in meters. The 1 tells MapGen that a
% notch is meant (it stops with an error otherwise)
clear polytopes
polytopes(1).vertices = [0 0; -1 -2; 4 -1; 3 2.5; -1.5 1; 0 0];
isNonconvex = 1;
polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes, isNonconvex);
startXY  = [-0.5 -0.5];
finishXY = [6 -0.5];

% The points, which of them see each other (isConcave = 1 for a notch), and
% what each move costs
pointsWithData = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);
isConcave = 1;
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, (isConcave), (-1));
costOfMoving = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('movement distance'), (-1));
costToFinish = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('distance from finish'), (-1));
cGraph = costOfMoving + costToFinish;

% The function this demo shows
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData);

% The shortest route there is, from MATLAB's own shortestpath, to compare
startID  = size(pointsWithData,1)-1;
finishID = size(pointsWithData,1);
edgeWeights = costOfMoving;
edgeWeights(isinf(edgeWeights)) = 0; % digraph reads 0 as "no edge"
[shortestIDs, shortestLength] = shortestpath(digraph(edgeWeights), startID, finishID);

% The IDs of the points on the route, to show each choice
[~, routeIDs] = ismember(route, pointsWithData(:,1:2), 'rows');
numMoves = length(routeIDs)-1;

% What the drawing function needs, in one structure
sceneData.Polytopes = polytopes;
sceneData.PointsWithData = pointsWithData;
sceneData.CGraph = cGraph;
sceneData.RouteIDs = routeIDs;
sceneData.Cost = cost;
sceneData.ShortestRoute = pointsWithData(shortestIDs,1:2);
sceneData.ShortestLength = shortestLength;

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
closingLine = ['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.'];
panels = [ ...
    fcn_INTERNAL_makePanel({'Panel 1 (goal): go around an obstacle with a notch, starting in front of the notch'}, ...
    1, secondsPerStep, drawStage(1)); ...
    fcn_INTERNAL_makePanel({'Panel 2 (setup): the notch''s inner corner counts as a point the route may use, like any other corner'}, ...
    1, secondsPerStep, drawStage(2)); ...
    fcn_INTERNAL_makePanel({'Panel 3: each choice, with the cost of every move in sight (its length, plus what is left to go)'}, ...
    numMoves, 2*secondsPerStep, drawStage(3)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 4: the greedy route is %.2f m long; the shortest, which skips the notch, is %.2f m', cost, shortestLength)}, ...
    1, 2*secondsPerStep, drawStage(4)); ...
    fcn_INTERNAL_makePanel({'Panel 5 (summary): the notch points toward the finish, so its corner looks cheap: the planner walks in.'; ...
    'Notice: it is a dead end, but the planner takes the way out from there and still reaches the finish.'; ...
    closingLine}, 1, secondsPerStep, drawStage(4))];

%% Play the panels
fcn_Greedy_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Greedy_concaveObstacle', StartPanel=startPanel);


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
% Draws one stage (1 the map, 2 the points, 3 one choice per step, 4 the
% greedy route and the shortest one).
stepLines = {};
pointsWithData = sceneData.PointsWithData;
routeIDs = sceneData.RouteIDs;
startID  = size(pointsWithData,1)-1;
finishID = size(pointsWithData,1);
grid(demoAxes, 'on');
axis(demoAxes, 'equal');
xlim(demoAxes, [-3 7]);
ylim(demoAxes, [-3.5 4]);
xlabel(demoAxes, 'x [m]');
ylabel(demoAxes, 'y [m]');
patch(demoAxes, sceneData.Polytopes(1).xv, sceneData.Polytopes(1).yv, [0.6 0.7 0.9], ...
    'FaceAlpha', 0.5, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1.5, 'DisplayName', 'The obstacle');

% Stage 3: the moves in sight from where the planner stands, and its choice
if 3 == stage
    currentID = routeIDs(stepIndex);
    nextID = routeIDs(stepIndex+1);
    currentXY = pointsWithData(currentID,1:2);
    optionIDs = setdiff(find(isfinite(sceneData.CGraph(currentID,:))), routeIDs(1:stepIndex)); % never back to a point already used
    for optionID = optionIDs
        optionXY = pointsWithData(optionID,1:2);
        optionLine = plot(demoAxes, [currentXY(1) optionXY(1)], [currentXY(2) optionXY(2)], '-', 'Color', [0 0.3 0.9], ...
            'LineWidth', 1.5, 'DisplayName', 'Moves to choose from');
        if optionID ~= optionIDs(1)
            set(optionLine, 'HandleVisibility', 'off'); % one legend entry for all moves
        end
    end
    plot(demoAxes, pointsWithData(routeIDs(1:stepIndex+1),1), pointsWithData(routeIDs(1:stepIndex+1),2), '-', ...
        'Color', [0.8 0 0.6], 'LineWidth', 4, 'DisplayName', 'The route so far');
    if nextID == finishID
        stepLines = {sprintf('Choice %.0f: the finish is in sight, so the planner goes straight to it', stepIndex)};
    else
        stepLines = {sprintf('Choice %.0f: corner %.0f costs least, %.2f m', stepIndex, nextID, sceneData.CGraph(currentID,nextID))};
    end
end
if 4 == stage
    plot(demoAxes, sceneData.ShortestRoute(:,1), sceneData.ShortestRoute(:,2), '--', 'Color', [0 0.5 0], 'LineWidth', 5, ...
        'DisplayName', sprintf('The shortest route, %.2f m', sceneData.ShortestLength));
    plot(demoAxes, pointsWithData(routeIDs,1), pointsWithData(routeIDs,2), '.-', 'Color', [0.8 0 0.6], 'LineWidth', 2.5, ...
        'MarkerSize', 16, 'DisplayName', sprintf('The greedy route, %.2f m', sceneData.Cost));
end

% The corners' IDs, each away from the middle of the obstacle
if stage >= 2
    centerXY = mean(pointsWithData(1:startID-1,1:2), 1);
    for ith_corner = 1:startID-1
        cornerXY = pointsWithData(ith_corner,1:2);
        awayDirection = (cornerXY-centerXY)/norm(cornerXY-centerXY);
        plot(demoAxes, cornerXY(1), cornerXY(2), 'k.', 'MarkerSize', 14, 'HandleVisibility', 'off');
        text(demoAxes, cornerXY(1)+0.35*awayDirection(1), cornerXY(2)+0.35*awayDirection(2), sprintf('%.0f', ith_corner), ...
            'HorizontalAlignment', 'center', 'FontWeight', 'bold');
    end
end

% The start (green) and the finish (red), each with its name
plot(demoAxes, pointsWithData(startID,1), pointsWithData(startID,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(demoAxes, pointsWithData(finishID,1), pointsWithData(finishID,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
text(demoAxes, pointsWithData(startID,1)-0.2, pointsWithData(startID,2), 'start', 'HorizontalAlignment', 'right');
text(demoAxes, pointsWithData(finishID,1), pointsWithData(finishID,2)+0.4, 'finish', 'HorizontalAlignment', 'center');

% The costs last, so they stay readable above every line
if 3 == stage
    for optionID = optionIDs
        labelXY = currentXY + 0.6*(pointsWithData(optionID,1:2)-currentXY);
        labelColor = 'w';
        if optionID == nextID
            labelColor = [1 0.85 0.95];
        end
        text(demoAxes, labelXY(1), labelXY(2), sprintf('%.2f', sceneData.CGraph(currentID,optionID)), ...
            'BackgroundColor', labelColor, 'EdgeColor', [0.4 0.4 0.4], 'HorizontalAlignment', 'center', 'FontSize', 8);
    end
end
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene
