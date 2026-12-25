%% script_demo_Greedy_notShortest
% Demo: a map where the route of fcn_Greedy_greedyPlanner is not the
% shortest one, and why.
%
% How to run: first run script_demo_Greedy from the repo root (it installs
% the libraries and puts this repo's folders on the path), then either
% choose this demo from its menu, or type:
%       script_demo_Greedy_notShortest
% To open it at a chosen panel (as its explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Greedy_notShortest
%
% It shows its work as panels in one figure, played by
% fcn_Greedy_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Explained in: Documents/Documentation_Greedy_DemoExplanation_notShortest.md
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
secondsPerStep = 3; % how long each step shows while playing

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
goalText = sprintf('%s: see when the greedy route is not the shortest', demoLabel);
if exist('demoStartPanel','var')
    startPanel = demoStartPanel;
    clear demoStartPanel
else
    startPanel = 1;
end

%% The work: every result the panels show, computed first
% The map: four boxes, each [left bottom right top], in meters
boxes = [0.5 2 3 5.5; 5 -3 6 0.5; 1.5 -1.5 4 1.5; 6 1.5 7.5 3];
clear polytopes
for ith_box = 1:size(boxes,1)
    thisBox = boxes(ith_box,:);
    polytopes(ith_box).vertices = [thisBox([1 2]); thisBox([3 2]); thisBox([3 4]); thisBox([1 4]); thisBox([1 2])]; %#ok<SAGROW>
end
polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes);
startXY  = [0 0];
finishXY = [10 0];

% The points, which of them see each other, and what each move costs
pointsWithData = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);
isConcave = [];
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
shortestRoute = pointsWithData(shortestIDs,1:2);
percentLonger = 100*(cost/shortestLength-1);

% The first choice: the cost of the corner each route goes to first
[~, firstGreedyID] = ismember(route(2,:), pointsWithData(:,1:2), 'rows');
firstShortestID = shortestIDs(2);

% What the drawing function needs, in one structure
sceneData.Polytopes = polytopes;
sceneData.PointsWithData = pointsWithData;
sceneData.Route = route;
sceneData.Cost = cost;
sceneData.ShortestRoute = shortestRoute;
sceneData.ShortestLength = shortestLength;
sceneData.FirstIDs = [firstGreedyID firstShortestID];
sceneData.FirstCosts = cGraph(startID, [firstGreedyID firstShortestID]);

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
closingLine = ['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.'];
panels = [ ...
    fcn_INTERNAL_makePanel({'Panel 1 (goal): is the greedy route the shortest one? Here is a map where it is not'}, ...
    1, secondsPerStep, drawStage(1)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 2: at the start, going above or below the first box costs the same: %.2f m', sceneData.FirstCosts(1)); ...
    'The tall box behind it cannot be seen from the start, so nothing warns the planner.'}, 1, 1.5*secondsPerStep, drawStage(2)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 3: the planner goes below, meets the tall box, and has to climb over it: %.2f m', cost)}, ...
    1, secondsPerStep, drawStage(3)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 4: the shortest route goes above: %.2f m. The greedy route is %.0f%% longer', shortestLength, percentLonger)}, ...
    1, secondsPerStep, drawStage(4)); ...
    fcn_INTERNAL_makePanel({'Panel 5 (summary): a greedy planner compares single moves, never whole routes, so one early move can cost distance.'; ...
    'Notice: when the shortest route matters, use a planner that compares whole routes, such as Dijkstra or A-star.'; ...
    closingLine}, 1, secondsPerStep, drawStage(4))];

%% Play the panels
fcn_Greedy_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Greedy_notShortest', StartPanel=startPanel);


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
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex) %#ok<INUSD>
% Draws one stage (1 the map, 2 the first choice, 3 the greedy route, 4 the
% shortest route beside it).
stepLines = {};
pointsWithData = sceneData.PointsWithData;
startXY  = pointsWithData(end-1,1:2);
finishXY = pointsWithData(end,1:2);
grid(demoAxes, 'on');
axis(demoAxes, 'equal');
xlim(demoAxes, [-1 11]);
ylim(demoAxes, [-3.5 6]);
xlabel(demoAxes, 'x [m]');
ylabel(demoAxes, 'y [m]');

for ith_poly = 1:length(sceneData.Polytopes)
    obstaclePatch = patch(demoAxes, sceneData.Polytopes(ith_poly).xv, sceneData.Polytopes(ith_poly).yv, [0.6 0.7 0.9], ...
        'FaceAlpha', 0.5, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1.5, 'DisplayName', 'Obstacles');
    if ith_poly > 1
        set(obstaclePatch, 'HandleVisibility', 'off'); % one legend entry for all obstacles
    end
end

% Stage 2: the two first moves, each with its cost
if 2 == stage
    for ith_move = 1:2
        cornerXY = pointsWithData(sceneData.FirstIDs(ith_move),1:2);
        moveLine = plot(demoAxes, [startXY(1) cornerXY(1)], [startXY(2) cornerXY(2)], '-', 'Color', [0 0.3 0.9], 'LineWidth', 2.5, ...
            'DisplayName', 'A first move');
        remainingLine = plot(demoAxes, [cornerXY(1) finishXY(1)], [cornerXY(2) finishXY(2)], ':', 'Color', [0.85 0.33 0.1], ...
            'LineWidth', 1.5, 'DisplayName', 'What its cost supposes: straight on to the finish');
        if ith_move > 1
            set([moveLine remainingLine], 'HandleVisibility', 'off');
        end
        text(demoAxes, cornerXY(1)-0.15, cornerXY(2)+0.4*sign(cornerXY(2)), sprintf('%.2f m', sceneData.FirstCosts(ith_move)), ...
            'BackgroundColor', 'w', 'EdgeColor', [0.4 0.4 0.4], 'HorizontalAlignment', 'right', 'FontSize', 9);
    end
end
if stage >= 4
    plot(demoAxes, sceneData.ShortestRoute(:,1), sceneData.ShortestRoute(:,2), '--', 'Color', [0 0.5 0], 'LineWidth', 3, ...
        'DisplayName', sprintf('The shortest route, %.2f m', sceneData.ShortestLength));
end
if stage >= 3
    plot(demoAxes, sceneData.Route(:,1), sceneData.Route(:,2), '.-', 'Color', [0.8 0 0.6], 'LineWidth', 3, 'MarkerSize', 16, ...
        'DisplayName', sprintf('The greedy route, %.2f m', sceneData.Cost));
end

% The start (green) and the finish (red), each with its name
plot(demoAxes, startXY(1), startXY(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(demoAxes, finishXY(1), finishXY(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
text(demoAxes, startXY(1)-0.2, startXY(2)+0.5, 'start', 'HorizontalAlignment', 'center');
text(demoAxes, finishXY(1), finishXY(2)+0.5, 'finish', 'HorizontalAlignment', 'center');
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene
