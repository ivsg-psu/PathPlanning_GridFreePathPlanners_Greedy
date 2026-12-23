%% script_demo_Greedy_manyObstacles
% Demo: plan a route through a field of many obstacles, made by the MapGen
% library, with fcn_Greedy_greedyPlanner.
%
% How to run: first run script_demo_Greedy from the repo root (it installs
% the libraries and puts this repo's folders on the path), then either
% choose this demo from its menu, or type:
%       script_demo_Greedy_manyObstacles
% To open it at a chosen panel (as its explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 4; script_demo_Greedy_manyObstacles
%
% It shows its work as panels in one figure, played by
% fcn_Greedy_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It ends when the reader presses Close (or q, or Escape) or closes
% the figure.
%
% Explained in: Documents/Documentation_Greedy_DemoExplanation_manyObstacles.md
%
% This script was written on 2026_12_23 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.1 (2026-12-22)

% REVISION HISTORY:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script, from the example that was in
%   % script_demo_Greedy

% TO-DO:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2; % how long each step shows while playing
seedRange = [80 109]; % which points of the Halton set make the map: try others

%% Check that this repo is set up
% Demo scripts use the repo's functions, so the path must be set first.
if ~exist('fcn_Greedy_greedyPlanner','file') || ~exist('fcn_Greedy_demoPanels','file') || ...
        ~exist('fcn_VGraph_costCalculate','file') || ~exist('fcn_MapGen_generatePolysFromSeedGeneratorNames','file')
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
goalText = sprintf('%s: plan a route through many obstacles', demoLabel);
if exist('demoStartPanel','var')
    startPanel = demoStartPanel;
    clear demoStartPanel
else
    startPanel = 1;
end

%% The work: every result the panels show, computed first
% The map: tiles made around the points of a Halton set, without those at
% the edge, each shrunk so that there is room to pass between them
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', seedRange, [], [], -1);
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB(fullyTiledPolytopes, [0 0 1 1], (-1));
desiredRadius = 0.05;   % average size of an obstacle: its largest radius, in meters
sigmaRadius   = 0.002;  % how much that size varies, in meters
minRadius     = 0.0001; % no obstacle is smaller than this, in meters
oldRandomState = rng(1111); % the sizes are random: the same ones every run
polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes, desiredRadius, sigmaRadius, minRadius, -1);
rng(oldRandomState); % leave MATLAB's random numbers as they were
startXY  = [0 0.5];
finishXY = [1 0.5];

% The points, which of them see each other, and what each move costs
pointsWithData = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);
isConcave = [];
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, (isConcave), (-1));
costOfMoving = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('movement distance'), (-1));
costToFinish = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('distance from finish'), (-1));
cGraph = costOfMoving + costToFinish;

% The function this demo shows
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData);
numMoves = size(route,1)-1;

% What the drawing function needs, in one structure
sceneData.Polytopes = polytopes;
sceneData.PointsWithData = pointsWithData;
sceneData.VGraph = vGraph;
sceneData.Route = route;
sceneData.Cost = cost;

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
closingLine = ['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.'];
numPairs = nnz(triu(vGraph,1));
panels = [ ...
    fcn_INTERNAL_makePanel({'Panel 1 (goal): cross a field of obstacles from left to right'}, ...
    1, secondsPerStep, drawStage(1)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): the MapGen library made %.0f obstacles, with %.0f corners in all', ...
    length(polytopes), size(pointsWithData,1)-2)}, 1, secondsPerStep, drawStage(2)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 3: %.0f pairs of points can see each other: too many to compare every route by hand', numPairs)}, ...
    1, secondsPerStep, drawStage(3)); ...
    fcn_INTERNAL_makePanel({'Panel 4: the greedy planner looks only at the moves in front of it, one choice at a time'}, ...
    numMoves, secondsPerStep, drawStage(4)); ...
    fcn_INTERNAL_makePanel({sprintf('Panel 5 (summary): %.0f choices give a route %.3f m long; the straight line is %.3f m.', ...
    numMoves, cost, norm(finishXY-startXY)); ...
    'Notice: the route turns only at corners, and bends only a little away from the straight line.'; ...
    closingLine}, 1, secondsPerStep, drawStage(5))];

%% Play the panels
fcn_Greedy_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Greedy_manyObstacles', StartPanel=startPanel);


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
% route, one move per step, 5 the whole route).
stepLines = {};
pointsWithData = sceneData.PointsWithData;
route = sceneData.Route;
grid(demoAxes, 'on');
axis(demoAxes, 'equal');
xlim(demoAxes, [-0.08 1.08]);
ylim(demoAxes, [-0.02 1.02]);
xlabel(demoAxes, 'x [m]');
ylabel(demoAxes, 'y [m]');

for ith_poly = 1:length(sceneData.Polytopes)
    obstaclePatch = patch(demoAxes, sceneData.Polytopes(ith_poly).xv, sceneData.Polytopes(ith_poly).yv, [0.6 0.7 0.9], ...
        'FaceAlpha', 0.5, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1, 'DisplayName', 'Obstacles');
    if ith_poly > 1
        set(obstaclePatch, 'HandleVisibility', 'off'); % one legend entry for all obstacles
    end
end
if 2 == stage
    plot(demoAxes, pointsWithData(1:end-2,1), pointsWithData(1:end-2,2), 'k.', 'MarkerSize', 10, ...
        'DisplayName', 'Corners the route may use');
end
if 3 == stage
    fcn_INTERNAL_drawEdges(demoAxes, sceneData.VGraph, pointsWithData, '-', 'Color', [0.78 0.92 0.78], 'LineWidth', 0.25, ...
        'DisplayName', 'Pairs of points that see each other');
end
if 4 == stage
    [~, currentID] = ismember(route(stepIndex,:), pointsWithData(:,1:2), 'rows');
    isMove = false(size(sceneData.VGraph));
    isMove(currentID,:) = sceneData.VGraph(currentID,:)==1;
    isMove = isMove | isMove';
    fcn_INTERNAL_drawEdges(demoAxes, isMove, pointsWithData, '-', 'Color', [0.45 0.6 0.95], 'LineWidth', 0.75, ...
        'DisplayName', 'Moves in sight');
    plot(demoAxes, route(1:stepIndex+1,1), route(1:stepIndex+1,2), '.-', 'Color', [0.8 0 0.6], 'LineWidth', 3, ...
        'MarkerSize', 16, 'DisplayName', 'The route so far');
    if stepIndex == size(route,1)-1
        stepLines = {sprintf('Choice %.0f: the finish is in sight, so the planner goes straight to it', stepIndex)};
    else
        stepLines = {sprintf('Choice %.0f: %.0f moves in sight; it takes the one that costs least', stepIndex, ...
            nnz(sceneData.VGraph(currentID,:))-double(1==sceneData.VGraph(currentID,currentID)))};
    end
end
if 5 == stage
    plot(demoAxes, route([1 end],1), route([1 end],2), 'k:', 'LineWidth', 1.5, 'DisplayName', 'Straight line');
    plot(demoAxes, route(:,1), route(:,2), '.-', 'Color', [0.8 0 0.6], 'LineWidth', 3, 'MarkerSize', 16, ...
        'DisplayName', sprintf('The greedy route, %.3f m', sceneData.Cost));
end

% The start (green) and the finish (red), each with its name
plot(demoAxes, pointsWithData(end-1,1), pointsWithData(end-1,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(demoAxes, pointsWithData(end,1), pointsWithData(end,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
text(demoAxes, pointsWithData(end-1,1), pointsWithData(end-1,2)+0.05, 'start', 'HorizontalAlignment', 'center');
text(demoAxes, pointsWithData(end,1), pointsWithData(end,2)+0.05, 'finish', 'HorizontalAlignment', 'center');
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene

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
