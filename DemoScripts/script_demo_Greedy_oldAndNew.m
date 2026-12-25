%% script_demo_Greedy_oldAndNew
% Demo: the planner as it was before it was rewritten in November 2025
% (fcn_Greedy_greedyPlanner_OLD) beside the planner as it is now
% (fcn_Greedy_greedyPlanner), on three maps.
%
% How to run: first run script_demo_Greedy from the repo root (it installs
% the libraries and puts this repo's folders on the path), then either
% choose this demo from its menu, or type:
%       script_demo_Greedy_oldAndNew
% To open it at a chosen panel (as its explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Greedy_oldAndNew
%
% The three maps are fixed on purpose: on some other maps the old planner
% stops with an error or never finishes (Documents/
% Documentation_Greedy_PlannerComparison.md). If you change the maps and
% MATLAB hangs, press Ctrl+C.
%
% It shows its work as panels in one figure, played by
% fcn_Greedy_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Explained in: Documents/Documentation_Greedy_DemoExplanation_oldAndNew.md
%
% This script was written on 2026_12_23 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.1 (2026-12-22)

% REVISION HISTORY:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script. The comparison was in script_demo_Greedy
%   % before the demos moved to DemoScripts

% TO-DO:
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 4; % how long each step shows while playing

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
goalText = sprintf('%s: compare the old and the new planner', demoLabel);
if exist('demoStartPanel','var')
    startPanel = demoStartPanel;
    clear demoStartPanel
else
    startPanel = 1;
end

%% The work: every result the panels show, computed first
% Three maps, each made from 30 points of a Halton set (as in
% script_demo_Greedy_manyObstacles)
firstSeeds = [40 80 160];
startXY  = [0 0.5];
finishXY = [1 0.5];
oldRandomState = rng; % the obstacles' sizes are random: the same ones every run
clear mapResults
for ith_map = 1:length(firstSeeds)
    % The map
    seedRange = firstSeeds(ith_map) + [0 29];
    fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', seedRange, [], [], -1);
    trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB(fullyTiledPolytopes, [0 0 1 1], (-1));
    rng(1111);
    polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes, 0.05, 0.002, 0.0001, -1);

    % The points, which of them see each other, and what each move costs
    [pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes, startXY, finishXY, -1);
    isConcave = [];
    vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, (isConcave), (-1));
    costOfMoving = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('movement distance'), (-1));
    costToFinish = fcn_VGraph_costCalculate(vGraph, pointsWithData, ('distance from finish'), (-1));

    % The two functions this demo shows. The old one takes the visibility
    % graph; the new one takes a cost graph
    [~, routeOld] = fcn_Greedy_greedyPlanner_OLD(vGraph, pointsWithData, startPointData, finishPointData, (polytopes), (-1));
    cGraph = costOfMoving + costToFinish;
    [costNew, routeNew] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (-1));

    % The old route has five columns; its length, from x and y, is measured
    % the same way as the new one's
    routeOld = routeOld(:,1:2);
    costOld = sum(sqrt(sum(diff(routeOld,1,1).^2,2)));

    % The shortest route there is, from MATLAB's own shortestpath
    edgeWeights = costOfMoving;
    edgeWeights(isinf(edgeWeights)) = 0; % digraph reads 0 as "no edge"
    [~, shortestLength] = shortestpath(digraph(edgeWeights), size(pointsWithData,1)-1, size(pointsWithData,1));

    mapResults(ith_map).Polytopes = polytopes; %#ok<SAGROW>
    mapResults(ith_map).RouteOld = routeOld; %#ok<SAGROW>
    mapResults(ith_map).RouteNew = routeNew; %#ok<SAGROW>
    mapResults(ith_map).CostOld = costOld; %#ok<SAGROW>
    mapResults(ith_map).CostNew = costNew; %#ok<SAGROW>
    mapResults(ith_map).ShortestLength = shortestLength; %#ok<SAGROW>
end
rng(oldRandomState); % leave MATLAB's random numbers as they were

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, mapResults, stage, stepIndex);
closingLine = ['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.'];
panels = [ ...
    fcn_INTERNAL_makePanel({'Panel 1 (goal): see how the planner changed when it was rewritten in November 2025'}, ...
    1, 2, drawStage(1)); ...
    fcn_INTERNAL_makePanel({'Panel 2: both planners on three maps, one map per step'}, ...
    length(firstSeeds), secondsPerStep, drawStage(2)); ...
    fcn_INTERNAL_makePanel({'Panel 3 (summary): the routes differ, and neither planner always finds the shorter one.'; ...
    'Notice: the old planner can hang on an obstacle with a notch, so it is not run there. The new one finishes.'; ...
    closingLine}, 1, 2, drawStage(3))];

%% Play the panels
fcn_Greedy_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Greedy_oldAndNew', StartPanel=startPanel);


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
function stepLines = fcn_INTERNAL_drawScene(demoAxes, mapResults, stage, stepIndex)
% Draws one stage (1 the first map, 2 both routes on one map per step, 3
% the length of every route as bars).
stepLines = {};
oldColor = [0.9 0.5 0];
newColor = [0.8 0 0.6];
if 3 == stage
    percentLonger = 100*([[mapResults.CostOld]' [mapResults.CostNew]']./[mapResults.ShortestLength]' - 1);
    bars = bar(demoAxes, percentLonger);
    set(bars(1), 'FaceColor', oldColor, 'DisplayName', 'Old planner');
    set(bars(2), 'FaceColor', newColor, 'DisplayName', 'New planner');
    for ith_planner = 1:2
        text(demoAxes, bars(ith_planner).XEndPoints, bars(ith_planner).YEndPoints + 0.6, ...
            compose('%.1f%%', percentLonger(:,ith_planner)), 'HorizontalAlignment', 'center');
    end
    grid(demoAxes, 'on');
    xlim(demoAxes, [0.4 length(mapResults)+0.6]);
    ylim(demoAxes, [0 1.15*max(percentLonger(:))]);
    set(demoAxes, 'XTick', 1:length(mapResults), 'XTickLabel', compose('Map %d', 1:length(mapResults)));
    ylabel(demoAxes, 'Longer than the shortest route [%]');
    legend(demoAxes);
    return;
end

thisMap = mapResults(stepIndex);
grid(demoAxes, 'on');
axis(demoAxes, 'equal');
xlim(demoAxes, [-0.08 1.08]);
ylim(demoAxes, [-0.02 1.02]);
xlabel(demoAxes, 'x [m]');
ylabel(demoAxes, 'y [m]');
for ith_poly = 1:length(thisMap.Polytopes)
    obstaclePatch = patch(demoAxes, thisMap.Polytopes(ith_poly).xv, thisMap.Polytopes(ith_poly).yv, [0.6 0.7 0.9], ...
        'FaceAlpha', 0.5, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1, 'DisplayName', 'Obstacles');
    if ith_poly > 1
        set(obstaclePatch, 'HandleVisibility', 'off'); % one legend entry for all obstacles
    end
end
if 2 == stage
    plot(demoAxes, thisMap.RouteOld(:,1), thisMap.RouteOld(:,2), '-', 'Color', oldColor, 'LineWidth', 6, ...
        'DisplayName', sprintf('Old planner, %.3f m', thisMap.CostOld));
    plot(demoAxes, thisMap.RouteNew(:,1), thisMap.RouteNew(:,2), '-', 'Color', newColor, 'LineWidth', 2.5, ...
        'DisplayName', sprintf('New planner, %.3f m', thisMap.CostNew));
    if abs(thisMap.CostNew-thisMap.CostOld) < 1e-6
        comparison = 'both routes are equally long';
    elseif thisMap.CostNew < thisMap.CostOld
        comparison = 'the new planner''s route is shorter';
    else
        comparison = 'the old planner''s route is shorter';
    end
    stepLines = {sprintf('Map %.0f: %s. The shortest possible is %.3f m', ...
        stepIndex, comparison, thisMap.ShortestLength)};
end

% The start (green) and the finish (red), each with its name
plot(demoAxes, 0, 0.5, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
plot(demoAxes, 1, 0.5, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0 0], 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
text(demoAxes, 0, 0.55, 'start', 'HorizontalAlignment', 'center');
text(demoAxes, 1, 0.55, 'finish', 'HorizontalAlignment', 'center');
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene
