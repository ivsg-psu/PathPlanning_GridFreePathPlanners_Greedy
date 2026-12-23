% script_test_fcn_Greedy_greedyPlanner

% a basic test of the greedy planner algorithm implementation
%
% IVSG template: test script v1.2 (2026-12-12)

% REVISION HISTORY:
%
% As: script_test_fcn_algorithm_greedy_planner
% 
% 2025_07_08 - K. Hayes, kxh1031@psu.edu
% - Replaced fcn_general_calculation_euclidean_point_to_point_distance
%    with vector sum method 
%
% As: script_test_fcn_BoundedAStar_greedyPlanner
% 
% 2025_08_07 - K. Hayes
% - Copied script_test_fcn_algorithm_greedy_planner into new script file
%   % to follow library naming conventions
% 
% 2025_11_02 by Sean Brennan, sbrennan@psu.edu
% - Changed fcn_BoundedAStar_polytopesGenerateAllPtsTable 
%   % to fcn_Visibility_polytopesGenerateAllPtsTable
%   % WARNING: inputs/outputs to this changed slightly. Function needs to 
%   % be rechecked
% 
% 2025_11_14 by Sean Brennan, sbrennan@psu.edu
% - Changed fcn_Visibility_clearAndBlockedPointsGlobal 
%   % to fcn_VGraph_clearAndBlockedPointsGlobal
% - Changed fcn_Visibility_polytopesGenerateAllPtsTable 
%   % to fcn_VGraph_polytopesGenerateAllPtsTable
%
% As: script_test_fcn_Greedy_greedyPlanner
% 
% 2025_11_14 by Sean Brennan, sbrennan@psu.edu
% - Moved script into the Greedy repo
%
% 2025_11_17 by Sean Brennan, sbrennan@psu.edu
% - Moved script into the Greedy repo
%
% 2025_11_22 by Sean Brennan, sbrennan@psu.edu
% - Added non-convex test case
%
% 2026_12_23 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In TEST case 20001
%   % * Tells MapGen and VGraph that the obstacle is non-convex. MapGen
%   %   % stops with an error otherwise
%   % * Checks the route and its length
% - Added TEST cases 20002 to 20004: a small cost graph with a known
%   % answer, no route, and wrong inputs
% - "Make sure plot opened up" looks in the case's own figure, not in gcf:
%   % in hidden runs MATLAB can make another figure current
% - The speed comparison also times input checks turned off by environment
%   % variable

% TO-DO
% 2025_11_21 by Sean Brennan, sbrennan@psu.edu
% -  Add calls to fcn_MapGen_loadTestMap to create testing conditions



%% Set up the workspace
close all

%% Code demos start here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%   _____                              ____   __    _____          _
%  |  __ \                            / __ \ / _|  / ____|        | |
%  | |  | | ___ _ __ ___   ___  ___  | |  | | |_  | |     ___   __| | ___
%  | |  | |/ _ \ '_ ` _ \ / _ \/ __| | |  | |  _| | |    / _ \ / _` |/ _ \
%  | |__| |  __/ | | | | | (_) \__ \ | |__| | |   | |___| (_) | (_| |  __/
%  |_____/ \___|_| |_| |_|\___/|___/  \____/|_|    \_____\___/ \__,_|\___|
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Demos%20Of%20Code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 1

close all;
fprintf(1,'Figure: 1XXXXXX: DEMO cases\n');

%% DEMO case: plan path through field with greedy planner
figNum = 10001;
titleString = sprintf('DEMO case: plan path through field with greedy planner');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figHandle = figure(figNum); clf(figHandle);

% start and finish (x,y) coordinates
start_xy = [0.0, 0.5];
finish_xy = [1, 0.5];

% generate map
% generate Voronoi tiling from Halton points
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 ,30],[],[],-1);

% remove the edge polytope that extend past the high and low points    
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB( fullyTiledPolytopes, [0 0 1 1], (-1));

% shink the polytopes so that they are no longer tiled
% shink the polytopes so that they are no longer fully tiled
des_radius = 0.05; % desired average maximum radius
sigma_radius = 0.002; % desired standard deviation in maximum radii
min_rad = 0.0001; % minimum possible maximum radius for any obstacle
shrink_seed = 1111; % seed used for randomizing the shrinking process
des_cost = 0; % polytope traversal cost

rng(shrink_seed) % set the random number generator with the shrink seed    
polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes,des_radius,sigma_radius,min_rad, -1);
polytopes = fcn_MapGen_polytopesSetCosts(polytopes, des_cost, (-1));

% info needed for further work
% gather data on all the points
[pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes,start_xy,finish_xy,-1);

% Generate visibility graph
% finishes = [all_pts; start; finish];
% starts = [all_pts; start; finish];

% Fill in vGraph
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, [], -1);

% Plan path through field using OLD greedy planner
[cost_OLD, route_OLD] = fcn_Greedy_greedyPlanner_OLD(vGraph, pointsWithData, startPointData, finishPointData, (polytopes), (figNum*100));


% Fill in cGraph
cGraph_heuristic = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', (-1));
cGraph_movement  = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', (-1));
cGraph = cGraph_movement + cGraph_heuristic;

% Plan path through field using greedy planner. The call, exactly as you
% would type it:
%   cGraph         - the cost of each move, from the row's point to the
%                    column's point; Inf where there is no way through
%   pointsWithData - the points: every corner, then the start, then the
%                    finish
%   figNum         - the figure to plot into (omit it for no plot)
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (figNum));

sgtitle(figHandle, titleString, 'Interpreter','none');

% For automatic testing only: check the results
% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
assert(size(cost,1)==1);
assert(size(cost,2)==1);
assert(size(route,1)>=2);
assert(size(route,2)==2);

% Check variable values
assert(isequal(route(1,:), startPointData(1,1:2)));
assert(isequal(route(end,:), finishPointData(1,1:2)));

% Make sure plot opened up
assert(~isempty(findobj(figHandle,'Type','axes')));


%% Test cases start here. These are very simple, usually trivial
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  _______ ______  _____ _______ _____
% |__   __|  ____|/ ____|__   __/ ____|
%    | |  | |__  | (___    | | | (___
%    | |  |  __|  \___ \   | |  \___ \
%    | |  | |____ ____) |  | |  ____) |
%    |_|  |______|_____/   |_| |_____/
%
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=TESTS
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST mode cases\n');

%% TEST case: non-convex simple polytope
figNum = 20001;
titleString = sprintf('TEST case: non-convex simple polytope');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figHandle = figure(figNum); clf(figHandle);

clear polytopes
polytopes(1).vertices = [0 0; -1 -2; 4 -1; 3 2.5; -1.5 1; 0 0];
isNonconvex = 1; % MapGen stops with an error on a notch unless told it is meant
polytopes = fcn_MapGen_polytopesFillFieldsFromVertices(polytopes, isNonconvex);
startXY = [-0.5 -0.5];
finishXY = [6 -0.5];

% Make sure all have same cost
for ith_poly = 1:length(polytopes)
    polytopes(ith_poly).cost = 0.4;
end

% info needed for further work
% gather data on all the points
[pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes,startXY,finishXY,-1);

% Generate visibility graph
% finishes = [all_pts; start; finish];
% starts = [all_pts; start; finish];

% Fill in vGraph
isConcave = 1; % the obstacle has a notch
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, (isConcave), -1);

% NOTE: the old planner will hang with non-convex obstacles
if 1==0
    % Plan path through field using OLD greedy planner
    [cost_OLD, route_OLD] = fcn_Greedy_greedyPlanner_OLD(vGraph, pointsWithData, startPointData, finishPointData, (polytopes), (figNum*100));
end

% Fill in cGraph
cGraph_heuristic = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', (-1));
cGraph_movement  = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', (-1));
cGraph = cGraph_movement + cGraph_heuristic;

% Plan path through field using greedy planner
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (figNum));

sgtitle(figHandle, titleString, 'Interpreter','none');

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
assert(size(cost,1)==1);
assert(size(cost,2)==1);
assert(size(route,1)>=2);
assert(size(route,2)==2);

% Check variable values: into the notch, out by the lower corner, along
% the lower edge, and on to the finish
assert(isequal(route, [startXY; 0 0; -1 -2; 4 -1; finishXY]));
assert(abs(cost-(sqrt(0.5)+sqrt(5)+sqrt(26)+sqrt(4.25)))<1e-10);

% Make sure plot opened up
assert(~isempty(findobj(figHandle,'Type','axes')));

%% TEST case: a small cost graph with a known answer
figNum = 20002;
titleString = sprintf('TEST case: a small cost graph with a known answer');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); close(figNum);

% Two points between the start (point 3) and the finish (point 4). Point 2
% costs less to go to, so the planner goes there, although the route by
% point 1 is shorter
pointsWithData = [...
    1  0  1  1 1
    1  5  2  1 2
    0  0  3 -1 1
    2  0  4 -1 2];
cGraph = inf(4,4);
cGraph(3,1) = 10; % start to point 1
cGraph(3,2) = 2;  % start to point 2: the cheapest first move
cGraph(1,4) = 1;  % point 1 to finish
cGraph(2,4) = 1;  % point 2 to finish
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, ([]));

assert(isequal(route, [0 0; 1 5; 2 0]));
% The cost is the route's length, not the sum of its cGraph costs
assert(abs(cost-2*sqrt(26))<1e-10);

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% TEST case: no route gives empty outputs, with and without a plot
figNum = 20003;
titleString = sprintf('TEST case: no route gives empty outputs, with and without a plot');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figHandle = figure(figNum); clf(figHandle);

% Two points, the start and the finish, with every move blocked
pointsWithData = [...
    1  0  1  1 1
    1  5  2  1 2
    0  0  3 -1 1
    2  0  4 -1 2];
cGraph = inf(4,4);
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (-1));
assert(isempty(cost));
assert(isempty(route));

% Plotting it is not an error either (it was before 2026_12_23)
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (figNum));
assert(isempty(cost));
assert(isempty(route));

% Make sure plot opened up
assert(~isempty(findobj(figHandle,'Type','axes')));

%% TEST case: wrong inputs are errors, each with its own ID
figNum = 20004;
titleString = sprintf('TEST case: wrong inputs are errors, each with its own ID');
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);
figure(figNum); close(figNum);

% Input checks are on only if the environment says so: turn them on here,
% and put the user's settings back afterward
old_check_inputs = getenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS");
old_do_debug     = getenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG");
setenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS","1");
setenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG","0");
pointsWithData = [...
    1  0  1  1 1
    1  5  2  1 2
    0  0  3 -1 1
    2  0  4 -1 2];
goodCosts = ones(4,4);
badCases = {
    goodCosts,       pointsWithData(:,1:4), 'Greedy:greedyPlanner:badPointsWithData'; % four columns
    goodCosts,       'abc',                 'Greedy:greedyPlanner:badPointsWithData'; % not numbers
    1,               pointsWithData(1,:),   'Greedy:greedyPlanner:badPointsWithData'; % no row for the finish
    goodCosts,       nan(4,5),              'Greedy:greedyPlanner:badPointsWithData'; % NaN
    ones(4,3),       pointsWithData,        'Greedy:greedyPlanner:badCGraph';         % not square
    ones(3,3),       pointsWithData,        'Greedy:greedyPlanner:badCGraph';         % not one row per point
    nan(4,4),        pointsWithData,        'Greedy:greedyPlanner:badCGraph'};        % NaN
errorIDs = cell(size(badCases,1),1);
for ith_case = 1:size(badCases,1)
    try
        fcn_Greedy_greedyPlanner(badCases{ith_case,1}, badCases{ith_case,2});
        errorIDs{ith_case} = 'no error';
    catch ME
        errorIDs{ith_case} = ME.identifier;
    end
end
setenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS",old_check_inputs);
setenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG",old_do_debug);
assert(isequal(errorIDs, badCases(:,3)));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));


%% Fast Mode Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ______        _     __  __           _        _______        _
% |  ____|      | |   |  \/  |         | |      |__   __|      | |
% | |__ __ _ ___| |_  | \  / | ___   __| | ___     | | ___  ___| |_ ___
% |  __/ _` / __| __| | |\/| |/ _ \ / _` |/ _ \    | |/ _ \/ __| __/ __|
% | | | (_| \__ \ |_  | |  | | (_) | (_| |  __/    | |  __/\__ \ |_\__ \
% |_|  \__,_|___/\__| |_|  |_|\___/ \__,_|\___|    |_|\___||___/\__|___/
%
%
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Fast%20Mode%20Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 8

close all;
fprintf(1,'Figure: 8XXXXXX: FAST mode cases\n');

%% Basic example - NO FIGURE
figNum = 80001;
fprintf(1,'Figure: %.0f: FAST mode, empty figNum\n',figNum);
figure(figNum); close(figNum);

% start and finish (x,y) coordinates
start_xy = [0.0, 0.5];
finish_xy = [1, 0.5];

% generate map
% generate Voronoi tiling from Halton points
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 ,30],[],[],-1);

% remove the edge polytope that extend past the high and low points    
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB( fullyTiledPolytopes, [0 0 1 1], (-1));

% shink the polytopes so that they are no longer tiled
% shink the polytopes so that they are no longer fully tiled
des_radius = 0.05; % desired average maximum radius
sigma_radius = 0.002; % desired standard deviation in maximum radii
min_rad = 0.0001; % minimum possible maximum radius for any obstacle
shrink_seed = 1111; % seed used for randomizing the shrinking process
des_cost = 0; % polytope traversal cost

rng(shrink_seed) % set the random number generator with the shrink seed    
polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes,des_radius,sigma_radius,min_rad, -1);
polytopes = fcn_MapGen_polytopesSetCosts(polytopes, des_cost, (-1));

% info needed for further work
% gather data on all the points
[pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes,start_xy,finish_xy,-1);

% Generate visibility graph
% finishes = [all_pts; start; finish];
% starts = [all_pts; start; finish];

% Fill in vGraph
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, [], -1);

% Fill in cGraph
cGraph_heuristic = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', (-1));
cGraph_movement  = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', (-1));
cGraph = cGraph_movement + cGraph_heuristic;

% Plan path through field using greedy planner
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, ([]));

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
assert(size(cost,1)==1); 
assert(size(cost,2)==1); 
assert(size(route,1)>=2); 
assert(size(route,2)==2); 

% Check variable values
assert(isequal(route(1,:), startPointData(1,1:2)));
assert(isequal(route(end,:), finishPointData(1,1:2)));


% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));


%% Basic fast mode - NO FIGURE, FAST MODE
figNum = 80002;
fprintf(1,'Figure: %.0f: FAST mode, figNum=-1\n',figNum);
figure(figNum); close(figNum);

% start and finish (x,y) coordinates
start_xy = [0.0, 0.5];
finish_xy = [1, 0.5];

% generate map
% generate Voronoi tiling from Halton points
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 ,30],[],[],-1);

% remove the edge polytope that extend past the high and low points    
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB( fullyTiledPolytopes, [0 0 1 1], (-1));

% shink the polytopes so that they are no longer tiled
% shink the polytopes so that they are no longer fully tiled
des_radius = 0.05; % desired average maximum radius
sigma_radius = 0.002; % desired standard deviation in maximum radii
min_rad = 0.0001; % minimum possible maximum radius for any obstacle
shrink_seed = 1111; % seed used for randomizing the shrinking process
des_cost = 0; % polytope traversal cost

rng(shrink_seed) % set the random number generator with the shrink seed    
polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes,des_radius,sigma_radius,min_rad, -1);
polytopes = fcn_MapGen_polytopesSetCosts(polytopes, des_cost, (-1));

% info needed for further work
% gather data on all the points
[pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes,start_xy,finish_xy,-1);

% Generate visibility graph
% finishes = [all_pts; start; finish];
% starts = [all_pts; start; finish];

% Fill in vGraph
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, [], -1);

% Fill in cGraph
cGraph_heuristic = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', (-1));
cGraph_movement  = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', (-1));
cGraph = cGraph_movement + cGraph_heuristic;

% Plan path through field using greedy planner
[cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (-1));

% Check variable types
assert(isnumeric(cost));
assert(isnumeric(route));

% Check variable sizes
assert(size(cost,1)==1); 
assert(size(cost,2)==1); 
assert(size(route,1)>=2); 
assert(size(route,2)==2); 

% Check variable values
assert(isequal(route(1,:), startPointData(1,1:2)));
assert(isequal(route(end,:), finishPointData(1,1:2)));

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));


%% Compare speeds of pre-calculation versus post-calculation versus a fast variant
figNum = 80003;
fprintf(1,'Figure: %.0f: FAST mode comparisons\n',figNum);
figure(figNum);
close(figNum);

% start and finish (x,y) coordinates
start_xy = [0.0, 0.5];
finish_xy = [1, 0.5];

% generate map
% generate Voronoi tiling from Halton points
fullyTiledPolytopes = fcn_MapGen_generatePolysFromSeedGeneratorNames('haltonset', [1 ,30],[],[],-1);

% remove the edge polytope that extend past the high and low points    
trimmedPolytopes = fcn_MapGen_polytopesDeleteByAABB( fullyTiledPolytopes, [0 0 1 1], (-1));

% shink the polytopes so that they are no longer tiled
% shink the polytopes so that they are no longer fully tiled
des_radius = 0.05; % desired average maximum radius
sigma_radius = 0.002; % desired standard deviation in maximum radii
min_rad = 0.0001; % minimum possible maximum radius for any obstacle
shrink_seed = 1111; % seed used for randomizing the shrinking process
des_cost = 0; % polytope traversal cost

rng(shrink_seed) % set the random number generator with the shrink seed    
polytopes = fcn_MapGen_polytopesShrinkToRadius(trimmedPolytopes,des_radius,sigma_radius,min_rad, -1);
polytopes = fcn_MapGen_polytopesSetCosts(polytopes, des_cost, (-1));

% info needed for further work
% gather data on all the points
[pointsWithData, startPointData, finishPointData] = fcn_VGraph_polytopesGenerateAllPtsTable(polytopes,start_xy,finish_xy,-1);

% Generate visibility graph
% finishes = [all_pts; start; finish];
% starts = [all_pts; start; finish];

% Fill in vGraph
vGraph = fcn_VGraph_clearAndBlockedPointsGlobal(polytopes, pointsWithData, pointsWithData, [], -1);

% Fill in cGraph
cGraph_heuristic = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'distance from finish', (-1));
cGraph_movement  = fcn_VGraph_costCalculate(vGraph, pointsWithData, 'movement distance', (-1));
cGraph = cGraph_movement + cGraph_heuristic;


Niterations = 10;

% Do calculation without pre-calculation
tic;
for ith_test = 1:Niterations
    % Call the function
    [cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, ([]));
end
slow_method = toc;

% Do calculation with pre-calculation, FAST_MODE on
tic;
for ith_test = 1:Niterations
    % Call the function
    [cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, (-1));
end
fast_method = toc;

% Do calculation with input checks turned off by environment variable. The
% user's settings are put back afterward, even if a call errors
old_check_inputs = getenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS");
old_do_debug     = getenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG");
setenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS","0");
setenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG","0");
try
    tic;
    for ith_test = 1:Niterations
        % Call the function
        [cost, route] = fcn_Greedy_greedyPlanner(cGraph, pointsWithData, ([]));
    end
    env_method = toc;
catch ME
    setenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS",old_check_inputs);
    setenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG",old_do_debug);
    rethrow(ME);
end
setenv("MATLABFLAG_GREEDY_FLAG_CHECK_INPUTS",old_check_inputs);
setenv("MATLABFLAG_GREEDY_FLAG_DO_DEBUG",old_do_debug);

% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

% Plot results as bar chart
figure(373737);
clf;
hold on;

barLabels = {'Normal mode','Checks off (environment variable)','Fast mode (figNum=-1)'};
X = categorical(barLabels);
X = reordercats(X,barLabels); % Forces bars to appear in this exact order, not alphabetized
Y = [slow_method env_method fast_method]*1000/Niterations;
bar(X,Y)
ylabel('Execution time (Milliseconds)')


% Make sure plot did NOT open up
figHandles = get(groot, 'Children');
assert(~any(figHandles==figNum));

%% BUG cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ____  _    _  _____
% |  _ \| |  | |/ ____|
% | |_) | |  | | |  __    ___ __ _ ___  ___  ___
% |  _ <| |  | | | |_ |  / __/ _` / __|/ _ \/ __|
% | |_) | |__| | |__| | | (_| (_| \__ \  __/\__ \
% |____/ \____/ \_____|  \___\__,_|___/\___||___/
%
% See: http://patorjk.com/software/taag/#p=display&v=0&f=Big&t=BUG%20cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% All bug case figures start with the number 9

% close all;

%% BUG

%% Fail conditions
if 1==0

end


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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§