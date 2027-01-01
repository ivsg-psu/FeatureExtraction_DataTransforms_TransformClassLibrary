% script_test_fcn_Transform_filterPointCloudInROI
% Exercises the function: fcn_Transform_filterPointCloudInROI
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added BUG cases for B013 to B018, where they concern this function

% TO-DO:
% (none)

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

%% DEMO case: keep only the points inside a box
figNum = 10001;
titleString = 'DEMO case: keep only the points inside a box';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

scans = {[0 0 0 10; 5 0 0 20; 0 -9 0 30; 0 0 3 40]}; % one scan: [x y z intensity]
ROI.X_lim = [-2 2]; % meters
ROI.Y_lim = [-4 4];
ROI.Z_lim = [-1 3];
filtered = fcn_Transform_filterPointCloudInROI(scans, ROI);

% For automatic testing only: check the results
assert(isequal(filtered{1},[0 0 0 10; 0 0 3 40])); % points on the edge stay

%% Check assertions for basic path operations and function testing
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%                              _   _
%      /\                     | | (_)
%     /  \   ___ ___  ___ _ __| |_ _  ___  _ __  ___
%    / /\ \ / __/ __|/ _ \ '__| __| |/ _ \| '_ \/ __|
%   / ____ \\__ \__ \  __/ |  | |_| | (_) | | | \__ \
%  /_/    \_\___/___/\___|_|   \__|_|\___/|_| |_|___/
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Assertions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST cases\n');

%% TEST case: a structure comes back as a structure; an empty scan stays empty
figNum = 20001;
titleString = 'TEST case: a structure comes back as a structure; an empty scan stays empty';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

lidar.PointCloud = {scans{1}; []};
lidar.Seq = [1;2];
filtered = fcn_Transform_filterPointCloudInROI(lidar, ROI);
assert(isequal(size(filtered.PointCloud{1}),[2 4]) && isempty(filtered.PointCloud{2}));
assert(isequal(filtered.Seq,[1;2]));

%% TEST case: limits that differ from scan to scan
figNum = 20002;
titleString = 'TEST case: limits that differ from scan to scan';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

ROI.X_lim = [-2 2; 4 6];
filtered = fcn_Transform_filterPointCloudInROI({scans{1}; scans{1}}, ROI);
assert(isequal(filtered{2},[5 0 0 20]));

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

% (none: the function has no fast mode)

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


%% BUG case: scans given as a row of cells stopped the function (B014)
figNum = 90001;
titleString = 'BUG case: scans given as a row of cells stopped the function (B014)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

rowBox = struct('X_lim',[-2 2],'Y_lim',[-4 4],'Z_lim',[-1 3]);
result = fcn_Transform_filterPointCloudInROI([scans scans], rowBox);
assert(isequal(size(result),[1 2]) && isequal(result{2},[0 0 0 10; 0 0 3 40]));

%% Fail conditions
if 1==0
    % Numbers instead of a cell array or a structure
    fcn_Transform_filterPointCloudInROI([1 2 3], ROI);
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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
