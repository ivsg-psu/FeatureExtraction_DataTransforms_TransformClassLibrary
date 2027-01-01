% script_test_fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
% Exercises the function: fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_LiDARVelodyneToENU
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added a fast mode case: FigNum = -1 makes no figure
% - Added BUG cases for B013 to B018, where they concern this function

% TO-DO:
% (none)

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
scans = sampleData.Lidar_Velodyne_Rear.PointCloud;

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

%% DEMO case: move the points of the first scan from the LiDAR frame to ENU
figNum = 10001;
titleString = 'DEMO case: move the points of the first scan from the LiDAR frame to ENU';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

M_LidarToENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), truth.M_transform_LiDARVelodyne_to_RearRightGPS);
pointsENU = transform(M_LidarToENU, scans{1}(:,1:3));

% For automatic testing only: check the results
assert(max(abs(pointsENU-truth.PointsENU),[],'all')<1e-9);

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

%% TEST case: every scan sees the same fixed points
figNum = 20001;
titleString = 'TEST case: every scan sees the same fixed points';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_scan = 1:length(scans)
    M_LidarToENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(ith_scan,:), rearLeft(ith_scan,:), rearRight(ith_scan,:), truth.M_transform_LiDARVelodyne_to_RearRightGPS);
    pointsENU = transform(M_LidarToENU, scans{ith_scan}(:,1:3));
    assert(max(abs(pointsENU-truth.PointsENU),[],'all')<1e-9);
end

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

%% FAST mode: FigNum = -1 makes no figure
figNum = 80001;
titleString = 'FAST mode: FigNum = -1 makes no figure';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

numFiguresBefore = length(findall(groot,'Type','figure'));
calibrationLidar = truth.M_transform_LiDARVelodyne_to_RearRightGPS;
M_plain = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), calibrationLidar);
M_fast  = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), calibrationLidar, [], -1);
assert(isequal(tform(M_fast),tform(M_plain)));
assert(length(findall(groot,'Type','figure'))==numFiguresBefore);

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

%% BUG case: the function stopped with the default calibration
figNum = 90001;
titleString = 'BUG case: the function stopped with the default calibration';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% With the default calibration, the function always stopped. The file is
% found from any folder: the check runs from the temporary folder.
calibration = load(fullfile(fileparts(fileparts(which('fcn_Transform_fillSampleDrive'))),'Data','Config','M_transform_LiDARVelodyne_to_RearRightGPS_2025_03_27.mat'));
oldFolder = cd(tempdir); % for automatic testing only
M_default = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:));
cd(oldFolder);           % for automatic testing only
M_given = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), calibration.M_transform_LiDARVelodyne_to_RearRightGPS);
assert(isequal(tform(M_default),tform(M_given)));

%% BUG case: the figure number was read from the wrong input, and the plot stopped
figNum = 90002;
titleString = 'BUG case: the figure number was read from the wrong input, and the plot stopped';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), [], [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% BUG case: a second plot in the same figure drew over the first (B017)
figNum = 90003;
titleString = 'BUG case: a second plot in the same figure drew over the first (B017)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_call = 1:2
    printedText = evalc('fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), [], [], figNum);');
end
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(length(findall(figHandle,'Type','quiver'))==3);
assert(isempty(printedText));

%% Fail conditions
if 1==0
    % (none written)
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
