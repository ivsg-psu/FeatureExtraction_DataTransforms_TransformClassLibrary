% script_test_fcn_Transform_transformLiDARToENU
% Exercises the function: fcn_Transform_transformLiDARToENU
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
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks

% TO-DO:
% (none)

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive(NumScans=5);

% The function has no calibration input: it always uses the calibration file
% in the Data folder. So the scans are made again here for that calibration,
% by going backwards from the known ENU points.
[front, rearLeft, rearRight] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
for ith_scan = 1:5
    M_LidarToENU = tform(fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(ith_scan,:), rearLeft(ith_scan,:), rearRight(ith_scan,:)));
    pointsLidar = (M_LidarToENU\[truth.PointsENU ones(size(truth.PointsENU,1),1)].').';
    sampleData.Lidar_Velodyne_Rear.PointCloud{ith_scan}(:,1:3) = pointsLidar(:,1:3);
end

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

%% DEMO case: move all scans from the LiDAR frame to ENU
figNum = 10001;
titleString = 'DEMO case: move all scans from the LiDAR frame to ENU';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

scansENU = fcn_Transform_transformLiDARToENU(sampleData);

% For automatic testing only: check the results
assert(isequal(size(scansENU),[5 1]));
for ith_scan = 1:5
    assert(max(abs(scansENU{ith_scan}(:,1:3)-truth.PointsENU),[],'all')<1e-9);
end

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

%% TEST case: the other columns (intensity, time) do not change
figNum = 20001;
titleString = 'TEST case: the other columns (intensity, time) do not change';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

assert(isequal(scansENU{2}(:,4:5),sampleData.Lidar_Velodyne_Rear.PointCloud{2}(:,4:5)));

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

%% BUG case: the name of the LiDAR field was misspelled
% The function looked for the field LiDAR_Velodyne_Rear, and the data has
% Lidar_Velodyne_Rear; every case above stopped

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
