% script_test_fcn_Transform_fillSampleDrive
% Exercises the function: fcn_Transform_fillSampleDrive
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks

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

%% DEMO case: make a drive and plot it
figNum = 10001;
titleString = 'DEMO case: make a drive and plot it';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

[sampleData, truth] = fcn_Transform_fillSampleDrive(FigNum=figNum);

% For automatic testing only: check the results
assert(isequal(size(truth.VehiclePose),[20 6]));
assert(length(sampleData.Lidar_Velodyne_Rear.PointCloud)==20);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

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

%% TEST case: the antennas keep their distances, as on a real van
figNum = 20001;
titleString = 'TEST case: the antennas keep their distances, as on a real van';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

front     = [sampleData.GPS_SparkFun_Front.xEast sampleData.GPS_SparkFun_Front.yNorth sampleData.GPS_SparkFun_Front.zUp];
rearLeft  = [sampleData.GPS_SparkFun_LeftRear.xEast sampleData.GPS_SparkFun_LeftRear.yNorth sampleData.GPS_SparkFun_LeftRear.zUp];
rearRight = [sampleData.GPS_SparkFun_RightRear.xEast sampleData.GPS_SparkFun_RightRear.yNorth sampleData.GPS_SparkFun_RightRear.zUp];
assert(max(abs(vecnorm(rearLeft-rearRight,2,2)-1.5))<1e-9);
assert(max(abs(vecnorm(front-rearRight,2,2)-norm([2.8 0.75 0])))<1e-9);

%% TEST case: the vehicle moves the way it points
figNum = 20002;
titleString = 'TEST case: the vehicle moves the way it points';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

steps = diff(truth.VehiclePose(:,1:2));
travelDirection = atan2(steps(:,2),steps(:,1));
middleYaw = (truth.VehiclePose(1:end-1,6)+truth.VehiclePose(2:end,6))/2;
assert(max(abs(travelDirection-middleYaw))<1e-9);

%% TEST case: number of scans, and names as in raw data
figNum = 20003;
titleString = 'TEST case: number of scans, and names as in raw data';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

sampleData = fcn_Transform_fillSampleDrive(NumScans=5, UnitSuffix='_GGA');
assert(length(sampleData.GPS_SparkFun_Front_GGA.xEast)==5);
assert(~isfield(sampleData,'GPS_SparkFun_Front'));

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
fcn_Transform_fillSampleDrive(FigNum=-1);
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

% (none)

%% Fail conditions
if 1==0
    % One scan is not a drive
    fcn_Transform_fillSampleDrive(NumScans=1);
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
