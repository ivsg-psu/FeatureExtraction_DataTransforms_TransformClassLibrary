% script_test_fcn_Transform_transformVehicleToENU
% Exercises the function: fcn_Transform_transformVehicleToENU
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2023_06_29 by Aneesh Batchu
% - wrote the code originally
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - rewrote the code
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Was script_test_fcn_Transform_findVehiclePoseinENU, which repeated the
%   % test of fcn_Transform_estimateVehiclePoseinENU line for line. Now it
%   % tests fcn_Transform_transformVehicleToENU, which had no test
% - Uses the made-up sample drive, so DataClean and raw data are not needed
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added BUG cases for B013 to B018, where they concern this function

% TO-DO:
% (none)

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;
lidarVehicle = fcn_Transform_transformLiDARToVehicle(sampleData.Lidar_Velodyne_Rear, antennaOffset, M_GPSToVehicle, truth.M_transform_LiDARVelodyne_to_RearRightGPS);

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

%% DEMO case: move scans from the vehicle frame to ENU
figNum = 10001;
titleString = 'DEMO case: move scans from the vehicle frame to ENU';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% lidarVehicle: structure with the scans in lidarVehicle.PointCloud
% front, rearLeft, rearRight: ENU positions of the antennas at each scan
[lidarENU, vehiclePose] = fcn_Transform_transformVehicleToENU(lidarVehicle, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);

% For automatic testing only: check the results
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-9);
for ith_scan = 1:length(lidarENU.PointCloud)
    % Fixed points stay fixed in ENU, while the vehicle moves 19 m
    assert(max(abs(lidarENU.PointCloud{ith_scan}(:,1:3)-truth.PointsENU),[],'all')<1e-9);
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

%% TEST case: an empty scan and a missing GPS position give empty scans
figNum = 20001;
titleString = 'TEST case: an empty scan and a missing GPS position give empty scans';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

lidarVehicle.PointCloud{2} = [];
front(3,:) = NaN;
lidarENU = fcn_Transform_transformVehicleToENU(lidarVehicle, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(find(cellfun(@isempty,lidarENU.PointCloud)),[2;3]));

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

columnScans = fcn_Transform_transformVehicleToENU(lidarVehicle.PointCloud, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
rowScans = fcn_Transform_transformVehicleToENU(lidarVehicle.PointCloud.', front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(size(rowScans),[1 20]) && isequal(rowScans(:),columnScans));

%% BUG case: a wrong type of input gave an unclear error (B015)
figNum = 90002;
titleString = 'BUG case: a wrong type of input gave an unclear error (B015)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

errorID = '';
try
    fcn_Transform_transformVehicleToENU(5, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
catch ME
    errorID = ME.identifier;
end
assert(strcmp(errorID,'fcn_Transform_transformVehicleToENU:badScans'));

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
