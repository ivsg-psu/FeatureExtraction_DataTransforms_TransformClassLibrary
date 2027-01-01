% script_test_fcn_Transform_makePointCloudMap
% Exercises the function: fcn_Transform_makePointCloudMap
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

[sampleData, truth] = fcn_Transform_fillSampleDrive(UnitSuffix='_GGA');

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

%% DEMO case: one map from a drive, with a plot
figNum = 10001;
titleString = 'DEMO case: one map from a drive, with a plot';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% sampleData: one merged drive, with three GPS units and the LiDAR
% truth: here, only its calibration of the made-up van is used
[maps, vehiclePose] = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FigNum=figNum);

% For automatic testing only: check the results
assert(isequal(size(maps),[1 1]) && isequal(size(maps{1},2),5));
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(~isempty(findobj(figHandle,'Type','axes')));

% The poses are right. 1 mm: times near 1.7e9 s are stored to about 0.2
% microseconds, and the van drives 10 m/s
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-3);

% Every map point is one of the fixed points of the made-up scene
for ith_point = 1:size(truth.PointsENU,1)
    flagSamePoint = maps{1}(:,4)==ith_point; % the intensity numbers the points
    assert(max(abs(maps{1}(flagSamePoint,1:3)-truth.PointsENU(ith_point,:)),[],'all')<1e-3);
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

%% TEST case: motion compensation
figNum = 20001;
titleString = 'TEST case: motion compensation';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Motion compensation, on scans whose points are each measured at
% their own time while the van moves. Without it, points are off by up to the
% distance driven in one scan: 0.09 s at 10 m/s, 0.9 m. With it, by up to the
% distance driven in one piece: 0.005 s at 10 m/s, 0.05 m.
movingData = fcn_INTERNAL_makeMovingScans(sampleData, truth);
mapsPlain = fcn_Transform_makePointCloudMap(movingData, Calibration=truth);
mapsCompensated = fcn_Transform_makePointCloudMap(movingData, Calibration=truth, FlagMotionCompensation=true, PieceDuration=0.005);
errorPlain       = max(vecnorm(mapsPlain{1}(:,1:3)-truth.PointsENU(mapsPlain{1}(:,4),:),2,2));
errorCompensated = max(vecnorm(mapsCompensated{1}(:,1:3)-truth.PointsENU(mapsCompensated{1}(:,4),:),2,2));
assert(errorPlain>0.8 && errorPlain<1);
assert(errorCompensated<0.06);

%% TEST case: a LiDAR clock that is 0.2 s behind
figNum = 20002;
titleString = 'TEST case: a LiDAR clock that is 0.2 s behind';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% A LiDAR clock that is 0.2 s behind, corrected with
% LidarTimeOffset, with and without motion compensation
lateData = movingData;
lateData.Lidar_Velodyne_Rear.Device_Time = lateData.Lidar_Velodyne_Rear.Device_Time-0.2e9; % nanoseconds
mapsLate = fcn_Transform_makePointCloudMap(lateData, Calibration=truth, LidarTimeOffset=0.2);
assert(abs(max(vecnorm(mapsLate{1}(:,1:3)-truth.PointsENU(mapsLate{1}(:,4),:),2,2))-errorPlain)<0.01);
mapsLate = fcn_Transform_makePointCloudMap(lateData, Calibration=truth, LidarTimeOffset=0.2, FlagMotionCompensation=true);
assert(max(vecnorm(mapsLate{1}(:,1:3)-truth.PointsENU(mapsLate{1}(:,4),:),2,2))<0.06);

%% TEST case: a smaller box keeps fewer points
figNum = 20003;
titleString = 'TEST case: a smaller box keeps fewer points';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

smallBox = struct('X_lim',[-3 3],'Y_lim',[-3 3],'Z_lim',[-1 1]);
mapsSmall = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, RegionOfInterest=smallBox);
assert(size(mapsSmall{1},1)<size(maps{1},1));

%% TEST case: another GPS unit without GeoSep does not stop it
figNum = 20004;
titleString = 'TEST case: another GPS unit without GeoSep does not stop it';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

moreData = sampleData;
moreData.GPS_Hemisphere_SensorPlatform = struct('GPS_Time',1,'Latitude',40,'Longitude',-77,'Altitude',300,'GeoSep',NaN);
mapsMore = fcn_Transform_makePointCloudMap(moreData, Calibration=truth);
assert(isequal(mapsMore,maps));

%% TEST case: the van's own calibration is found from any folder
figNum = 20005;
titleString = 'TEST case: the van''s own calibration is found from any folder';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

oldFolder = cd(tempdir); % for automatic testing only
mapsVan = fcn_Transform_makePointCloudMap(sampleData);
cd(oldFolder);           % for automatic testing only
assert(~isempty(mapsVan{1}));

%% TEST case: saving, and never over an existing file
figNum = 20006;
titleString = 'TEST case: saving, and never over an existing file';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

saveFolder = tempname; % for automatic testing only: a new, empty folder
cleanupFolder = onCleanup(@() rmdir(saveFolder,'s'));
fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, SaveFolder=saveFolder, MapName='test');
savedMap = load(fullfile(saveFolder,'test_01.mat'));
assert(isequal(savedMap.pointCloudENU,maps{1}));
assert(isfile(fullfile(saveFolder,'test_01.ply')));
errorID = '';
try
    fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, SaveFolder=saveFolder, MapName='test');
catch ME
    errorID = ME.identifier;
end
assert(strcmp(errorID,'fcn_Transform_makePointCloudMap:fileExists'));
clear cleanupFolder

%% TEST case: a missing sensor is named
figNum = 20007;
titleString = 'TEST case: a missing sensor is named';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

errorMessage = '';
try
    fcn_Transform_makePointCloudMap(rmfield(sampleData,'GPS_SparkFun_Front_GGA'), Calibration=truth);
catch ME
    errorMessage = ME.message;
end
assert(contains(errorMessage,'GPS_SparkFun_Front_GGA'));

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

mapsFast = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FigNum=-1);
assert(isequal(mapsFast,maps));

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
    % Not a structure
    fcn_Transform_makePointCloudMap([1 2 3]);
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

%% fcn_INTERNAL_makeMovingScans
function movingData = fcn_INTERNAL_makeMovingScans(sampleData, truth)
% The sample drive again, but with each LiDAR point measured at its own time
% (column 5 of the scan, seconds after the scan starts), from where the van is
% at that time. The path is the formula of fcn_Transform_fillSampleDrive.
movingData = sampleData;
antennaOffset = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
rotLidarToGPS = truth.M_transform_LiDARVelodyne_to_RearRightGPS(1:3,1:3);
lidarPosition = truth.M_transform_LiDARVelodyne_to_RearRightGPS(1:3,4).';
roll  = truth.VehiclePose(1,4);
pitch = truth.VehiclePose(1,5);
rotX = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];
rotY = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)];
for ith_scan = 1:length(sampleData.Lidar_Velodyne_Rear.PointCloud)
    scan = sampleData.Lidar_Velodyne_Rear.PointCloud{ith_scan};
    for ith_point = 1:size(scan,1)
        time = (ith_scan-1)*0.1 + scan(ith_point,5);
        yaw  = 0.5 + 0.1*time;
        position = [400+100*(sin(yaw)-sin(0.5)), 200-100*(cos(yaw)-cos(0.5)), -8+0.05*time];
        rotVehicleToENU = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1]*rotY*rotX;
        pointVehicle = (truth.PointsENU(ith_point,:)-position)*rotVehicleToENU;
        scan(ith_point,1:3) = (pointVehicle-antennaOffset-lidarPosition)*rotLidarToGPS;
    end
    movingData.Lidar_Velodyne_Rear.PointCloud{ith_scan} = scan;
end
end % Ends fcn_INTERNAL_makeMovingScans
