% script_test_fcn_Transform_fillSampleDrive
% Exercises the function: fcn_Transform_fillSampleDrive

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: make a drive and plot it
figNum = 10001;
[sampleData, truth] = fcn_Transform_fillSampleDrive(FigNum=figNum);
assert(isequal(size(truth.VehiclePose),[20 6]));
assert(length(sampleData.Lidar_Velodyne_Rear.PointCloud)==20);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% TEST cases: figure numbers start with 2
% TEST case: the antennas keep their distances, as on a real van
front     = [sampleData.GPS_SparkFun_Front.xEast sampleData.GPS_SparkFun_Front.yNorth sampleData.GPS_SparkFun_Front.zUp];
rearLeft  = [sampleData.GPS_SparkFun_LeftRear.xEast sampleData.GPS_SparkFun_LeftRear.yNorth sampleData.GPS_SparkFun_LeftRear.zUp];
rearRight = [sampleData.GPS_SparkFun_RightRear.xEast sampleData.GPS_SparkFun_RightRear.yNorth sampleData.GPS_SparkFun_RightRear.zUp];
assert(max(abs(vecnorm(rearLeft-rearRight,2,2)-1.5))<1e-9);
assert(max(abs(vecnorm(front-rearRight,2,2)-norm([2.8 0.75 0])))<1e-9);

% TEST case: the vehicle moves the way it points
steps = diff(truth.VehiclePose(:,1:2));
travelDirection = atan2(steps(:,2),steps(:,1));
middleYaw = (truth.VehiclePose(1:end-1,6)+truth.VehiclePose(2:end,6))/2;
assert(max(abs(travelDirection-middleYaw))<1e-9);

% TEST case: number of scans, and names as in raw data
sampleData = fcn_Transform_fillSampleDrive(NumScans=5, UnitSuffix='_GGA');
assert(length(sampleData.GPS_SparkFun_Front_GGA.xEast)==5);
assert(~isfield(sampleData,'GPS_SparkFun_Front'));

%% Fast Mode Tests: figure numbers start with 8
numFiguresBefore = length(findall(groot,'Type','figure'));
fcn_Transform_fillSampleDrive(FigNum=-1);
assert(length(findall(groot,'Type','figure'))==numFiguresBefore);

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % One scan is not a drive
    fcn_Transform_fillSampleDrive(NumScans=1);
end
