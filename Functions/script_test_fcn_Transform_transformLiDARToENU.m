% script_test_fcn_Transform_transformLiDARToENU
% Exercises the function: fcn_Transform_transformLiDARToENU

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive(NumScans=5);

% The function has no calibration input: it always uses the calibration file
% in the Data folder. So the scans are made again here for that calibration,
% by going backwards from the known ENU points.
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
for ith_scan = 1:5
    M_LidarToENU = tform(fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(ith_scan,:), rearLeft(ith_scan,:), rearRight(ith_scan,:)));
    pointsLidar = (M_LidarToENU\[truth.PointsENU ones(size(truth.PointsENU,1),1)].').';
    sampleData.Lidar_Velodyne_Rear.PointCloud{ith_scan}(:,1:3) = pointsLidar(:,1:3);
end

%% DEMO cases: figure numbers start with 1
% DEMO case: move all scans from the LiDAR frame to ENU
scansENU = fcn_Transform_transformLiDARToENU(sampleData);
assert(isequal(size(scansENU),[5 1]));
for ith_scan = 1:5
    assert(max(abs(scansENU{ith_scan}(:,1:3)-truth.PointsENU),[],'all')<1e-9);
end

%% TEST cases: figure numbers start with 2
% TEST case: the other columns (intensity, time) do not change
assert(isequal(scansENU{2}(:,4:5),sampleData.Lidar_Velodyne_Rear.PointCloud{2}(:,4:5)));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the function looked for the field LiDAR_Velodyne_Rear, and the data has
% Lidar_Velodyne_Rear; every case above stopped

%% Fail conditions
if 1==0
    % (none written)
end
