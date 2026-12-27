% script_test_fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
% Exercises the function: fcn_Transform_CalculateTransformation_LiDARVelodyneToENU

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_LiDARVelodyneToENU

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
scans = sampleData.Lidar_Velodyne_Rear.PointCloud;

%% DEMO cases: figure numbers start with 1
% DEMO case: move the points of the first scan from the LiDAR frame to ENU
M_LidarToENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), truth.M_transform_LiDARVelodyne_to_RearRightGPS);
pointsENU = transform(M_LidarToENU, scans{1}(:,1:3));
assert(max(abs(pointsENU-truth.PointsENU),[],'all')<1e-9);

%% TEST cases: figure numbers start with 2
% TEST case: every scan sees the same fixed points
for ith_scan = 1:length(scans)
    M_LidarToENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(ith_scan,:), rearLeft(ith_scan,:), rearRight(ith_scan,:), truth.M_transform_LiDARVelodyne_to_RearRightGPS);
    pointsENU = transform(M_LidarToENU, scans{ith_scan}(:,1:3));
    assert(max(abs(pointsENU-truth.PointsENU),[],'all')<1e-9);
end

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: with the default calibration, the function always stopped. The file is
% found from any folder: the check runs from the temporary folder.
calibration = load(fullfile(fileparts(fileparts(which('fcn_Transform_fillSampleDrive'))),'Data','M_transform_LiDARVelodyne_to_RearRightGPS_2024_10_23.mat'));
oldFolder = cd(tempdir); % for automatic testing only
M_default = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:));
cd(oldFolder);           % for automatic testing only
M_given = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), calibration.M_transform_LiDARVelodyne_to_RearRightGPS);
assert(isequal(tform(M_default),tform(M_given)));

% BUG: the figure number was read from the wrong input, and the plot stopped
figNum = 90002;
fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(front(1,:), rearLeft(1,:), rearRight(1,:), [], [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% Fail conditions
if 1==0
    % (none written)
end
