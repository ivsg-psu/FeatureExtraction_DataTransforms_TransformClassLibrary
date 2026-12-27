% script_test_fcn_Transform_transformVehicleToENU
% Exercises the function: fcn_Transform_transformVehicleToENU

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

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;
lidarVehicle = fcn_Transform_transformLiDARToVehicle(sampleData.Lidar_Velodyne_Rear, antennaOffset, M_GPSToVehicle, truth.M_transform_LiDARVelodyne_to_RearRightGPS);

%% DEMO cases: figure numbers start with 1
% DEMO case: move scans from the vehicle frame to ENU
% lidarVehicle: structure with the scans in lidarVehicle.PointCloud
% front, rearLeft, rearRight: ENU positions of the antennas at each scan
[lidarENU, vehiclePose] = fcn_Transform_transformVehicleToENU(lidarVehicle, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-9);
for ith_scan = 1:length(lidarENU.PointCloud)
    % Fixed points stay fixed in ENU, while the vehicle moves 19 m
    assert(max(abs(lidarENU.PointCloud{ith_scan}(:,1:3)-truth.PointsENU),[],'all')<1e-9);
end

%% TEST cases: figure numbers start with 2
% TEST case: an empty scan and a missing GPS position give empty scans
lidarVehicle.PointCloud{2} = [];
front(3,:) = NaN;
lidarENU = fcn_Transform_transformVehicleToENU(lidarVehicle, front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(find(cellfun(@isempty,lidarENU.PointCloud)),[2;3]));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
