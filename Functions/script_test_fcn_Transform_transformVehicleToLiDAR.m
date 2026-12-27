% script_test_fcn_Transform_transformVehicleToLiDAR
% Exercises the function: fcn_Transform_transformVehicleToLiDAR

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a point in the vehicle frame, seen from a LiDAR 1 m behind the
% rear right antenna and turned half around
scans = {[-3.65 -0.75 1.68 77]};                          % one scan: [x y z intensity]
antennaOffset  = [-0.65 -0.75 1.68];                      % antenna in the vehicle frame, meters
M_GPSToVehicle = eye(4);                                  % antenna axes parallel to the vehicle's
M_LidarToGPS   = [-1 0 0 -1; 0 -1 0 0; 0 0 1 0; 0 0 0 1]; % LiDAR frame to antenna frame
scansLidar = fcn_Transform_transformVehicleToLiDAR(scans, antennaOffset, M_GPSToVehicle, M_LidarToGPS);
assert(max(abs(scansLidar{1}-[2 0 0 77]))<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: it undoes fcn_Transform_transformLiDARToVehicle
[sampleData, truth] = fcn_Transform_fillSampleDrive(NumScans=3);
lidar = sampleData.Lidar_Velodyne_Rear;
calibration = {truth.RearRightGPS_offset_relative_to_VehicleOrigin, truth.M_calibration_GPS_to_Vehicle, truth.M_transform_LiDARVelodyne_to_RearRightGPS};
there = fcn_Transform_transformLiDARToVehicle(lidar, calibration{:});
back  = fcn_Transform_transformVehicleToLiDAR(there, calibration{:});
for ith_scan = 1:3
    assert(max(abs(back.PointCloud{ith_scan}-lidar.PointCloud{ith_scan}),[],'all')<1e-9);
end

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: a call spelled with a small c stopped every case above

%% Fail conditions
if 1==0
    % (none written)
end
