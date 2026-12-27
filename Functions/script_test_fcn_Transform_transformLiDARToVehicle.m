% script_test_fcn_Transform_transformLiDARToVehicle
% Exercises the function: fcn_Transform_transformLiDARToVehicle

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a LiDAR 1 m behind the rear right antenna, turned half around
scans = {[2 0 0 77]};                                     % one scan: [x y z intensity]
antennaOffset  = [-0.65 -0.75 1.68];                      % antenna in the vehicle frame, meters
M_GPSToVehicle = eye(4);                                  % antenna axes parallel to the vehicle's
M_LidarToGPS   = [-1 0 0 -1; 0 -1 0 0; 0 0 1 0; 0 0 0 1]; % LiDAR frame to antenna frame
scansVehicle = fcn_Transform_transformLiDARToVehicle(scans, antennaOffset, M_GPSToVehicle, M_LidarToGPS);
assert(max(abs(scansVehicle{1}-[-3.65 -0.75 1.68 77]))<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: a structure comes back as a structure; an empty scan stays empty
lidar.PointCloud = {scans{1}; []};
lidar.Seq = [1;2];
result = fcn_Transform_transformLiDARToVehicle(lidar, antennaOffset, M_GPSToVehicle, M_LidarToGPS);
assert(isequal(result.PointCloud{1},scansVehicle{1}) && isempty(result.PointCloud{2}));
assert(isequal(result.Seq,[1;2]));

% TEST case: a LiDAR-to-vehicle matrix given directly
result = fcn_Transform_transformLiDARToVehicle(scans, [], [], [], 'flag_compute', 0, 'T_LV_corrected', [eye(3) [1;2;3]; 0 0 0 1]);
assert(max(abs(result{1}-[3 2 3 77]))<1e-12);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % Numbers instead of a cell array or a structure
    fcn_Transform_transformLiDARToVehicle([1 2 3], antennaOffset, M_GPSToVehicle, M_LidarToGPS);
end
