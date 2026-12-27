% script_test_fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle
% Exercises the function: fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a LiDAR 1 m behind the rear right antenna, turned half around
antennaOffset  = [-0.65 -0.75 1.68];                      % antenna in the vehicle frame, meters
M_GPSToVehicle = eye(4);                                  % antenna axes parallel to the vehicle's
M_LidarToGPS   = [-1 0 0 -1; 0 -1 0 0; 0 0 1 0; 0 0 0 1]; % LiDAR frame to antenna frame
M_LidarToVehicle = fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle(antennaOffset, M_GPSToVehicle, M_LidarToGPS);
% A point 2 m ahead of the LiDAR is 2 m behind it on the vehicle
assert(max(abs(transform(M_LidarToVehicle,[2 0 0])-[-3.65 -0.75 1.68]))<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: a turned antenna frame; the antenna itself stays at its offset
M_GPSToVehicle = [0 -1 0 0; 1 0 0 0; 0 0 1 0; 0 0 0 1]; % 90 degrees to the left
M_LidarToVehicle = fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle(antennaOffset, M_GPSToVehicle, eye(4));
assert(max(abs(transform(M_LidarToVehicle,[0 0 0; 1 0 0])-(antennaOffset+[0 0 0; 0 1 0])),[],'all')<1e-12);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
