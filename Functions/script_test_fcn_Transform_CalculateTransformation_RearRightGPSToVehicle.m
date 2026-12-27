% script_test_fcn_Transform_CalculateTransformation_RearRightGPSToVehicle
% Exercises the function: fcn_Transform_CalculateTransformation_RearRightGPSToVehicle

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: the antenna frame is turned 90 degrees to the left on the vehicle
antennaOffset  = [-0.65 -0.75 1.68];                    % antenna in the vehicle frame, meters
M_GPSToVehicle = [0 -1 0 0; 1 0 0 0; 0 0 1 0; 0 0 0 1]; % the turn, as a 4x4 matrix
M_full = fcn_Transform_CalculateTransformation_RearRightGPSToVehicle(antennaOffset, M_GPSToVehicle);
assert(max(abs(tform(M_full)-[0 -1 0 -0.65; 1 0 0 -0.75; 0 0 1 1.68; 0 0 0 1]),[],'all')<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: it is the same step that VehicleToENU takes inside
[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
M_full = fcn_Transform_CalculateTransformation_RearRightGPSToVehicle(antennaOffset, M_GPSToVehicle);
M_GPSToENU     = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(1,:), rearLeft(1,:), rearRight(1,:));
M_VehicleToENU = fcn_Transform_CalculateTransformation_VehicleToENU(front(1,:), rearLeft(1,:), rearRight(1,:), antennaOffset, M_GPSToVehicle);
assert(max(abs(tform(M_VehicleToENU*M_full)-tform(M_GPSToENU)),[],'all')<1e-9);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
