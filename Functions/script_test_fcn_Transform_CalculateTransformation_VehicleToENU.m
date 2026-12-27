% script_test_fcn_Transform_CalculateTransformation_VehicleToENU
% Exercises the function: fcn_Transform_CalculateTransformation_VehicleToENU

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_VehicleToENU

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;

%% DEMO cases: figure numbers start with 1
% DEMO case: where the vehicle origin is, from three antenna positions
M_VehicleToENU = fcn_Transform_CalculateTransformation_VehicleToENU(front(1,:), rearLeft(1,:), rearRight(1,:), antennaOffset, M_GPSToVehicle);
assert(max(abs(transform(M_VehicleToENU,[0 0 0])-truth.VehiclePose(1,1:3)))<1e-9);

%% TEST cases: figure numbers start with 2
% TEST case: x is forward, y is left and z is up, on level ground heading north
M_VehicleToENU = fcn_Transform_CalculateTransformation_VehicleToENU([100 203 5],[99 200 5],[101 200 5],[0 0 0],eye(4));
assert(max(abs(transform(M_VehicleToENU,[1 0 0; 0 1 0; 0 0 1])-([101 200 5]+[0 1 0; -1 0 0; 0 0 1])),[],'all')<1e-12);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the plot stopped with an index error
figNum = 90003;
fcn_Transform_CalculateTransformation_VehicleToENU(front(1,:), rearLeft(1,:), rearRight(1,:), antennaOffset, M_GPSToVehicle, [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% Fail conditions
if 1==0
    % (none written)
end
