% script_test_fcn_Transform_estimateVehiclePoseinENU
% Exercises the function: fcn_Transform_estimateVehiclePoseinENU

% REVISION HISTORY:
%
% 2023_06_29 by Aneesh Batchu
% - wrote the code originally
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - rewrote and renamed the code
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;

%% DEMO cases: figure numbers start with 1
% DEMO case: the pose of the vehicle along a drive
% front, rearLeft, rearRight: ENU positions of the antennas, one row per time
% antennaOffset: the rear right antenna in the vehicle frame, in meters
% M_GPSToVehicle: 4x4 calibration matrix
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(size(vehiclePose),[20 6]));
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-9);

%% TEST cases: figure numbers start with 2
% TEST case: the matrices and the steps between them agree with the poses
[vehiclePose, matrices, steps] = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(max(abs(matrices{3}(1:3,4).'-vehiclePose(3,1:3)))<1e-9);
assert(length(steps)==19);
assert(max(abs(matrices{4}*steps{3}-matrices{3}),[],'all')<1e-9);

% TEST case: a row with a missing position gives a NaN pose, and only there
frontWithGap = front;
frontWithGap(5,:) = NaN;
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(frontWithGap, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(find(any(isnan(vehiclePose),2)),5));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: with only the 3 required inputs, the function stopped. The default puts
% the vehicle origin at the rear right antenna.
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight);
assert(max(abs(vehiclePose(:,1:3)-rearRight),[],'all')<1e-9);

% BUG: the base station input was used as the figure number
figNum = 90005;
otherBase = [41 -78 300];
fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle, [], figNum, otherBase);
plotted  = findall(findall(groot,'Type','figure','Number',figNum),'Type','scatter');
expected = enu2lla(truth.VehiclePose(1,1:3), otherBase, 'ellipsoid');
assert(abs(plotted(1).LatitudeData(1)-expected(1))<1e-9);

%% Fail conditions
if 1==0
    % (none written)
end
