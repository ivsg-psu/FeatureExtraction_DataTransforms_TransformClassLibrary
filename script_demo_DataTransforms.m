%% script_demo_DataTransforms
% Shows the main functions of the Data Transform library: from the readings of
% three GPS antennas to the pose of the vehicle, and from LiDAR scans to
% points on the map. It uses a short made-up drive, so it needs no recorded
% data, no download and no other library.
%
% This code repo is typically located at:
%
% https://github.com/ivsg-psu/FeatureExtraction_DataTransforms_TransformClassLibrary
%
% If you have questions or comments, please contact Sean Brennan at
% sbrennan@psu.edu or Xinyu Cao at xfc5113@psu.edu
%
% For the map-making steps on recorded data, see
% script_demo_generatePointcloudMap.m

% REVISION HISTORY:
%
% 2024_11_04 by Xinyu Cao, xfc5113@psu.edu
% - wrote the script originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In script_demo_DataTransforms
%   % * Runs from a fresh copy of the repo: the setup lines lost in 2025 are
%   %   % no longer needed, because nothing is downloaded
%   % * Uses the made-up drive of fcn_Transform_fillSampleDrive in place of
%   %   % raw data that needed the DataClean library

%% Set up the path
% Adds this repo's Functions folder, and the folders in it, to the MATLAB
% path for this session. Nothing is installed, and the path is not saved.
repoFolder = fileparts(which('script_demo_DataTransforms'));
addpath(genpath(fullfile(repoFolder,'Functions')));

%% The coordinate frames
% ENU:     x east, y north, z up, in meters from a base station
% Vehicle: x forward, y left, z up
% GPS:     starts at the rear right antenna; y toward the rear left antenna,
%          z up, x forward
% LiDAR:   the frame in which the LiDAR gives its points

%% Step 1: the data
% sampleData has the form of recorded data: three GPS antennas and a LiDAR.
% truth holds the true answers, to compare with. A recording has no truth.
[sampleData, truth] = fcn_Transform_fillSampleDrive(FigNum=1);

%% Step 2: from latitude, longitude and altitude to ENU
% The base station is the origin: [latitude longitude height], in degrees and
% meters. Its height is above the WGS84 ellipsoid. The GPS units give altitudes
% above sea level, and GeoSep; the function adds the two, which gives the
% height above the ellipsoid.
baseStationLLA = [40.86368573 -77.83592832 344.189]; % LTI test track
convertedData = fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA);

% One row per time, [xEast yNorth zUp] for each antenna
[frontENU, rearLeftENU, rearRightENU] = fun_Transform_extractENUCoordinatesFromGPS(convertedData);

%% Step 3: the pose of the vehicle
% antennaOffset: the rear right antenna in the vehicle frame, [x y z], meters
% M_GPSToVehicle: 4x4 matrix, how the antenna frame is turned on the vehicle
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;

% vehiclePose: one row per time, [x y z roll pitch yaw], meters and radians
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);

worstPosition = max(vecnorm(vehiclePose(:,1:3)-truth.VehiclePose(:,1:3),2,2));
worstAngle    = max(abs(rad2deg(vehiclePose(:,4:6)-truth.VehiclePose(:,4:6))),[],'all');
fprintf(1,'Vehicle pose: at most %.4f m and %.4f degrees from the true pose.\n', worstPosition, worstAngle);

%% Step 4: LiDAR points from the LiDAR frame to the vehicle frame
% M_LidarToGPS: 4x4 matrix, where the LiDAR is, seen from the antenna frame
M_LidarToGPS = truth.M_transform_LiDARVelodyne_to_RearRightGPS;
lidarVehicle = fcn_Transform_transformLiDARToVehicle(convertedData.Lidar_Velodyne_Rear, antennaOffset, M_GPSToVehicle, M_LidarToGPS);

%% Step 5: keep only the points in a box around the vehicle
regionOfInterest.X_lim = [-10 10]; % meters forward
regionOfInterest.Y_lim = [-40 40]; % meters left
regionOfInterest.Z_lim = [-5 10];  % meters up
lidarVehicle = fcn_Transform_filterPointCloudInROI(lidarVehicle, regionOfInterest);

%% Step 6: from the vehicle frame to ENU, scan by scan
lidarENU = fcn_Transform_transformVehicleToENU(lidarVehicle, frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);
mapPoints = cell2mat(lidarENU.PointCloud); % all scans together
fprintf(1,'Map: %.0f points from %.0f scans.\n', size(mapPoints,1), length(lidarENU.PointCloud));

%% Step 7: plot the map
% The scans come from different places, but the ground and the wall stay where
% they are: that is the check that the transforms fit together
figHandle = figure(2);
clf(figHandle);
axesHandle = axes(figHandle);
scatter3(axesHandle, mapPoints(:,1), mapPoints(:,2), mapPoints(:,3), 10, mapPoints(:,4), 'filled');
hold(axesHandle,'on');
plot3(axesHandle, vehiclePose(:,1), vehiclePose(:,2), vehiclePose(:,3), 'r.-');
axis(axesHandle,'equal');
grid(axesHandle,'on');
xlabel(axesHandle,'x-East [m]');
ylabel(axesHandle,'y-North [m]');
zlabel(axesHandle,'z-Up [m]');
title(axesHandle,'LiDAR points of all scans, and the vehicle''s path (red)');

%% Run the tests
% To check the whole library, about half a minute:
%   results = fcn_Transform_runAllTests;
