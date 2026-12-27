%% script_demo_generatePointcloudMap
% Shows how to make a point-cloud map from mapping-van data: align the times of
% GPS and LiDAR, find the pose of the vehicle at each scan, and move all points
% into ENU coordinates.
%
% As it is, the script uses a short made-up drive, saves nothing, downloads
% nothing and deletes nothing. To use recorded data, fill in the settings
% below.
%
% Typical repo location:
%   https://github.com/ivsg-psu/FeatureExtraction_DataTransforms_TransformClassLibrary
%
% Contact: Xinyu Cao at xfc5113@psu.edu or Sean Brennan at sbrennan@psu.edu
%
% RECORDED DATA
% The data file is one .mat file that holds one structure: one merged drive,
% with the fields
%     GPS_SparkFun_Front_GGA, GPS_SparkFun_LeftRear_GGA,
%     GPS_SparkFun_RightRear_GGA, and Lidar_Velodyne_Rear
% The DataClean library makes such a structure from parsed bag files, with
% fcn_DataClean_loadRawDataFromDirectories and then
% fcn_DataClean_mergeRawDataStructures. That is done in DataClean, not here.
% A drive of the test track (2025-09-30) is kept on IVSG's OneDrive, under
% GitHubMirror\MappingVanDataCollection\MatlabData\BaseMap.

% REVISION HISTORY:
%
% 2025_11_23 by Xinyu Cao, xfc5113@psu.edu
% - Created based on Laps demo structure
%
% 2025_11_25 by Xinyu Cao, xfc5113@psu.edu
% - Modified NOTE
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In script_demo_generatePointcloudMap
%   % * No longer deletes the Utilities folder, clears the workspace, or
%   %   % downloads libraries
%   % * Starts from a saved data file, or a made-up drive, so that the
%   %   % DataClean library is not needed
%   % * Saves only when asked, to a folder that git ignores, and never over
%   %   % an existing file; it no longer asks for a file name at each lap
%   % * All settings are in one place

%% Settings (EDIT HERE)
% The data file; '' uses the made-up drive
dataFile = '';

% Save the map? If so: where, and under which name. LargeData is ignored by git.
repoFolder   = fileparts(which('script_demo_generatePointcloudMap'));
flagSaveMap  = false;
outputFolder = fullfile(repoFolder,'LargeData','PointCloudMap');
mapName      = 'PointCloudMap';

% The base station: [latitude longitude height], in degrees and meters. The
% height is above the WGS84 ellipsoid, not above sea level.
baseStationLLA = [40.86368573 -77.83592832 344.189]; % LTI test track

% Motion compensation: cuts each scan into short pieces, each with its own
% vehicle pose, because the van moves during a scan. It makes a map sharper;
% for a single scan it is not needed.
flagMotionCompensation = false;
pieceDuration = 0.005; % seconds

% The LiDAR time to use, and seconds to add to it
lidarTimeField  = 'Device_Time';
lidarTimeOffset = 0;

% Keep only the points in this box around the vehicle, in meters
regionOfInterest.X_lim = [-10 10]; % forward
regionOfInterest.Y_lim = [-40 40]; % left
regionOfInterest.Z_lim = [-5 10];  % up

% One map per lap? This needs the BreakDataIntoLaps library on the path:
% https://github.com/ivsg-psu/FeatureExtraction_DataClean_BreakDataIntoLaps
% A new lap starts where the vehicle crosses startLine, [xEast yNorth].
flagBreakIntoLaps = false;
startLine = [445.871882554 209.029823474; 431.135590234 198.199778077];

%% Set up the path
addpath(genpath(fullfile(repoFolder,'Functions')));

%% Step 1: load the data and the calibration
if isempty(dataFile)
    [rawData, truth] = fcn_Transform_fillSampleDrive(UnitSuffix='_GGA');
    antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
    M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;
    M_LidarToGPS   = truth.M_transform_LiDARVelodyne_to_RearRightGPS;
else
    fprintf(1,'Loading %s (large files take minutes)...\n',dataFile);
    fileContents = load(dataFile);
    fileFields = fieldnames(fileContents);
    if length(fileFields)~=1 || ~isstruct(fileContents.(fileFields{1}))
        error('The data file must hold exactly one structure, with the sensors as its fields.');
    end
    rawData = fileContents.(fileFields{1});

    % The van's calibration, measured in 2024 and 2025
    configFolder = fullfile(repoFolder,'Data','Config');
    calibration = load(fullfile(configFolder,'RearRightGPS_offset_relative_to_VehicleOrigin.mat'));
    antennaOffset = calibration.RearRightGPS_offset_relative_to_VehicleOrigin;
    calibration = load(fullfile(configFolder,'M_calibration_GPS_to_Vehicle_2024-05-15.mat'));
    M_GPSToVehicle = calibration.M_calibration_GPS_to_Vehicle;
    calibration = load(fullfile(configFolder,'M_transform_LiDARVelodyne_to_RearRightGPS_2025_03_27.mat'));
    M_LidarToGPS = calibration.M_transform_LiDARVelodyne_to_RearRightGPS;
end

%% Step 2: GPS positions in ENU coordinates
filledData = fcn_Transform_fillGPSENUFields(rawData, baseStationLLA);

%% Step 3: line up the times of GPS and LiDAR
lidarName   = 'Lidar_Velodyne_Rear';
lockedData  = fcn_Transform_RemoveUnlockedData(filledData);
trimmedData = fcn_Transform_TrimByCommonGPS(lockedData, 'LiDARFieldName',lidarName);
if flagMotionCompensation
    trimmedData = fcn_Transform_splitPointCloudByTime(trimmedData, lidarTimeOffset, pieceDuration, 'TimeField',lidarTimeField);
end
% GPS positions at the time of each scan
alignedData = fcn_Transform_synchronizeGPSToLiDARTime(trimmedData, lidarName, 'TimeField',lidarTimeField, 'TimeOffset',lidarTimeOffset);

%% Step 4: from the LiDAR frame to the vehicle frame, and keep the box
lidarVehicle = fcn_Transform_transformLiDARToVehicle(alignedData.(lidarName), antennaOffset, M_GPSToVehicle, M_LidarToGPS);
lidarVehicle = fcn_Transform_filterPointCloudInROI(lidarVehicle, regionOfInterest);

%% Step 5: from the vehicle frame to ENU
frontENU     = [alignedData.GPS_SparkFun_Front_GGA.xEast,     alignedData.GPS_SparkFun_Front_GGA.yNorth,     alignedData.GPS_SparkFun_Front_GGA.zUp];
rearLeftENU  = [alignedData.GPS_SparkFun_LeftRear_GGA.xEast,  alignedData.GPS_SparkFun_LeftRear_GGA.yNorth,  alignedData.GPS_SparkFun_LeftRear_GGA.zUp];
rearRightENU = [alignedData.GPS_SparkFun_RightRear_GGA.xEast, alignedData.GPS_SparkFun_RightRear_GGA.yNorth, alignedData.GPS_SparkFun_RightRear_GGA.zUp];
[lidarENU, vehiclePose] = fcn_Transform_transformVehicleToENU(lidarVehicle, frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);

% Scans without a vehicle pose are left out
flagHasPose = all(isfinite(vehiclePose),2);
vehiclePose = vehiclePose(flagHasPose,:);
scansENU    = lidarENU.PointCloud(flagHasPose);

%% Step 6: one map, or one per lap
if flagBreakIntoLaps
    if isempty(which('fcn_Laps_breakDataIntoLapIndices'))
        error('Maps per lap need the BreakDataIntoLaps library on the path; see the settings at the top.');
    end
    lapIndices = fcn_Laps_breakDataIntoLapIndices(vehiclePose(:,1:3), startLine);
else
    lapIndices = {(1:length(scansENU)).'};
end
numMaps = length(lapIndices);
maps = cell(numMaps,1);
for ith_map = 1:numMaps
    maps{ith_map} = cell2mat(scansENU(lapIndices{ith_map}));
    fprintf(1,'Map %.0f of %.0f: %.0f points from %.0f scans.\n', ith_map, numMaps, size(maps{ith_map},1), length(lapIndices{ith_map}));
end

%% Step 7: plot the first map
figHandle = figure(1);
clf(figHandle);
axesHandle = axes(figHandle);
scatter3(axesHandle, maps{1}(:,1), maps{1}(:,2), maps{1}(:,3), 5, maps{1}(:,4), 'filled');
hold(axesHandle,'on');
plot3(axesHandle, vehiclePose(:,1), vehiclePose(:,2), vehiclePose(:,3), 'r.-');
axis(axesHandle,'equal');
grid(axesHandle,'on');
xlabel(axesHandle,'x-East [m]');
ylabel(axesHandle,'y-North [m]');
zlabel(axesHandle,'z-Up [m]');
title(axesHandle,'Point-cloud map, and the vehicle''s path (red)');

%% Step 8: save, if asked
if flagSaveMap
    if ~isfolder(outputFolder)
        mkdir(outputFolder);
    end
    for ith_map = 1:numMaps
        mapPath = fullfile(outputFolder,sprintf('%s_%02.0f',mapName,ith_map));
        if isfile([mapPath '.mat']) || isfile([mapPath '.ply'])
            error('%s already exists. Choose another mapName in the settings; this script does not overwrite.',mapPath);
        end
        pointCloudENU = maps{ith_map}; % [x y z intensity ...]
        save([mapPath '.mat'],'pointCloudENU','-v7.3');
        % pointCloud and pcwrite need the Computer Vision Toolbox
        pcwrite(pointCloud(pointCloudENU(:,1:3),'Intensity',pointCloudENU(:,4)),[mapPath '.ply'],'PLYFormat','binary');
        fprintf(1,'Saved %s, as .mat and .ply\n',mapPath);
    end
end
