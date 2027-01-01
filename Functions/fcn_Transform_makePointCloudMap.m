function [maps, vehiclePose] = fcn_Transform_makePointCloudMap(rawData, options)
% fcn_Transform_makePointCloudMap
% Makes a point-cloud map from one merged drive of the mapping van: lines up
% the times of GPS and LiDAR, finds the pose of the vehicle at each scan, and
% moves all points into ENU coordinates.
%
% FORMAT:
%
%      [maps, vehiclePose] = fcn_Transform_makePointCloudMap(rawData, ...
%          (BaseStationLLA=[40.86368573 -77.83592832 344.189]), ...
%          (Calibration=[]), (RegionOfInterest=[]), ...
%          (FlagMotionCompensation=false), (PieceDuration=0.005), ...
%          (LidarTimeField='Device_Time'), (LidarTimeOffset=0), ...
%          (StartLine=[]), (SaveFolder=''), (MapName='PointCloudMap'), ...
%          (FigNum=[]))
%
% INPUTS:
%
%      rawData: structure of one merged drive, with the fields
%          GPS_SparkFun_Front_GGA, GPS_SparkFun_LeftRear_GGA and
%          GPS_SparkFun_RightRear_GGA (each with GPS_Time, Latitude,
%          Longitude, Altitude, GeoSep, DGPS_mode and AgeOfDiff), and
%          Lidar_Velodyne_Rear (with the LiDAR time, and PointCloud, one cell
%          per scan, each [x y z intensity timeOffset] in the LiDAR frame).
%          Other sensors in the structure are not used. The DataClean library
%          makes such a structure from parsed bag files.
%
%      (OPTIONAL INPUTS, as Name=Value)
%
%      BaseStationLLA: the origin of ENU, [latitude longitude height], in
%      degrees and meters above the WGS84 ellipsoid. Default is the LTI test
%      track's base station.
%
%      Calibration: structure with the fields
%          RearRightGPS_offset_relative_to_VehicleOrigin: [x y z] in meters
%          M_calibration_GPS_to_Vehicle: 4x4 matrix
%          M_transform_LiDARVelodyne_to_RearRightGPS: 4x4 matrix or se3
%      Default is [], which loads the van's calibration of 2024 and 2025 from
%      this repo's Data/Config folder.
%
%      RegionOfInterest: structure with X_lim, Y_lim and Z_lim, each
%      [smallest largest] in meters, in the vehicle frame (x forward, y left,
%      z up). Only points inside are kept. Default is 10 m to the front and
%      back, 40 m to each side, 5 m down and 10 m up.
%
%      FlagMotionCompensation: true cuts each scan into short pieces, each
%      with its own vehicle pose, because the van moves during a scan.
%      Default is false.
%
%      PieceDuration: how long each piece is, in seconds. Default is 0.005.
%
%      LidarTimeField: the LiDAR time to use. Default is 'Device_Time'.
%
%      LidarTimeOffset: seconds to add to the LiDAR time. Default is 0.
%
%      StartLine: [x1 y1; x2 y2], in ENU meters. If given, one map is made per
%      lap, and a lap starts where the vehicle crosses this line. This needs
%      the BreakDataIntoLaps library on the path. Default is [], one map.
%
%      SaveFolder: a folder to save the maps in, as .mat and .ply files. It is
%      made if needed. An existing file is never replaced. Default is '',
%      which saves nothing. The .ply files need the Computer Vision Toolbox.
%
%      MapName: the first part of the file names. Default is 'PointCloudMap'.
%
%      FigNum: a figure number to plot the first map. Default is [], no plot.
%
% OUTPUTS:
%
%      maps: cell array, one cell per map, each with one row per point:
%      [xEast yNorth zUp intensity timeOffset], in meters
%
%      vehiclePose: [x y z roll pitch yaw] of the vehicle at each scan, or
%      piece of a scan, in ENU meters and radians. Scans without a pose are
%      left out.
%
% DEPENDENCIES:
%
%      (none; fcn_Laps_breakDataIntoLapIndices of the BreakDataIntoLaps
%      library, only if StartLine is given)
%
% EXAMPLES:
%
%      % A map of the made-up drive, with its own calibration
%      [sampleData, truth] = fcn_Transform_fillSampleDrive(UnitSuffix='_GGA');
%      maps = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FigNum=1);
%
%     See the script: script_test_fcn_Transform_makePointCloudMap
%     for a full test suite.
%
% This function was written on 2025_11_23 by X. Cao, as the script
% script_demo_generatePointcloudMap
% Questions or comments? xfc5113@psu.edu or sbrennan@psu.edu
%
% IVSG template: function v1.2 (2026-12-16)

% REVISION HISTORY:
%
% 2025_11_23 by Xinyu Cao, xfc5113@psu.edu
% - Created based on Laps demo structure
%
% 2025_11_25 by Xinyu Cao, xfc5113@psu.edu
% - Modified NOTE
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_makePointCloudMap
%   % * Made the script script_demo_generatePointcloudMap into this
%   %   % function; its settings are now options
%   % * No longer deletes the Utilities folder, clears the workspace,
%   %   % downloads libraries, or needs the DataClean library
%   % * Saves only when asked, and never over an existing file
%   % * Uses only the three GPS units and the LiDAR it needs, so that other
%   %   % units, such as one without GeoSep, do not stop it
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

arguments
    rawData
    options.BaseStationLLA = [40.86368573 -77.83592832 344.189]
    options.Calibration = []
    options.RegionOfInterest = []
    options.FlagMotionCompensation = false
    options.PieceDuration = 0.005
    options.LidarTimeField = 'Device_Time'
    options.LidarTimeOffset = 0
    options.StartLine = []
    options.SaveFolder = ''
    options.MapName = 'PointCloudMap'
    options.FigNum = []
end

%% Debugging and Input checks
flag_max_speed = isequal(options.FigNum,-1);
flag_do_plots  = ~flag_max_speed && ~isempty(options.FigNum);

%% check input arguments?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
lidarName   = 'Lidar_Velodyne_Rear';
sensorNames = {'GPS_SparkFun_Front_GGA','GPS_SparkFun_LeftRear_GGA','GPS_SparkFun_RightRear_GGA',lidarName};
if ~flag_max_speed
    if ~isstruct(rawData) || ~isscalar(rawData)
        error('fcn_Transform_makePointCloudMap:badData','rawData must be one structure, with the sensors as its fields.');
    end
    flagIsMissing = ~isfield(rawData,sensorNames);
    if any(flagIsMissing)
        error('fcn_Transform_makePointCloudMap:missingSensor','rawData has no field %s.',strjoin(sensorNames(flagIsMissing),', '));
    end
    if ~isempty(options.StartLine) && isempty(which('fcn_Laps_breakDataIntoLapIndices'))
        error('fcn_Transform_makePointCloudMap:needsLaps',...
            'One map per lap needs the BreakDataIntoLaps library on the path: https://github.com/ivsg-psu/FeatureExtraction_DataClean_BreakDataIntoLaps');
    end
end

%% Main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% The calibration, and the box to keep
calibration = options.Calibration;
if isempty(calibration)
    calibration = fcn_INTERNAL_loadVanCalibration;
end
antennaOffset  = calibration.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = calibration.M_calibration_GPS_to_Vehicle;
M_LidarToGPS   = calibration.M_transform_LiDARVelodyne_to_RearRightGPS;

regionOfInterest = options.RegionOfInterest;
if isempty(regionOfInterest)
    regionOfInterest = struct('X_lim',[-10 10],'Y_lim',[-40 40],'Z_lim',[-5 10]);
end

%% Keep only the sensors used
for ith_sensor = 1:length(sensorNames)
    usedData.(sensorNames{ith_sensor}) = rawData.(sensorNames{ith_sensor});
end

%% GPS positions in ENU coordinates
filledData = fcn_Transform_fillGPSENUFields(usedData, options.BaseStationLLA);

%% Line up the times of GPS and LiDAR
lockedData  = fcn_Transform_RemoveUnlockedData(filledData);
trimmedData = fcn_Transform_TrimByCommonGPS(lockedData, 'LiDARFieldName',lidarName);
timeOffset  = options.LidarTimeOffset;
timeField   = options.LidarTimeField;
if options.FlagMotionCompensation
    % The pieces' Device_Time already holds the offset
    trimmedData = fcn_Transform_splitPointCloudByTime(trimmedData, timeOffset, options.PieceDuration, 'TimeField',timeField);
    timeOffset = 0;
    timeField  = 'Device_Time';
end
alignedData = fcn_Transform_synchronizeGPSToLiDARTime(trimmedData, lidarName, 'TimeField',timeField, 'TimeOffset',timeOffset);

%% From the LiDAR frame to the vehicle frame, and keep the box
lidarVehicle = fcn_Transform_transformLiDARToVehicle(alignedData.(lidarName), antennaOffset, M_GPSToVehicle, M_LidarToGPS);
lidarVehicle = fcn_Transform_filterPointCloudInROI(lidarVehicle, regionOfInterest);

%% From the vehicle frame to ENU
antennaENU = cell(1,3);
for ith_antenna = 1:3
    thisUnit = alignedData.(sensorNames{ith_antenna});
    antennaENU{ith_antenna} = [thisUnit.xEast, thisUnit.yNorth, thisUnit.zUp];
end
[lidarENU, vehiclePose] = fcn_Transform_transformVehicleToENU(lidarVehicle, antennaENU{1}, antennaENU{2}, antennaENU{3}, antennaOffset, M_GPSToVehicle);

% Scans without a vehicle pose are left out
flagHasPose = all(isfinite(vehiclePose),2);
vehiclePose = vehiclePose(flagHasPose,:);
scansENU    = lidarENU.PointCloud(flagHasPose);

%% One map, or one per lap
if isempty(options.StartLine)
    lapIndices = {(1:length(scansENU)).'};
else
    lapIndices = fcn_Laps_breakDataIntoLapIndices(vehiclePose(:,1:3), options.StartLine);
end
numMaps = length(lapIndices);
maps = cell(numMaps,1);
for ith_map = 1:numMaps
    maps{ith_map} = cell2mat(scansENU(lapIndices{ith_map}));
end

%% Save, if asked
if ~isempty(options.SaveFolder)
    fcn_INTERNAL_saveMaps(maps, char(options.SaveFolder), char(options.MapName));
end

%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if flag_do_plots
    figHandle = figure(options.FigNum);
    clf(figHandle);
    axesHandle = axes(figHandle);
    hold(axesHandle,'on');
    scatter3(axesHandle, maps{1}(:,1), maps{1}(:,2), maps{1}(:,3), 5, maps{1}(:,4), 'filled', 'DisplayName','Map points, colored by intensity');
    plot3(axesHandle, vehiclePose(:,1), vehiclePose(:,2), vehiclePose(:,3), 'r.-', 'DisplayName','Vehicle origin');
    axis(axesHandle,'equal');
    grid(axesHandle,'on');
    view(axesHandle,3);
    xlabel(axesHandle,'X East [m]');
    ylabel(axesHandle,'Y North [m]');
    zlabel(axesHandle,'Z Up [m]');
    legend(axesHandle,'show');
end

end % Ends main function

%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% fcn_INTERNAL_loadVanCalibration
function calibration = fcn_INTERNAL_loadVanCalibration
% The van's calibration, measured in 2024 and 2025. The path is built from
% this function's own location, so it is found from any current folder.
configFolder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'Data','Config');
offsetFile = load(fullfile(configFolder,'RearRightGPS_offset_relative_to_VehicleOrigin.mat'));
gpsFile    = load(fullfile(configFolder,'M_calibration_GPS_to_Vehicle_2024-05-15.mat'));
lidarFile  = load(fullfile(configFolder,'M_transform_LiDARVelodyne_to_RearRightGPS_2025_03_27.mat'));
calibration.RearRightGPS_offset_relative_to_VehicleOrigin = offsetFile.RearRightGPS_offset_relative_to_VehicleOrigin;
calibration.M_calibration_GPS_to_Vehicle = gpsFile.M_calibration_GPS_to_Vehicle;
calibration.M_transform_LiDARVelodyne_to_RearRightGPS = lidarFile.M_transform_LiDARVelodyne_to_RearRightGPS;
end % Ends fcn_INTERNAL_loadVanCalibration

%% fcn_INTERNAL_saveMaps
function fcn_INTERNAL_saveMaps(maps, saveFolder, mapName)
% Saves each map as <mapName>_<number>.mat and .ply. All names are checked
% first, so that nothing is saved when one of them exists.
mapPaths = cell(length(maps),1);
for ith_map = 1:length(maps)
    mapPaths{ith_map} = fullfile(saveFolder,sprintf('%s_%02.0f',mapName,ith_map));
    if isfile([mapPaths{ith_map} '.mat']) || isfile([mapPaths{ith_map} '.ply'])
        error('fcn_Transform_makePointCloudMap:fileExists','%s already exists. Choose another MapName or SaveFolder: this function never replaces a file.',mapPaths{ith_map});
    end
end
if ~isfolder(saveFolder)
    mkdir(saveFolder);
end
for ith_map = 1:length(maps)
    pointCloudENU = maps{ith_map}; % [x y z intensity ...]
    save([mapPaths{ith_map} '.mat'],'pointCloudENU','-v7.3');
    pcwrite(pointCloud(pointCloudENU(:,1:3),'Intensity',pointCloudENU(:,4)),[mapPaths{ith_map} '.ply'],'PLYFormat','binary');
end
end % Ends fcn_INTERNAL_saveMaps
