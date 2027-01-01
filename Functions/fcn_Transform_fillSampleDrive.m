function [dataStructure, truth] = fcn_Transform_fillSampleDrive(options)
% fcn_Transform_fillSampleDrive
% Makes a short, made-up drive of the mapping van: three GPS antennas and
% LiDAR scans, in the same form as recorded data, together with the true
% answers. The demo and the test scripts use it, so that they need no
% recorded data and no other library.
%
% FORMAT:
%
%      [dataStructure, truth] = fcn_Transform_fillSampleDrive(...
%          (NumScans=20), (UnitSuffix=''), (FigNum=[]))
%
% INPUTS:
%
%      (OPTIONAL INPUTS, as Name=Value)
%
%      NumScans: the number of LiDAR scans, 0.1 seconds apart. Default is 20.
%
%      UnitSuffix: text added to the names of the GPS units. Default is '',
%      which gives GPS_SparkFun_Front, as in cleaned data. Use '_GGA' for
%      GPS_SparkFun_Front_GGA, as in raw data.
%
%      FigNum: a figure number to plot the drive. Default is [], no plot.
%
% OUTPUTS:
%
%      dataStructure: the made-up data, with the fields
%          GPS_SparkFun_Front, GPS_SparkFun_LeftRear, GPS_SparkFun_RightRear:
%          time, latitude, longitude, altitude, GeoSep, GPS quality, and the
%          ENU positions xEast, yNorth, zUp in meters
%          Lidar_Velodyne_Rear: scan times, and PointCloud, one cell per scan,
%          each [x y z intensity timeOffset] in the LiDAR frame
%
%      truth: the true answers, with the fields
%          VehiclePose: [x y z roll pitch yaw] of the vehicle at each scan, in
%          ENU meters and radians (vehicle frame: x forward, y left, z up)
%          PointsENU: the points every scan sees, [x y z] in ENU meters
%          RearRightGPS_offset_relative_to_VehicleOrigin: [x y z] in meters
%          M_calibration_GPS_to_Vehicle: 4x4 matrix
%          M_transform_LiDARVelodyne_to_RearRightGPS: 4x4 matrix
%          ref_baseStationLLA: the base station used, [deg deg m]
%
% DEPENDENCIES:
%
%      (none; enu2lla needs one of the Navigation, UAV, or Sensor Fusion and
%      Tracking toolboxes)
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_fillSampleDrive
%     for a full test suite.
%
% This function was written on 2026_12_27 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_fillSampleDrive
%   % * Wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

arguments
    options.NumScans = 20
    options.UnitSuffix = ''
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
if ~flag_max_speed
    if ~isnumeric(options.NumScans) || ~isscalar(options.NumScans) || options.NumScans<2 || options.NumScans~=round(options.NumScans)
        error('fcn_Transform_fillSampleDrive:badNumScans','NumScans must be a whole number, 2 or more.');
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

numScans = options.NumScans;

%% The calibration of the made-up van
% Antennas in the vehicle frame (x forward, y left, z up), in meters
rearRight = [-0.65 -0.75 1.68];
rearLeft  = rearRight + [0 1.5 0];
front     = rearRight + [2.8 0.75 0];

% The LiDAR sits behind the rear right antenna, turned half around and
% tilted down by 30 degrees
rotLidarToGPS = fcn_INTERNAL_rotation(0, pi/6, pi);
M_LidarToGPS  = [rotLidarToGPS [-0.75; 0.75; 0.05]; 0 0 0 1];

truth.RearRightGPS_offset_relative_to_VehicleOrigin = rearRight;
truth.M_calibration_GPS_to_Vehicle = eye(4); % GPS axes parallel to the vehicle's
truth.M_transform_LiDARVelodyne_to_RearRightGPS = M_LidarToGPS;
truth.ref_baseStationLLA = [40.86368573 -77.83592832 344.189];

%% The true drive: a gentle left curve at 10 m/s, with a little roll and pitch
timeStart = 1.7e9; % seconds, like recorded GPS times
time  = (0:numScans-1).'*0.1;
yaw   = 0.5 + 0.1*time;                          % radians
speed = 10;                                      % meters per second
xPos  = 400 + speed*(sin(yaw)-sin(0.5))/0.1;     % the exact integral of the
yPos  = 200 - speed*(cos(yaw)-cos(0.5))/0.1;     % velocity along the curve
zPos  = -8 + 0.05*time;
roll  = 0.02*ones(numScans,1);
pitch = -0.01*ones(numScans,1);
truth.VehiclePose = [xPos yPos zPos roll pitch yaw];

%% The points that every scan sees: a grid on the ground and a wall
[gridX, gridY] = meshgrid(-6:2:6, -6:2:6);
ground = [gridX(:) gridY(:) zeros(numel(gridX),1)];
[wallY, wallZ] = meshgrid(-3:1:3, 0:0.5:2);
wall = [8*ones(numel(wallY),1) wallY(:) wallZ(:)];
truth.PointsENU = [ground; wall] + [400 200 -8];
numPoints   = size(truth.PointsENU,1);
intensity   = (1:numPoints).';
timeOffsets = linspace(0,0.09,numPoints).';

%% What the sensors measure
frontENU = zeros(numScans,3);
leftENU  = zeros(numScans,3);
rightENU = zeros(numScans,3);
pointCloud = cell(numScans,1);
for ith_scan = 1:numScans
    rotVehicleToENU = fcn_INTERNAL_rotation(roll(ith_scan), pitch(ith_scan), yaw(ith_scan));
    position = truth.VehiclePose(ith_scan,1:3);
    frontENU(ith_scan,:) = position + (rotVehicleToENU*front.').';
    leftENU(ith_scan,:)  = position + (rotVehicleToENU*rearLeft.').';
    rightENU(ith_scan,:) = position + (rotVehicleToENU*rearRight.').';

    % ENU points into the vehicle frame, then the GPS frame, then the LiDAR's
    pointsVehicle = (truth.PointsENU - position)*rotVehicleToENU;
    pointsGPS     = pointsVehicle - rearRight;
    pointsLidar   = (pointsGPS - M_LidarToGPS(1:3,4).')*rotLidarToGPS;
    pointCloud{ith_scan} = [pointsLidar intensity timeOffsets];
end

suffix = char(options.UnitSuffix);
dataStructure.(['GPS_SparkFun_Front' suffix])     = fcn_INTERNAL_fillGPS(frontENU, timeStart+time, truth.ref_baseStationLLA);
dataStructure.(['GPS_SparkFun_LeftRear' suffix])  = fcn_INTERNAL_fillGPS(leftENU,  timeStart+time, truth.ref_baseStationLLA);
dataStructure.(['GPS_SparkFun_RightRear' suffix]) = fcn_INTERNAL_fillGPS(rightENU, timeStart+time, truth.ref_baseStationLLA);

lidar.Seq = (1:numScans).';
lidar.GPS_Time    = timeStart+time;
lidar.ROS_Time    = timeStart+time;
lidar.Device_Time = (timeStart+time)*1e9; % nanoseconds
lidar.Npoints     = numScans;
lidar.PointCloud  = pointCloud;
dataStructure.Lidar_Velodyne_Rear = lidar;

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
    fh = figure(options.FigNum);
    clf(fh);
    ah = axes(fh);
    hold(ah,'on');
    plot3(ah,truth.PointsENU(:,1),truth.PointsENU(:,2),truth.PointsENU(:,3),'k.','DisplayName','Points');
    plot3(ah,xPos,yPos,zPos,'b.-','DisplayName','Vehicle origin');
    plot3(ah,frontENU(:,1),frontENU(:,2),frontENU(:,3),'r.','DisplayName','Front antenna');
    xlabel(ah,'X East [m]'); ylabel(ah,'Y North [m]'); zlabel(ah,'Z Up [m]');
    legend(ah,'show'); axis(ah,'equal'); grid(ah,'on'); view(ah,3);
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

%% fcn_INTERNAL_rotation
function rotation = fcn_INTERNAL_rotation(roll, pitch, yaw)
% The rotation matrix for roll about x, then pitch about y, then yaw about z,
% in radians. Written out here, not taken from the library's own functions, so
% that the tests compare two separate calculations.
rotX = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];
rotY = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)];
rotZ = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
rotation = rotZ*rotY*rotX;
end % Ends fcn_INTERNAL_rotation

%% fcn_INTERNAL_fillGPS
function gps = fcn_INTERNAL_fillGPS(positionsENU, time, ref_baseStationLLA)
% One GPS unit with the fields that recorded data has
numTimes = size(positionsENU,1);
positionsLLA = enu2lla(positionsENU, ref_baseStationLLA, 'ellipsoid');
gps.GPS_Time     = time;
gps.ROS_Time     = time;
gps.centiSeconds = 10;
gps.Npoints      = numTimes;
gps.Latitude     = positionsLLA(:,1);
gps.Longitude    = positionsLLA(:,2);
% Receivers give the altitude above sea level, and GeoSep, the height of sea
% level above the ellipsoid (negative in Pennsylvania). enu2lla gives the
% height above the ellipsoid, so GeoSep is taken off here.
gps.GeoSep       = -34.454*ones(numTimes,1);
gps.Altitude     = positionsLLA(:,3) - gps.GeoSep;
gps.DGPS_mode    = 6*ones(numTimes,1);
gps.AgeOfDiff    = ones(numTimes,1);
gps.xEast        = positionsENU(:,1);
gps.yNorth       = positionsENU(:,2);
gps.zUp          = positionsENU(:,3);
end % Ends fcn_INTERNAL_fillGPS
