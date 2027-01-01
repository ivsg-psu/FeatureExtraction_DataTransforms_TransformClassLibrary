function LiDAR_PointCloud_Transformed_Cell = fcn_Transform_transformLiDARToENU(dataStructure,varargin)


% fcn_Transform_transformLiDARToENU
% This function takes three GPS Antenna centers, GPSFront_ENU, GPSLeft_ENU and 
% GPSRight_ENU, in ENU coordinates as a (1 x 3) vector representing 
% [x, y, z] in meters and LiDAR point cloud data as the inputs and outputs
% the LiDAR point cloud data in ENU coordinate system
%
%
% FORMAT:
%
%      LiDAR_PointCloud_Transformed_Cell = fcn_Transform_transformLiDARToENU(dataStructure, (fid), (fig_num), (M_transform_LiDARVelodyne_to_RearRightGPS))
%
% INPUTS:
%
%      dataStructure: cleaned data structure, with the ENU positions of
%      GPS_SparkFun_Front, GPS_SparkFun_LeftRear and GPS_SparkFun_RightRear
%      at the time of each scan, and the scans in
%      Lidar_Velodyne_Rear.PointCloud
%
%
%      fid: the fileID for the debugging messages. Default is 0, which prints
%      nothing.
%
%      fig_num: a figure number to plot all scans. If set to -1, no figure is
%      made.
%
%      M_transform_LiDARVelodyne_to_RearRightGPS: the calibration of the LiDAR,
%      a 4x4 matrix or se3 object. Default is the van's calibration of
%      2025-03-27, in Data/Config
%
%
% OUTPUTS:
%
%      LiDAR_PointCloud_Transformed_Cell: A cell array contains LiDAR point 
%      cloud data in ENU coordinate system, in the shape of the input. An empty
%      scan stays empty
%
%
% DEPENDENCIES:
%
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_transformLiDARToENU
%     for a full test suite.
%
% This function was written on 2024_11_05 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2024_11_05 - Xinyu Cao, xfc5113@psu.edu
% -- wrote the code originally
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_transformLiDARToENU
%   % * Fixed the LiDAR field name: the data has Lidar_Velodyne_Rear, and
%   %   % the function looked for LiDAR_Velodyne_Rear
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: an empty scan stopped the function (B013), and so did scans given
%   % as a row of cells (B014)
% - New: an optional fourth input, the calibration; and the plot (B013)
% - The default calibration is now that of 2025-03-27 (B018)

% TO-DO:
% Edit the comments
% Add comments to some new created functions

%% Debugging and Input checks

flag_do_debug = 0; % % % % Flag to plot the results for debugging
flag_check_inputs = 1; % Flag to perform input checking

% flag_do_debug = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_fig_num = 999978; %#ok<NASGU>
else
    debug_fig_num = []; %#ok<NASGU>
end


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


if flag_check_inputs == 1
    % Are there the right number of inputs?
    narginchk(1,4);
end

% Does user want to specify fid?
fid = 0;
if 2 <= nargin
    temp = varargin{1};
    if ~isempty(temp)
        fid = temp;
    end
end


% Does user want to specify fig_num?
fig_num = -1;
flag_do_plots = 0;
if 3 <= nargin
    temp = varargin{2};
    if ~isempty(temp) && ~isequal(temp,-1) % -1 is fast mode: no figure
        fig_num = temp;
        flag_do_plots = 1;
    end
end


if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
end


% Does user want to specify the calibration? Empty: the function called below
% loads the default
M_transform_LiDARVelodyne_to_RearRightGPS = [];
if 4 <= nargin
    M_transform_LiDARVelodyne_to_RearRightGPS = varargin{3};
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


%% Step 1 - Grab ENU data from GPS units
[GPS_SparkFun_Front_ENU_array, GPS_SparkFun_LeftRear_ENU_array, GPS_SparkFun_RightRear_ENU_array] = fcn_Transform_extractENUCoordinatesFromGPS(dataStructure);
%% Step 2 - Grab LiDAR point cloud data
LiDAR_Velodyne_Rear_structure = dataStructure.Lidar_Velodyne_Rear;
LiDAR_PointCloud_Cell = LiDAR_Velodyne_Rear_structure.PointCloud;
%% Step 3 - Transform LiDAR point cloud data from LiDAR coordinate system to ENU coordinate system
N_scans = length(LiDAR_PointCloud_Cell);
LiDAR_PointCloud_Transformed_Cell = cell(size(LiDAR_PointCloud_Cell));
for idx_scan = 1:N_scans
    LiDAR_PointCloud_currentScan = LiDAR_PointCloud_Cell{idx_scan};
    if isempty(LiDAR_PointCloud_currentScan)
        continue % an empty scan stays empty
    end
    GPSFront_ENU = GPS_SparkFun_Front_ENU_array(idx_scan,:);
    GPSLeft_ENU = GPS_SparkFun_LeftRear_ENU_array(idx_scan,:);
    GPSRight_ENU = GPS_SparkFun_RightRear_ENU_array(idx_scan,:);
    M_transform_LiDARVelodyne_to_ENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(GPSFront_ENU, GPSLeft_ENU, GPSRight_ENU, M_transform_LiDARVelodyne_to_RearRightGPS);
    LiDAR_PointCloud_currentScan_XYZ = LiDAR_PointCloud_currentScan(:,1:3);
    LiDAR_PointCloud_currentScan_ENU = se3(M_transform_LiDARVelodyne_to_ENU).transform(LiDAR_PointCloud_currentScan_XYZ);
    LiDAR_PointCloud_Transformed_Cell{idx_scan} = [LiDAR_PointCloud_currentScan_ENU, LiDAR_PointCloud_currentScan(:,4:end)];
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
    % Each plotting call names its axes, and a second call into the same
    % figure starts clean
    figHandle = figure(fig_num);
    clf(figHandle);
    axesHandle = axes(figHandle);
    hold(axesHandle,'on');
    grid(axesHandle,'on');
    axis(axesHandle,'equal');
    view(axesHandle,3);
    allPoints = cellfun(@(scan) scan(:,1:min(3,end)),LiDAR_PointCloud_Transformed_Cell(:),'UniformOutput',false);
    allPoints = cell2mat(allPoints(~cellfun(@isempty,allPoints)));
    if ~isempty(allPoints)
        plot3(axesHandle,allPoints(:,1),allPoints(:,2),allPoints(:,3),'.','Color',[0 0.35 0.75],'DisplayName','Points of all scans');
    end
    plot3(axesHandle,GPS_SparkFun_Front_ENU_array(:,1),GPS_SparkFun_Front_ENU_array(:,2),GPS_SparkFun_Front_ENU_array(:,3),'r.-','DisplayName','Front antenna');
    xlabel(axesHandle,'X East [m]');
    ylabel(axesHandle,'Y North [m]');
    zlabel(axesHandle,'Z Up [m]');
    legend(axesHandle);
end

if flag_do_debug
    if fid ~= 0
        fprintf(fid,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
    end
end

end % Ends main function
