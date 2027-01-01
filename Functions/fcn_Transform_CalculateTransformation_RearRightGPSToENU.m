function M_transform_RearRightGPS_to_ENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(GPSFront_ENU,GPSLeft_ENU, GPSRight_ENU, varargin)

% fcn_Transform_CalculateTransformation_RearRightGPSToENU
% This function takes three GPS Antenna centers, GPSFront_ENU, GPSLeft_ENU and 
% GPSRight_ENU, in ENU coordinates as a (1 x 3) vector representing 
% [x, y, z] in meters as the inputs and outputs the transformation matrix
% from rear right GPS coordinate system to ENU coordinate system
%
%
% FORMAT:
%
%      M_transform_RearRightGPS_to_ENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(GPSFront_ENU,GPSLeft_ENU, GPSRight_ENU, (fid), (fig_num))
%
% INPUTS:
%
%      GPSFront_ENU: a 1x3 array contains the ENU coordinates for front GPS
%
%      GPSLeft_ENU: a 1x3 array contains the ENU coordinates for rear left GPS
%
%      GPSRight_ENU: a 1x3 array contains the ENU coordinates for rear right GPS
%
%
%      fid: the fileID for the debugging messages. Default is 0, which prints
%      nothing.
%
%      fig_num: a figure number to plot results. If set to -1, no figure is
%      made.
%
%
% OUTPUTS:
%
%      M_transform_RearRightGPS_to_ENU: a transformation matrix from rear
%      right GPS coordinate system to ENU coordinate system
%
% DEPENDENCIES:
%
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_CalculateTransformation_RearRightGPSToENU
%     for a full test suite.
%
% This function was written on 2024_11_02 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2024_11_02 - Xinyu Cao, xfc5113@psu.edu
% -- wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: fig_num = -1 (fast mode) stopped the function; it now makes no figure
% - Fixed: the debug print stopped the function (B016); it can now be turned on
%   % with MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG, as in the template
% - Fixed: a second plot in the same figure drew over the first, and the plot
%   % printed three lines of angles (B017)

% TO-DO:
% Edit the comments
% Add comments to some new created functions

%% Debugging and Input checks

flag_do_debug = 0; % Flag to plot the results for debugging
flag_check_inputs = 1; % Flag to perform input checking
MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS");
MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG = getenv("MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG");
if ~isempty(MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG)
    flag_do_debug = str2double(MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG);
    flag_check_inputs = str2double(MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS);
end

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
    narginchk(3,5);
end


% Does user want to specify fid?
fid = 0;
if 4 <= nargin
    temp = varargin{1};
    if ~isempty(temp)
        fid = temp;
    end
end

% Does user want to specify fig_num?
fig_num = -1;
flag_do_plots = 0;

if 5 <= nargin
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

%% Step 1 - Finding the Roll, Pitch and Yaw angle of the vehicle relative to ENU coordinates
[g_x_unit_gps,g_y_unit_gps,g_z_unit_gps] = fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem(GPSFront_ENU,GPSLeft_ENU,GPSRight_ENU);
%% Construct the orthonormal basis for the rear right GPS coordinate system
Rotation_GPS_to_ENU = [g_x_unit_gps.' g_y_unit_gps.' g_z_unit_gps.'];

%% Step 2 - Find the Position of the Sensor Mount and find the rotation matrix from rear right GPS coordinate system to ENU coordinate system

origin_GPS_cooridnate_system = GPSRight_ENU;
translation_GPS_to_ENU = origin_GPS_cooridnate_system;

%% Step 3 - Calculate transformation from rear right GPS to ENU coordinate

M_transform_RearRightGPS_to_ENU = se3(Rotation_GPS_to_ENU, translation_GPS_to_ENU);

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
    axisVectors = Rotation_GPS_to_ENU; % each column is one axis, 1 m long
    plotOrigin  = origin_GPS_cooridnate_system;
    axisColors  = {'b','r',[0 0.6 0]};
    axisNames   = {'X-axis of the GPS frame','Y-axis of the GPS frame','Z-axis of the GPS frame'};
    for ith_axis = 1:3
        quiver3(axesHandle,plotOrigin(1),plotOrigin(2),plotOrigin(3),axisVectors(1,ith_axis),axisVectors(2,ith_axis),axisVectors(3,ith_axis),'off',...
            'Color',axisColors{ith_axis},'LineWidth',2,'DisplayName',axisNames{ith_axis});
    end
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
