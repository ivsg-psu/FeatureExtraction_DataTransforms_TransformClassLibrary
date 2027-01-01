function M_transform_LiDARVelodyne_to_ENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(GPSFront_ENU, GPSLeft_ENU, GPSRight_ENU, varargin)


% fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
% This function takes three GPS Antenna centers, GPSFront_ENU, GPSLeft_ENU and 
% GPSRight_ENU, in ENU coordinates as a (1 x 3) vector representing 
% [x, y, z] in meters as the inputs and outputs the transformation matrix
% from LiDAR coordinate system to ENU coordinate system
%
%
% FORMAT:
%
%      M_transform_LiDARVelodyne_to_ENU = fcn_Transform_CalculateTransformation_LiDARVelodyneToENU(GPSFront_ENU,GPSLeft_ENU, GPSRight_ENU, (M_transform_LiDARVelodyne_to_RearRightGPS), (fid), (fig_num))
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
%      M_transform_LiDARVelodyne_to_RearRightGPS: a 4x4 homogeneous transformation 
%      matrix from LiDAR coordinate system to rear right GPS coordinate system.
%      Default is the van's calibration of 2025-03-27, in Data/Config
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
%      M_transform_LiDARVelodyne_to_ENU: a transformation matrix from 
%       LiDAR coordinate system to ENU coordinate system
%
% DEPENDENCIES:
%
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
%     for a full test suite.
%
% This function was written on 2024_11_03 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2024_11_03 - Xinyu Cao, xfc5113@psu.edu
% -- wrote the code originally
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_CalculateTransformation_LiDARVelodyneToENU
%   % * Fixed the matrix product: every call stopped, because an se3 object
%   %   % was multiplied by a plain matrix. The output is an se3 object
%   % * The default calibration file is loaded only when needed, and is
%   %   % found from any folder
%   % * Fixed the figure number input and the plot
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: fig_num = -1 (fast mode) stopped the function; it now makes no figure
% - Fixed: a second plot in the same figure drew over the first, and the plot
%   % printed three lines of angles (B017)
% - The default calibration is now that of 2025-03-27, as in
%   % fcn_Transform_makePointCloudMap; before, it was that of 2024-10-23. Points
%   % 10 m from the LiDAR move by about 1 cm (B018)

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
    narginchk(3,6);
end

% Does user want to specify calibration matrix?
M_transform_LiDARVelodyne_to_RearRightGPS = [];
if 4 <= nargin
    temp = varargin{1};
    if ~isempty(temp)
        M_transform_LiDARVelodyne_to_RearRightGPS = temp;
    end
end
if isempty(M_transform_LiDARVelodyne_to_RearRightGPS)
    % Default: the calibration file in this repo's Data folder. The path is
    % built from this function's own location, so that it is found whatever
    % MATLAB's current folder is.
    repo_folder = fileparts(fileparts(mfilename('fullpath')));
    M_transform_LiDARVelodyne_to_RearRightGPS = load(fullfile(repo_folder,'Data','Config','M_transform_LiDARVelodyne_to_RearRightGPS_2025_03_27.mat'));
end

% Does user want to specify fid?
fid = 0;
if 5 <= nargin
    temp = varargin{2};
    if ~isempty(temp)
        fid = temp;
    end
end


% Does user want to specify fig_num?
fig_num = -1;
flag_do_plots = 0;
if 6 <= nargin
    temp = varargin{3};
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

%% Step 1 - Calculate the transformation from rear right GPS coordinate system to ENU coordinate system
M_transform_RearRightGPS_to_ENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(GPSFront_ENU,GPSLeft_ENU, GPSRight_ENU);


%% Step 2 - Load calibration result, transformation from Velodyne LiDAR to rear right GPS coordinate system
% Create the translational transformation matrix from rear right GPS to vehicle
if isstruct(M_transform_LiDARVelodyne_to_RearRightGPS)
    fields = fieldnames(M_transform_LiDARVelodyne_to_RearRightGPS);
    actualName = fields{1};
    M_transform_LiDARVelodyne_to_RearRightGPS = M_transform_LiDARVelodyne_to_RearRightGPS.(actualName);
end
%% Step 3 - Calculate the transformation matrix       

M_transform_LiDARVelodyne_to_ENU = M_transform_RearRightGPS_to_ENU*se3(M_transform_LiDARVelodyne_to_RearRightGPS);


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
    axisVectors = rotm(M_transform_LiDARVelodyne_to_ENU); % each column is one axis, 1 m long
    plotOrigin  = [0 0 0];
    axisColors  = {'b','r',[0 0.6 0]};
    axisNames   = {'X-axis of the LiDAR frame','Y-axis of the LiDAR frame','Z-axis of the LiDAR frame'};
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
