function [roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(M_transform_Vehicle_to_ENU, varargin)
% fcn_Transform_CalculateAnglesofRotation calculates roll, pitch, and yaw
% angle with the transformation matrix
%
% FORMAT:
%
% [roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(Mtransform_VehicleOrigin_to_ENU, (fid), (fig_num))
%
% INPUTS:
%
%
%       Mtransform_VehicleOrigin_to_ENU: a 4x4 transformation matrix
%
%
% OPTIONAL INPUTS:
%
%      fid: the fileID for the debugging messages. Default is 0, which prints
%      nothing.
%
%      fig_num: a figure number to plot results. If set to -1, no figure is
%      made.
%
% OUTPUTS:
%
%      roll: the rotation angle around x-axis (forward), in radians
%
%      pitch: the rotation angle around y-axis (left), in radians
%
%      yaw: the rotation angle around z-axis (up), in radians
%
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_CalculateAnglesofRotation
%     for a full test suite.
%
% This function was written on 2023_10_20 by X.Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2023_10_20 - wrote the code
% 2024_01_28 - added more comments, particularly to explain inputs more
% clearly
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_CalculateAnglesofRotation
%   % * Fixed the figure number input: calls with 3 inputs stopped
%   % * The plot now also works when the input is an se3 object
%   % * Named the angle unit (radians) in the help text
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: a second plot in the same figure drew over the first, and the axes
%   % had no labels (B017)

% TO-DO:
% (none)


%% Debugging and Input checks

flag_do_debug = 0; % Flag to plot the results for debugging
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
    narginchk(1,3);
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
    if ~isempty(temp)
        fig_num = temp;
        flag_do_plots = 1;
    end
end


if fig_num < 1
    flag_do_plots = 0;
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

%% Step 1: Extract the rotation matrix of the transforamtion
M_Rotation_VehicleOrigin_to_ENU = se3(M_transform_Vehicle_to_ENU).rotm;


%% Step 2: Calculate the roll, pitch, yaw angle
roll = atan2(M_Rotation_VehicleOrigin_to_ENU(3,2), M_Rotation_VehicleOrigin_to_ENU(3,3));
pitch = atan2(-M_Rotation_VehicleOrigin_to_ENU(3,1),sqrt(M_Rotation_VehicleOrigin_to_ENU(3,2)^2+M_Rotation_VehicleOrigin_to_ENU(3,3)^2));
yaw = atan2(M_Rotation_VehicleOrigin_to_ENU(2,1),M_Rotation_VehicleOrigin_to_ENU(1,1));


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
    axisVectors = M_Rotation_VehicleOrigin_to_ENU; % each column is one axis, 1 m long
    plotOrigin  = [0 0 0];
    axisColors  = {'b','r',[0 0.6 0]};
    axisNames   = {'X-axis of the vehicle frame','Y-axis of the vehicle frame','Z-axis of the vehicle frame'};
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
    fprintf(1,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%§

