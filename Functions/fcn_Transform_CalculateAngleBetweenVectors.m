function angle = fcn_Transform_CalculateAngleBetweenVectors(V_1, V_2, varargin)
% fcn_Transform_CalculateAngleBetweenVectors calculates the angle in rad
% between two vectors
% two vectors given as V_1 and V_2
%
% FORMAT:
%
% angle = fcn_Transform_CalculateAngleBetweenVectors(V_1, V_2,(fig_num))
%
% INPUTS:
%
%      V_1: a 1x3 vector, or N x 3 with one vector per row
%
%      V_2: the same size as V_1
%
%      (OPTIONAL INPUTS)
%
%      fig_num: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed.
%
% OUTPUTS:
%
%      angle: the angle between two vectors, as a scaler, from V_1 to V_2
%
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%      
%      % BASIC example
%      angle = fcn_Transform_CalculateAngleBetweenVectors([1 0 0],[0 1 0]) % pi/2
% 
% See the script: script_test_fcn_Transform_CalculateAngleBetweenVectors
% for a full test suite.
%
% This function was written on 2023_10_20 by X.Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2023_10_20 - wrote the code
% 2024_01_28 - added more comments, particularly to explain inputs more
% clearly
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_CalculateAngleBetweenVectors
%   % * Fixed N x 3 inputs, which gave 3 wrong angles instead of N
%   % * The angle can no longer come out complex by rounding
%   % * The name on line 1 now matches the file name
%   % * Reads this library's own flags, not those of another library
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Corrected the FORMAT, DEPENDENCIES and EXAMPLES of the help text
% - Fixed: fig_num = -1 (fast mode) stopped the function; it now makes no figure
% - Fixed: a second plot in the same figure drew over the first. The plot now
%   % gives the angle, and draws the first pair when there are several (B017)

% TO-DO:
% (none)


%% Debugging and Input checks

if (nargin==2)
    flag_do_debug = 0; % Flag to plot the results for debugging
    flag_check_inputs = 0; % Flag to perform input checking
else
    % Check to see if we are externally setting debug mode to be "on"
    flag_do_debug = 0; % Flag to plot the results for debugging
    flag_check_inputs = 1; % Flag to perform input checking
    MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS = getenv("MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS");
    MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG = getenv("MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG");
    if ~isempty(MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS) && ~isempty(MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG)
        flag_do_debug = str2double(MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG);
        flag_check_inputs  = str2double(MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS);
    end
end


if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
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


% Does user want to show the plots?
flag_do_plots = 0;
if 3 == nargin
    temp = varargin{end};
    if ~isempty(temp) && ~isequal(temp,-1) % -1 is fast mode: no figure
        fig_num = temp;
        flag_do_plots = 1;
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

% Normalize the first vector, find the unit vector
V_1_mag = vecnorm(V_1,2,2);
V_1_unit = V_1./V_1_mag;
% Normalize the second vector, find the unit vector
V_2_mag = vecnorm(V_2,2,2);
V_2_unit = V_2./V_2_mag;
% Use the cross product to calculate the angle from V_1_unit to V_2_unit
% angle = (asin(vecnorm(cross(V_1_unit,V_2_unit,2),2,2)));
% The sum is along each row, so that N x 3 inputs give N angles. Rounding can
% push the sum just past 1 or -1, where acos gives a complex number, so it is
% held within these limits.
cos_angle = sum(V_1_unit.*V_2_unit,2);
angle = acos(max(min(cos_angle,1),-1));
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
    quiver3(axesHandle,0,0,0,V_1_unit(1,1),V_1_unit(1,2),V_1_unit(1,3),'off','b','LineWidth',2,'DisplayName','Vector 1, scaled to length 1');
    quiver3(axesHandle,0,0,0,V_2_unit(1,1),V_2_unit(1,2),V_2_unit(1,3),'off','r','LineWidth',2,'DisplayName','Vector 2, scaled to length 1');
    title(axesHandle,sprintf('Angle between the vectors: %.1f degrees',rad2deg(angle(1))));
    xlabel(axesHandle,'X (no unit)');
    ylabel(axesHandle,'Y (no unit)');
    zlabel(axesHandle,'Z (no unit)');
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
