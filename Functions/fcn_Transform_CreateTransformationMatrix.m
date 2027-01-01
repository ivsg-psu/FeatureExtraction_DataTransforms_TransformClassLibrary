function Transformation_Matrix = fcn_Transform_CreateTransformationMatrix(translation, x_angle,y_angle,z_angle)
% fcn_Transform_CreateTransformationMatrix creates a homogeneous transformation matrix
% FORMAT:
%
%  Mtransform = fcn_Transform_CreateTransformationMatrix(translation, x_angle,y_angle,z_angle)
%
% INPUTS:
%
%      translation: a array array containing translation distance in x, y
%      and z direction. Example: [x y z]
%      
%      x_angle: rotation aound x-axis in rad
%
%      y_angle: rotation aound y-axis in rad
%
%      z_angle: rotation aound z-axis in rad
%
%
% OUTPUTS:
%
%      Transformation_Matrix: the homogeneous transformation, as an se3
%      object; tform(Transformation_Matrix) gives the 4x4 matrix
%
%      
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:   
%
% See the script: script_test_fcn_Transform_CreateTransformationMatrix
% for a full test suite.
%
% This function was written on 2024_02_08 by X.Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2024_02_08 - xfc5113@psu.edu
% -- original write of the code
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_CreateTransformationMatrix
%   % * Input check now uses MATLAB's own functions, so DebugTools is not
%   %   % needed
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)


%% Debugging and Input checks

% Check if flag_max_speed set. This occurs if the fig_num variable input
% argument (varargin) is given a number of -1, which is not a valid figure
% number.

flag_do_debug = 1;
flag_check_inputs = 1;

if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    % fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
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


if flag_check_inputs
        % Are there the right number of inputs?
        narginchk(4,4);

        % Check the translation input: numbers, in 3 columns
        if ~isnumeric(translation) || size(translation,2)~=3 || any(isnan(translation),'all')
            error('fcn_Transform_CreateTransformationMatrix:badTranslation',...
                'The translation input must be numbers in 3 columns, [x y z], with no NaN values.');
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
% Create transformation matrix
Transformation_Matrix = se3([z_angle, y_angle, x_angle],"eul",'ZYX',translation);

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
% (nothing to plot)

end % Ends main function
