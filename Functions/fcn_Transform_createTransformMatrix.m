function Mtransform_sensorMount_to_ENU = fcn_Transform_createTransformMatrix(sensorMount_PoseENU)
% fcn_Transform_createTransformMatrix
% Gives the 4x4 transformation matrix of a pose: the turns roll, pitch and
% yaw, in that order, then the move to the position.
%
% FORMAT:
%
%      Mtransform_sensorMount_to_ENU = fcn_Transform_createTransformMatrix(sensorMount_PoseENU)
%
% INPUTS:
%
%      sensorMount_PoseENU: one pose, [x y z roll pitch yaw], in meters and
%      radians
%
% OUTPUTS:
%
%      Mtransform_sensorMount_to_ENU: the 4x4 homogeneous matrix
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_createTransformMatrix
%     for a full test suite.
%
% This function was written on 2023_10_13 by X. Cao (date of its first commit)
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
%
% 2023_10_13 by Xinyu Cao, xfc5113@psu.edu
% - first commit of the code (from the git history)
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

%% Debugging and Input checks
% (this function has no debug mode)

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
% (none: the inputs are not checked)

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

Mtransform_sensorMount_to_ENU_translation = makehgtform('translate',sensorMount_PoseENU(:,1:3));

Mtransform_sensorMount_to_ENU_zrotate = makehgtform('zrotate',sensorMount_PoseENU(:,6));
Mtransform_sensorMount_to_ENU_yrotate = makehgtform('yrotate',sensorMount_PoseENU(:,5));
Mtransform_sensorMount_to_ENU_xrotate = makehgtform('xrotate',sensorMount_PoseENU(:,4));

Mtransform_sensorMount_to_ENU = Mtransform_sensorMount_to_ENU_translation*Mtransform_sensorMount_to_ENU_zrotate*...
                                Mtransform_sensorMount_to_ENU_yrotate*Mtransform_sensorMount_to_ENU_xrotate;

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
