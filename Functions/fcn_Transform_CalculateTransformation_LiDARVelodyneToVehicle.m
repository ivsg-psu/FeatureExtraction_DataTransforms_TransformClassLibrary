function M_transform_LiDARVelodyne_to_Vehicle = fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle(RearRightGPS_offset_relative_to_VehicleOrigin,M_calibration_GPS_to_Vehicle,M_transform_LiDARVelodyne_to_RearRightGPS, varargin)
% fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle
% Gives the transformation from the LiDAR frame to the vehicle frame (x
% forward, y left, z up), from the calibration of the rear right GPS antenna
% and of the LiDAR.
%
% FORMAT:
%
%      M_transform_LiDARVelodyne_to_Vehicle = fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle(...
%          RearRightGPS_offset_relative_to_VehicleOrigin, M_calibration_GPS_to_Vehicle, ...
%          M_transform_LiDARVelodyne_to_RearRightGPS, (fid))
%
% INPUTS:
%
%      RearRightGPS_offset_relative_to_VehicleOrigin: [x y z], where the rear
%      right GPS antenna is in the vehicle frame, in meters
%
%      M_calibration_GPS_to_Vehicle: a 4x4 homogeneous rotation matrix from
%      rear right GPS coordinate system to the vehicle coordinate system
%
%      M_transform_LiDARVelodyne_to_RearRightGPS: a 4x4 homogeneous matrix or
%      se3 object, from the LiDAR frame to the rear right GPS frame
%
%      (OPTIONAL INPUTS)
%
%      fid: the fileID for the debugging messages. Default is 0, which prints
%      nothing.
%
% OUTPUTS:
%
%      M_transform_LiDARVelodyne_to_Vehicle: the transformation, as an se3
%      object
%
% DEPENDENCIES:
%
%      fcn_Transform_CalculateTransformation_RearRightGPSToVehicle
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle
%     for a full test suite.
%
% This function was written on 2024_11_03 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2024_11_03 - Xinyu Cao, xfc5113@psu.edu
% -- wrote the code originally
% 2025_11_24 - Xinyu Cao, xfc5113@psu.edu
% -- rename the function
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Rewrote the help text, which described another function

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
    narginchk(3,4);
end


% Does user want to specify fid?
fid = 0;
if 4 <= nargin
    temp = varargin{1};
    if ~isempty(temp)
        fid = temp;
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


%% Step 1 - Find the transformation from rear right GPS coordinate system to Vehicle Coordinate System  
M_transform_RearRightGPS_to_Vehicle = fcn_Transform_CalculateTransformation_RearRightGPSToVehicle(RearRightGPS_offset_relative_to_VehicleOrigin,M_calibration_GPS_to_Vehicle);
%% Step 2 - Compute the transformation from LiDAR coordinate system to 
M_transform_LiDARVelodyne_to_Vehicle = M_transform_RearRightGPS_to_Vehicle * se3(M_transform_LiDARVelodyne_to_RearRightGPS);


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

if flag_do_debug
    if fid ~= 0
        fprintf(fid,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
    end
end

end % Ends main function
