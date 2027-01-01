function LiDAR_Data_Output = fcn_Transform_transformVehicleToLiDAR(LiDAR_Data,RearRightGPS_offset_relative_to_VehicleOrigin,...
                                    M_calibration_GPS_to_Vehicle, M_transform_LiDARVelodyne_to_RearRightGPS)
% fcn_Transform_transformVehicleToLiDAR
%
% Transforms a sequence of LiDAR point clouds from the vehicle frame (x
% forward, y left, z up) into the LiDAR frame using known rigid-body
% transformations. It undoes fcn_Transform_transformLiDARToVehicle.
%
% FORMAT:
%
%      LiDAR_Data_Output = fcn_Transform_transformVehicleToLiDAR(...
%          LiDAR_Data, RearRightGPS_offset_relative_to_VehicleOrigin, ...
%          M_calibration_GPS_to_Vehicle, M_transform_LiDARVelodyne_to_RearRightGPS)
%
% INPUTS:
%   LiDAR_Data                             - A struct with field 'PointCloud' (cell array), or a raw cell array of point clouds, one scan per cell
%   RearRightGPS_offset_relative_to_VehicleOrigin
%                                          - vector [x y z] of the rear-right GPS antenna in the vehicle frame, in meters
%   M_calibration_GPS_to_Vehicle           - 4x4 homogeneous matrix: GPS → Vehicle calibration transform
%   M_transform_LiDARVelodyne_to_RearRightGPS
%                                          - 4x4 homogeneous matrix: LiDAR → rear-right GPS transform
%
% OUTPUTS:
%   LiDAR_Data_Output                      - Same format as input, with each point cloud transformed into the LiDAR frame
%
% DEPENDENCIES:
%
%      fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_transformVehicleToLiDAR
%     for a full test suite.
%
% This function was written on 2025_04_23 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
% 2025_04_23 - Xinyu Cao, xfc5113@psu.edu
% -- wrote the code originally
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_transformVehicleToLiDAR
%   % * Fixed a call spelled with a small c, which MATLAB did not find
%   % * Corrected the help text, which described the opposite direction
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: scans given as a row of cells stopped the function; the output now
%   % has the same shape as the input (B014)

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

if isstruct(LiDAR_Data)
    LiDAR_PointCloud_Cell = LiDAR_Data.PointCloud;
elseif iscell(LiDAR_Data)
    LiDAR_PointCloud_Cell = LiDAR_Data;
else
    error('LiDAR_Data must be a struct or cell array.');
end

% The scans may be a row or a column of cells; the output has the same shape
scansShape = size(LiDAR_PointCloud_Cell);
LiDAR_PointCloud_Cell = LiDAR_PointCloud_Cell(:);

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

%% Compute overall LiDAR → Vehicle transformation


M_transform_LiDAR_to_Vehicle = fcn_Transform_CalculateTransformation_LiDARVelodyneToVehicle( ...
            RearRightGPS_offset_relative_to_VehicleOrigin, ...
            M_calibration_GPS_to_Vehicle, ...
            M_transform_LiDARVelodyne_to_RearRightGPS);
M_transform_Vehicle_to_LiDAR = inv(M_transform_LiDAR_to_Vehicle);
%% Loop over all point cloud frames and apply transformation
N_frames = length(LiDAR_PointCloud_Cell);
transformed_PointCloud_Cell = cell(N_frames,1);
for ith_frame = 1:N_frames
    PointCloud_ith_frame = LiDAR_PointCloud_Cell{ith_frame,1};
    transformed_PointCloud_ith_frame = [];
    if ~isempty(PointCloud_ith_frame)
        XYZ_ith_frame_Vehicle= PointCloud_ith_frame(:,1:3);
        XYZ_ith_frame_LiDAR= se3(M_transform_Vehicle_to_LiDAR).transform(XYZ_ith_frame_Vehicle);
        transformed_PointCloud_ith_frame = [XYZ_ith_frame_LiDAR, PointCloud_ith_frame(:,4:end)];
    end
    transformed_PointCloud_Cell{ith_frame} = transformed_PointCloud_ith_frame;
end

%% Return in same format as input

if isstruct(LiDAR_Data)
    LiDAR_Data_Output = LiDAR_Data;
    LiDAR_Data_Output.PointCloud = reshape(transformed_PointCloud_Cell,scansShape);
elseif iscell(LiDAR_Data)
    LiDAR_Data_Output = reshape(transformed_PointCloud_Cell,scansShape);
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

end % Ends main function
