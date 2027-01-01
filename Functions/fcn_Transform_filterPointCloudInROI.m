function LiDAR_Data_Output = fcn_Transform_filterPointCloudInROI(LiDAR_Data,ROI)
% fcn_Transform_filterPointCloudInROI
%
% Filters a sequence of LiDAR point clouds to retain only points within a
% specified 3D region of interest (ROI) in the vehicle coordinate frame.
%
% FORMAT:
%
%      LiDAR_Data_Output = fcn_Transform_filterPointCloudInROI(LiDAR_Data, ROI)
%
% INPUTS:
%   LiDAR_Data - either:
%                 - a struct with field 'PointCloud' (cell array of NxM point clouds), or
%                 - a raw cell array of point clouds
%                The cells may be in a row or a column, one scan per cell
%   ROI        - struct with fields, in meters:
%                 - X_lim: [xmin xmax] or N x 2 array for per-frame limits
%                 - Y_lim: [ymin ymax] or N x 2 array
%                 - Z_lim: [zmin zmax] or N x 2 array
%
% OUTPUTS:
%   LiDAR_Data_Output - same format as input, but each point cloud filtered
%                       to include only points inside the ROI.
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_filterPointCloudInROI
%     for a full test suite.
%
% This function was written on 2025_11_25 by X. Cao (date of its first commit)
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
%
% 2025_11_25 by Xinyu Cao, xfc5113@psu.edu
% - first commit of the code (from the git history)
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Renamed the internal function to fcn_INTERNAL_filterPointInXYZ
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
    error('LiDAR_Data must be a struct or cell array.')
end

X_lim = ROI.X_lim;
Y_lim = ROI.Y_lim;
Z_lim = ROI.Z_lim;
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

filtered_PointCloud_cell = fcn_INTERNAL_filterPointInXYZ(LiDAR_PointCloud_Cell,X_lim, Y_lim, Z_lim);
filtered_PointCloud_cell = reshape(filtered_PointCloud_cell,scansShape);

if isstruct(LiDAR_Data)
    LiDAR_Data_Output = LiDAR_Data;
    LiDAR_Data_Output.PointCloud = filtered_PointCloud_cell;
elseif iscell(LiDAR_Data)
    LiDAR_Data_Output = filtered_PointCloud_cell;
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

%% fcn_INTERNAL_filterPointInXYZ
function filtered_PointCloud_cell = fcn_INTERNAL_filterPointInXYZ(LiDAR_PointCloud,x_limits, y_limits, z_limits)
    raw_PointCloud_cell = LiDAR_PointCloud;
    N_scans = length(raw_PointCloud_cell);
    filtered_PointCloud_cell = cell(N_scans,1);
    
   
    for idx_scan = 1:N_scans
        currentScan = raw_PointCloud_cell{idx_scan,1};
        
         if size(x_limits,1) == 1
             x_limit = x_limits;
         else
             x_limit = x_limits(idx_scan,:);
         end

         if size(y_limits,1) == 1
             y_limit = y_limits;
         else
             y_limit = y_limits(idx_scan,:);
         end

         if size(z_limits,1) == 1
             z_limit = z_limits;
         else
             z_limit = z_limits(idx_scan,:);
         end

        if ~isempty(currentScan)
    
            xyz_array = currentScan(:,1:3);
            x_valid_idxs = (xyz_array(:,1)<=max(x_limit) & (xyz_array(:,1)>=min(x_limit)));
            y_valid_idxs = (xyz_array(:,2)<=max(y_limit) & (xyz_array(:,2)>=min(y_limit)));
            z_valid_idxs = (xyz_array(:,3)<=max(z_limit) & (xyz_array(:,3)>=min(z_limit)));
            valid_idxs = x_valid_idxs&y_valid_idxs&z_valid_idxs;
            filtered_PointCloud = currentScan(valid_idxs,:);
        else
            filtered_PointCloud = [];
        end
        filtered_PointCloud_cell{idx_scan,1} = filtered_PointCloud;
    
    end
         
end % Ends fcn_INTERNAL_filterPointInXYZ