% script_test_fcn_Transform_filterPointCloudInROI
% Exercises the function: fcn_Transform_filterPointCloudInROI

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: keep only the points inside a box
scans = {[0 0 0 10; 5 0 0 20; 0 -9 0 30; 0 0 3 40]}; % one scan: [x y z intensity]
ROI.X_lim = [-2 2]; % meters
ROI.Y_lim = [-4 4];
ROI.Z_lim = [-1 3];
filtered = fcn_Transform_filterPointCloudInROI(scans, ROI);
assert(isequal(filtered{1},[0 0 0 10; 0 0 3 40])); % points on the edge stay

%% TEST cases: figure numbers start with 2
% TEST case: a structure comes back as a structure; an empty scan stays empty
lidar.PointCloud = {scans{1}; []};
lidar.Seq = [1;2];
filtered = fcn_Transform_filterPointCloudInROI(lidar, ROI);
assert(isequal(size(filtered.PointCloud{1}),[2 4]) && isempty(filtered.PointCloud{2}));
assert(isequal(filtered.Seq,[1;2]));

% TEST case: limits that differ from scan to scan
ROI.X_lim = [-2 2; 4 6];
filtered = fcn_Transform_filterPointCloudInROI({scans{1}; scans{1}}, ROI);
assert(isequal(filtered{2},[5 0 0 20]));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % Numbers instead of a cell array or a structure
    fcn_Transform_filterPointCloudInROI([1 2 3], ROI);
end
