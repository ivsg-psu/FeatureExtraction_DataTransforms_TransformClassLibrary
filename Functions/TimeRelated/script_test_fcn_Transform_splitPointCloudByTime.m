% script_test_fcn_Transform_splitPointCloudByTime
% Exercises the function: fcn_Transform_splitPointCloudByTime

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

% Two scans, 1 second apart. Columns: [x y z intensity timeOffset]
scan1 = [1 0 0 0 0.0; 2 0 0 0 0.3; 3 0 0 0 0.6];
scan2 = [4 0 0 0 0.0; 5 0 0 0 0.3; 6 0 0 0 0.6];
sensors.Lidar_Velodyne_Rear = struct('Device_Time',[10;11]*1e9,'PointCloud',{{scan1;scan2}});

%% DEMO cases: figure numbers start with 1
% DEMO case: cut the scans into pieces of 0.25 seconds
timeOffset = 0;    % seconds added to the LiDAR time
timeStep   = 0.25; % seconds per piece
[splitData, startTimes] = fcn_Transform_splitPointCloudByTime(sensors, timeOffset, timeStep);
pieces = splitData.Lidar_Velodyne_Rear.PointCloud;
assert(max(abs(startTimes-[10;10.25;10.5;11;11.25]))<1e-6);
assert(isequal(cellfun(@(piece) piece(1,1),pieces),[1;2;3;4;5]));

%% TEST cases: figure numbers start with 2
% TEST case: points after the last full piece are dropped, here point 6
allPoints = cell2mat(pieces);
assert(~ismember(6,allPoints(:,1)));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
