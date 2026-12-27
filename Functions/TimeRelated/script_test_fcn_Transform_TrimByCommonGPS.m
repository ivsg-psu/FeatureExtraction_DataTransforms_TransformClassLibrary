% script_test_fcn_Transform_TrimByCommonGPS
% Exercises the function: fcn_Transform_TrimByCommonGPS

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

sensors.GPS_A = struct('GPS_Time',[1;2;3;4],'xEast',[10;20;30;40]);
sensors.GPS_B = struct('GPS_Time',[3;4;5],'xEast',[31;41;51]);
sensors.Lidar_Velodyne_Rear = struct('Device_Time',[2;3;4]*1e9,'PointCloud',{{2;3;4}});

%% DEMO cases: figure numbers start with 1
% DEMO case: all GPS units start at the time when the last one starts
[trimmed, startTime] = fcn_Transform_TrimByCommonGPS(sensors);
assert(startTime==3);
assert(isequal(trimmed.GPS_A.xEast,[30;40]) && isequal(trimmed.GPS_B.xEast,[31;41;51]));

%% TEST cases: figure numbers start with 2
% TEST case: the LiDAR is trimmed only when asked
assert(length(trimmed.Lidar_Velodyne_Rear.PointCloud)==3);
trimmed = fcn_Transform_TrimByCommonGPS(sensors,'TrimLiDAR',true);
assert(isequal(trimmed.Lidar_Velodyne_Rear.PointCloud,{3;4}));

% TEST case: leave out the start time itself
trimmed = fcn_Transform_TrimByCommonGPS(sensors,'Inclusive',false);
assert(isequal(trimmed.GPS_A.GPS_Time,4));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    fcn_Transform_TrimByCommonGPS(struct('Lidar',1));
end
