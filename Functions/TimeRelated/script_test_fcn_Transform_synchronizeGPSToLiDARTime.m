% script_test_fcn_Transform_synchronizeGPSToLiDARTime
% Exercises the function: fcn_Transform_synchronizeGPSToLiDARTime

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

sensors.GPS_A = struct('GPS_Time',(0:5).','xEast',(0:10:50).','Name','A');
sensors.Lidar_Velodyne_Rear = struct('Device_Time',[0.5;2.25;7]*1e9,'GPS_Time',[1;2;3]);

%% DEMO cases: figure numbers start with 1
% DEMO case: GPS positions at the times of the LiDAR scans
[aligned, scanTimes] = fcn_Transform_synchronizeGPSToLiDARTime(sensors, 'Lidar_Velodyne_Rear');
assert(max(abs(scanTimes-[0.5;2.25;7]))<1e-12);
assert(max(abs(aligned.GPS_A.xEast(1:2)-[5;22.5]))<1e-9);
assert(isnan(aligned.GPS_A.xEast(3))); % after the last GPS time: no guess

%% TEST cases: figure numbers start with 2
% TEST case: another time field, and an offset in seconds
aligned = fcn_Transform_synchronizeGPSToLiDARTime(sensors, 'Lidar_Velodyne_Rear','TimeField','GPS_Time','TimeOffset',0.5);
assert(max(abs(aligned.GPS_A.xEast-[15;25;35]))<1e-9);
assert(isequal(aligned.GPS_A.Name,'A'));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the debug print stopped with a missing field
fcn_Transform_synchronizeGPSToLiDARTime(sensors, 'Lidar_Velodyne_Rear','Debug',true);

%% Fail conditions
if 1==0
    % (none written)
end
