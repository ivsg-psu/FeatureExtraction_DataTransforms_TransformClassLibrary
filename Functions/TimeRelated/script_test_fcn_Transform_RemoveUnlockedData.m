% script_test_fcn_Transform_RemoveUnlockedData
% Exercises the function: fcn_Transform_RemoveUnlockedData

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

sampleData = fcn_Transform_fillSampleDrive(NumScans=6);

%% DEMO cases: figure numbers start with 1
% DEMO case: rows with a poor GPS solution are removed
sampleData.GPS_SparkFun_Front.DGPS_mode(2) = 5;  % 6 is a locked solution
sampleData.GPS_SparkFun_Front.AgeOfDiff(4) = 30; % corrections older than 20 s
lockedData = fcn_Transform_RemoveUnlockedData(sampleData);
assert(isequal(lockedData.GPS_SparkFun_Front.xEast, sampleData.GPS_SparkFun_Front.xEast([1 3 5 6])));

%% TEST cases: figure numbers start with 2
% TEST case: other sensors do not change
assert(isequal(lockedData.GPS_SparkFun_LeftRear, sampleData.GPS_SparkFun_LeftRear));
assert(isequal(lockedData.Lidar_Velodyne_Rear, sampleData.Lidar_Velodyne_Rear));

% TEST case: a unit that is never locked comes back empty
sampleData.GPS_SparkFun_Front.DGPS_mode(:) = 1;
lockedData = fcn_Transform_RemoveUnlockedData(sampleData);
assert(isempty(lockedData.GPS_SparkFun_Front));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    fcn_Transform_RemoveUnlockedData([1 2 3]);
end
