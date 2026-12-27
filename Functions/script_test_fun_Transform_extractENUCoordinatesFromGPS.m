% script_test_fun_Transform_extractENUCoordinatesFromGPS
% Exercises the function: fun_Transform_extractENUCoordinatesFromGPS

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers

%% Set up the workspace
close all

sampleData = fcn_Transform_fillSampleDrive;

%% DEMO cases: figure numbers start with 1
% DEMO case: the ENU positions of the three antennas, one row per time
[front, rearLeft, rearRight, qualityMode] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
assert(isequal(front,    [sampleData.GPS_SparkFun_Front.xEast     sampleData.GPS_SparkFun_Front.yNorth     sampleData.GPS_SparkFun_Front.zUp]));
assert(isequal(rearLeft, [sampleData.GPS_SparkFun_LeftRear.xEast  sampleData.GPS_SparkFun_LeftRear.yNorth  sampleData.GPS_SparkFun_LeftRear.zUp]));
assert(isequal(rearRight,[sampleData.GPS_SparkFun_RightRear.xEast sampleData.GPS_SparkFun_RightRear.yNorth sampleData.GPS_SparkFun_RightRear.zUp]));
assert(isequal(qualityMode,6*ones(20,1)));

%% TEST cases: figure numbers start with 2
% TEST case: the quality is that of the worst antenna at each time
sampleData.GPS_SparkFun_LeftRear.DGPS_mode(4) = 2;
[~, ~, ~, qualityMode] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
assert(qualityMode(4)==2 && all(qualityMode([1:3 5:20])==6));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
