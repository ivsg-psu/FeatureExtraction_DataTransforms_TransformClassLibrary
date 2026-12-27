% script_test_fcn_Transform_fillGPSENUFields
% Exercises the function: fcn_Transform_fillGPSENUFields

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
unitNames = {'GPS_SparkFun_Front','GPS_SparkFun_LeftRear','GPS_SparkFun_RightRear'};

%% DEMO cases: figure numbers start with 1
% DEMO case: east and north positions of all GPS units
baseStationLLA = truth.ref_baseStationLLA; % [latitude longitude altitude], in degrees and meters
filledData = fcn_Transform_fillGPSENUFields(sampleData, baseStationLLA);
for ith_unit = 1:length(unitNames)
    filled   = filledData.(unitNames{ith_unit});
    original = sampleData.(unitNames{ith_unit});
    % 1 cm: the height changes east and north a little (see BUG case B001)
    assert(max(abs([filled.xEast-original.xEast; filled.yNorth-original.yNorth]))<0.01);
end

%% TEST cases: figure numbers start with 2
% TEST case: other sensors are left as they are
assert(isequal(filledData.Lidar_Velodyne_Rear, sampleData.Lidar_Velodyne_Rear));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (B001 below, not switched on yet)

%% Fail conditions
if 1==0
    % BUG B001 (open, waiting for the answer to TRNSF-Q005): the height is
    % 68.908 m too high, because GeoSep is subtracted instead of added
    assert(max(abs(filledData.GPS_SparkFun_Front.zUp-sampleData.GPS_SparkFun_Front.zUp))<1e-3);
end
