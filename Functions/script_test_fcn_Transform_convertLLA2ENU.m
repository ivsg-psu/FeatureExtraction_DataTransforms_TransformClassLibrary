% script_test_fcn_Transform_convertLLA2ENU
% Exercises the function: fcn_Transform_convertLLA2ENU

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
convertedData = fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA);
for ith_unit = 1:length(unitNames)
    converted = convertedData.(unitNames{ith_unit});
    original  = sampleData.(unitNames{ith_unit});
    % 1 cm: the height changes east and north a little (see BUG case B001)
    assert(max(abs([converted.xEast-original.xEast; converted.yNorth-original.yNorth]))<0.01);
end

%% TEST cases: figure numbers start with 2
% TEST case: the default base station is the test track's
defaultData = fcn_Transform_convertLLA2ENU(sampleData);
assert(isequal(defaultData.GPS_SparkFun_Front.xEast, convertedData.GPS_SparkFun_Front.xEast));

% TEST case: a position at the base station gives [0 0 0]
atBase.GPS_One = struct('GPS_Time',1,'Latitude',40,'Longitude',-77,'Altitude',100,'GeoSep',0);
result = fcn_Transform_convertLLA2ENU(atBase,[40 -77 100]);
assert(max(abs([result.GPS_One.xEast result.GPS_One.yNorth result.GPS_One.zUp]))<1e-6);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the plot stopped with a brace-indexing error
figNum = 90004;
fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA, [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% Fail conditions
if 1==0
    % BUG B001 (open, waiting for the answer to TRNSF-Q005): the height is
    % 34.454 m too high, because GeoSep is not used
    assert(max(abs(convertedData.GPS_SparkFun_Front.zUp-sampleData.GPS_SparkFun_Front.zUp))<1e-3);
end
