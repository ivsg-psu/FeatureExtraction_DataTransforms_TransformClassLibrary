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
% DEMO case: ENU positions of all GPS units
baseStationLLA = truth.ref_baseStationLLA; % [latitude longitude height], in degrees and meters above the WGS84 ellipsoid
convertedData = fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA);
for ith_unit = 1:length(unitNames)
    converted = convertedData.(unitNames{ith_unit});
    original  = sampleData.(unitNames{ith_unit});
    assert(max(abs([converted.xEast-original.xEast; converted.yNorth-original.yNorth; converted.zUp-original.zUp]))<1e-6);
end

%% TEST cases: figure numbers start with 2
% TEST case: the default base station is the test track's
defaultData = fcn_Transform_convertLLA2ENU(sampleData);
assert(isequal(defaultData.GPS_SparkFun_Front.xEast, convertedData.GPS_SparkFun_Front.xEast));

% TEST case: a position at the base station gives [0 0 0]
atBase.GPS_One = struct('GPS_Time',1,'Latitude',40,'Longitude',-77,'Altitude',134,'GeoSep',-34);
result = fcn_Transform_convertLLA2ENU(atBase,[40 -77 100]);
assert(max(abs([result.GPS_One.xEast result.GPS_One.yNorth result.GPS_One.zUp]))<1e-6);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the plot stopped with a brace-indexing error
figNum = 90004;
fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA, [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

% BUG B001: heights were 34.454 m too high, because GeoSep was not used. The
% DEMO case above checks them; the check on recorded data, for this function
% too, is in script_test_fcn_Transform_fillGPSENUFields

% A unit without GeoSep stops, and is not converted with another formula
errorID = '';
try
    fcn_Transform_convertLLA2ENU(struct('GPS_One',rmfield(atBase.GPS_One,'GeoSep')));
catch ME
    errorID = ME.identifier;
end
assert(strcmp(errorID,'fcn_Transform_convertAltitudeToEllipsoidHeight:missingGeoSep'));

%% Fail conditions
if 1==0
    % (none written)
end
