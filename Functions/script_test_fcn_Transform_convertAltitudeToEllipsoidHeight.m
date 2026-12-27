% script_test_fcn_Transform_convertAltitudeToEllipsoidHeight
% Exercises the function: fcn_Transform_convertAltitudeToEllipsoidHeight

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

errorStart = 'fcn_Transform_convertAltitudeToEllipsoidHeight:';

%% DEMO cases: figure numbers start with 1
% DEMO case: two positions at the test track
gpsUnit.Latitude  = [40.8632; 40.8633];  % degrees
gpsUnit.Longitude = [-77.8329; -77.8330];
gpsUnit.Altitude  = [369.7; 370.1];      % meters above sea level
gpsUnit.GeoSep    = [-34.454; -34.454];  % meters; negative in the contiguous US
lastwarn('');
ellipsoidHeight = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit);
assert(max(abs(ellipsoidHeight-[335.246; 335.646]))<1e-9);
assert(isempty(lastwarn));

%% TEST cases: figure numbers start with 2
% TEST case: a single GeoSep value is used for all rows
oneValue = gpsUnit;
oneValue.GeoSep = -34.454;
assert(isequal(fcn_Transform_convertAltitudeToEllipsoidHeight(oneValue),ellipsoidHeight));

% TEST case: GeoSep missing, empty, all NaN, or of the wrong length: error
badUnits = {rmfield(gpsUnit,'GeoSep'), gpsUnit, gpsUnit, gpsUnit};
badUnits{2}.GeoSep = [];
badUnits{3}.GeoSep = [NaN; NaN];
badUnits{4}.GeoSep = [-34; -34; -34];
expectedErrors = {'missingGeoSep','missingGeoSep','allNaNGeoSep','badGeoSepSize'};
for ith_bad = 1:length(badUnits)
    errorID = '';
    try
        fcn_Transform_convertAltitudeToEllipsoidHeight(badUnits{ith_bad});
    catch ME
        errorID = ME.identifier;
    end
    assert(strcmp(errorID,[errorStart expectedErrors{ith_bad}]));
end

% TEST case: a NaN in one row: warning, and NaN in that row only
someNaN = gpsUnit;
someNaN.GeoSep(2) = NaN;
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(someNaN);
[~, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'someNaNGeoSep']));
assert(isequal(isnan(result),[false;true]));

% TEST case: zero: warning, and the altitude is used as it is
zeroGeoSep = gpsUnit;
zeroGeoSep.GeoSep = [0;0];
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(zeroGeoSep, UnitName='GPS_Hemisphere');
[warningText, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'zeroGeoSep']));
assert(startsWith(warningText,'GPS_Hemisphere'));
assert(isequal(result,gpsUnit.Altitude));

% TEST case: positive in Pennsylvania: warning, and the formula stays the same
wrongSign = gpsUnit;
wrongSign.GeoSep = -gpsUnit.GeoSep;
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(wrongSign);
[~, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'positiveGeoSep']));
assert(max(abs(result-(gpsUnit.Altitude+34.454)))<1e-9);

% TEST case: positive in Germany, where that is right: no warning
wrongSign.Latitude  = [48; 48];
wrongSign.Longitude = [11; 11];
lastwarn('');
fcn_Transform_convertAltitudeToEllipsoidHeight(wrongSign);
assert(isempty(lastwarn));

%% Fast Mode Tests: figure numbers start with 8
% (none: the checks always run, because a wrong height is not visible)

%% BUG cases
% BUG B001: GPS heights were off, by different amounts in two functions. The
% check on recorded data is in script_test_fcn_Transform_fillGPSENUFields

%% Fail conditions
if 1==0
    % No GeoSep
    fcn_Transform_convertAltitudeToEllipsoidHeight(rmfield(gpsUnit,'GeoSep'));
end
