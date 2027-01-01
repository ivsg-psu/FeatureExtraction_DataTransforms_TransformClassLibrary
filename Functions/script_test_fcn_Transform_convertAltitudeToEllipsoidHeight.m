% script_test_fcn_Transform_convertAltitudeToEllipsoidHeight
% Exercises the function: fcn_Transform_convertAltitudeToEllipsoidHeight
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks

% TO-DO:
% (none)

%% Set up the workspace
close all

errorStart = 'fcn_Transform_convertAltitudeToEllipsoidHeight:';

%% Code demos start here
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%   _____                              ____   __    _____          _
%  |  __ \                            / __ \ / _|  / ____|        | |
%  | |  | | ___ _ __ ___   ___  ___  | |  | | |_  | |     ___   __| | ___
%  | |  | |/ _ \ '_ ` _ \ / _ \/ __| | |  | |  _| | |    / _ \ / _` |/ _ \
%  | |__| |  __/ | | | | | (_) \__ \ | |__| | |   | |___| (_) | (_| |  __/
%  |_____/ \___|_| |_| |_|\___/|___/  \____/|_|    \_____\___/ \__,_|\___|
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Demos%20Of%20Code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 1

close all;
fprintf(1,'Figure: 1XXXXXX: DEMO cases\n');

%% DEMO case: two positions at the test track
figNum = 10001;
titleString = 'DEMO case: two positions at the test track';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

gpsUnit.Latitude  = [40.8632; 40.8633];  % degrees
gpsUnit.Longitude = [-77.8329; -77.8330];
gpsUnit.Altitude  = [369.7; 370.1];      % meters above sea level
gpsUnit.GeoSep    = [-34.454; -34.454];  % meters; negative in the contiguous US
lastwarn('');
ellipsoidHeight = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit);

% For automatic testing only: check the results
assert(max(abs(ellipsoidHeight-[335.246; 335.646]))<1e-9);
assert(isempty(lastwarn));

%% Check assertions for basic path operations and function testing
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%                              _   _
%      /\                     | | (_)
%     /  \   ___ ___  ___ _ __| |_ _  ___  _ __  ___
%    / /\ \ / __/ __|/ _ \ '__| __| |/ _ \| '_ \/ __|
%   / ____ \\__ \__ \  __/ |  | |_| | (_) | | | \__ \
%  /_/    \_\___/___/\___|_|   \__|_|\___/|_| |_|___/
%
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Assertions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 2

close all;
fprintf(1,'Figure: 2XXXXXX: TEST cases\n');

%% TEST case: a single GeoSep value is used for all rows
figNum = 20001;
titleString = 'TEST case: a single GeoSep value is used for all rows';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

oneValue = gpsUnit;
oneValue.GeoSep = -34.454;
assert(isequal(fcn_Transform_convertAltitudeToEllipsoidHeight(oneValue),ellipsoidHeight));

%% TEST case: GeoSep missing, empty, all NaN, or of the wrong length: error
figNum = 20002;
titleString = 'TEST case: GeoSep missing, empty, all NaN, or of the wrong length: error';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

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

%% TEST case: a NaN in one row: warning, and NaN in that row only
figNum = 20003;
titleString = 'TEST case: a NaN in one row: warning, and NaN in that row only';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

someNaN = gpsUnit;
someNaN.GeoSep(2) = NaN;
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(someNaN);
[~, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'someNaNGeoSep']));
assert(isequal(isnan(result),[false;true]));

%% TEST case: zero: warning, and the altitude is used as it is
figNum = 20004;
titleString = 'TEST case: zero: warning, and the altitude is used as it is';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

zeroGeoSep = gpsUnit;
zeroGeoSep.GeoSep = [0;0];
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(zeroGeoSep, UnitName='GPS_Hemisphere');
[warningText, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'zeroGeoSep']));
assert(startsWith(warningText,'GPS_Hemisphere'));
assert(isequal(result,gpsUnit.Altitude));

%% TEST case: positive in Pennsylvania: warning, and the formula stays the same
figNum = 20005;
titleString = 'TEST case: positive in Pennsylvania: warning, and the formula stays the same';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

wrongSign = gpsUnit;
wrongSign.GeoSep = -gpsUnit.GeoSep;
lastwarn('');
result = fcn_Transform_convertAltitudeToEllipsoidHeight(wrongSign);
[~, warningID] = lastwarn;
assert(strcmp(warningID,[errorStart 'positiveGeoSep']));
assert(max(abs(result-(gpsUnit.Altitude+34.454)))<1e-9);

%% TEST case: positive in Germany, where that is right: no warning
figNum = 20006;
titleString = 'TEST case: positive in Germany, where that is right: no warning';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

wrongSign.Latitude  = [48; 48];
wrongSign.Longitude = [11; 11];
lastwarn('');
fcn_Transform_convertAltitudeToEllipsoidHeight(wrongSign);
assert(isempty(lastwarn));

%% Fast Mode Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ______        _     __  __           _        _______        _
% |  ____|      | |   |  \/  |         | |      |__   __|      | |
% | |__ __ _ ___| |_  | \  / | ___   __| | ___     | | ___  ___| |_ ___
% |  __/ _` / __| __| | |\/| |/ _ \ / _` |/ _ \    | |/ _ \/ __| __/ __|
% | | | (_| \__ \ |_  | |  | | (_) | (_| |  __/    | |  __/\__ \ |_\__ \
% |_|  \__,_|___/\__| |_|  |_|\___/ \__,_|\___|    |_|\___||___/\__|___/
%
%
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Fast%20Mode%20Tests
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Figures start with 8

close all;
fprintf(1,'Figure: 8XXXXXX: FAST mode cases\n');

% (none: the checks always run, because a wrong height is not visible)

%% BUG cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
%  ____  _    _  _____
% |  _ \| |  | |/ ____|
% | |_) | |  | | |  __    ___ __ _ ___  ___  ___
% |  _ <| |  | | | |_ |  / __/ _` / __|/ _ \/ __|
% | |_) | |__| | |__| | | (_| (_| \__ \  __/\__ \
% |____/ \____/ \_____|  \___\__,_|___/\___||___/
%
% See: http://patorjk.com/software/taag/#p=display&v=0&f=Big&t=BUG%20cases
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% All bug case figures start with the number 9

%% BUG case: GPS heights were off (B001)
% GPS heights were off, by different amounts in two functions. The
% check on recorded data is in script_test_fcn_Transform_fillGPSENUFields

%% Fail conditions
if 1==0
    % No GeoSep
    fcn_Transform_convertAltitudeToEllipsoidHeight(rmfield(gpsUnit,'GeoSep'));
end

%% Functions follow
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   ______                _   _
%  |  ____|              | | (_)
%  | |__ _   _ _ __   ___| |_ _  ___  _ __  ___
%  |  __| | | | '_ \ / __| __| |/ _ \| '_ \/ __|
%  | |  | |_| | | | | (__| |_| | (_) | | | \__ \
%  |_|   \__,_|_| |_|\___|\__|_|\___/|_| |_|___/
%
% See: https://patorjk.com/software/taag/#p=display&f=Big&t=Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
