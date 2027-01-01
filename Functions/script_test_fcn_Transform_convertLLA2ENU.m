% script_test_fcn_Transform_convertLLA2ENU
% Exercises the function: fcn_Transform_convertLLA2ENU
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added a fast mode case: FigNum = -1 makes no figure
% - Added BUG cases for B013 to B018, where they concern this function

% TO-DO:
% (none)

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive;
unitNames = {'GPS_SparkFun_Front','GPS_SparkFun_LeftRear','GPS_SparkFun_RightRear'};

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

%% DEMO case: ENU positions of all GPS units
figNum = 10001;
titleString = 'DEMO case: ENU positions of all GPS units';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

baseStationLLA = truth.ref_baseStationLLA; % [latitude longitude height], in degrees and meters above the WGS84 ellipsoid
convertedData = fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA);

% For automatic testing only: check the results
for ith_unit = 1:length(unitNames)
    converted = convertedData.(unitNames{ith_unit});
    original  = sampleData.(unitNames{ith_unit});
    assert(max(abs([converted.xEast-original.xEast; converted.yNorth-original.yNorth; converted.zUp-original.zUp]))<1e-6);
end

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

%% TEST case: the default base station is the test track's
figNum = 20001;
titleString = 'TEST case: the default base station is the test track''s';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

defaultData = fcn_Transform_convertLLA2ENU(sampleData);
assert(isequal(defaultData.GPS_SparkFun_Front.xEast, convertedData.GPS_SparkFun_Front.xEast));

%% TEST case: a position at the base station gives [0 0 0]
figNum = 20002;
titleString = 'TEST case: a position at the base station gives [0 0 0]';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

atBase.GPS_One = struct('GPS_Time',1,'Latitude',40,'Longitude',-77,'Altitude',134,'GeoSep',-34);
result = fcn_Transform_convertLLA2ENU(atBase,[40 -77 100]);
assert(max(abs([result.GPS_One.xEast result.GPS_One.yNorth result.GPS_One.zUp]))<1e-6);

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

%% FAST mode: FigNum = -1 makes no figure
figNum = 80001;
titleString = 'FAST mode: FigNum = -1 makes no figure';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

numFiguresBefore = length(findall(groot,'Type','figure'));
fastData = fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA, [], -1);
assert(isequal(fastData,convertedData));
assert(length(findall(groot,'Type','figure'))==numFiguresBefore);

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

%% BUG case: the plot stopped with a brace-indexing error
figNum = 90004;
titleString = 'BUG case: the plot stopped with a brace-indexing error';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA, [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% BUG case: heights were 34.454 m too high (B001)
figNum = 90001;
titleString = 'BUG case: heights were 34.454 m too high (B001)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Heights were 34.454 m too high, because GeoSep was not used. The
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

%% BUG case: a second plot in the same figure drew over the first (B017)
figNum = 90002;
titleString = 'BUG case: a second plot in the same figure drew over the first (B017)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_call = 1:2
    printedText = evalc('fcn_Transform_convertLLA2ENU(sampleData, baseStationLLA, [], figNum);');
end
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(length(findall(figHandle,'Type','scatter'))==3);
assert(isempty(printedText));

%% Fail conditions
if 1==0
    % (none written)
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
