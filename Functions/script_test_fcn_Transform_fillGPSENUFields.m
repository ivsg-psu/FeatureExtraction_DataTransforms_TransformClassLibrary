% script_test_fcn_Transform_fillGPSENUFields
% Exercises the function: fcn_Transform_fillGPSENUFields
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
% - added the check of the heights against a second receiver (BUG B001)
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks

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
filledData = fcn_Transform_fillGPSENUFields(sampleData, baseStationLLA);

% For automatic testing only: check the results
for ith_unit = 1:length(unitNames)
    filled   = filledData.(unitNames{ith_unit});
    original = sampleData.(unitNames{ith_unit});
    assert(max(abs([filled.xEast-original.xEast; filled.yNorth-original.yNorth; filled.zUp-original.zUp]))<1e-6);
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

%% TEST case: other sensors are left as they are
figNum = 20001;
titleString = 'TEST case: other sensors are left as they are';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

assert(isequal(filledData.Lidar_Velodyne_Rear, sampleData.Lidar_Velodyne_Rear));

%% TEST case: a unit without GeoSep stops with an error that names the unit
figNum = 20002;
titleString = 'TEST case: a unit without GeoSep stops with an error that names the unit';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

noGeoSep = sampleData;
noGeoSep.GPS_SparkFun_LeftRear = rmfield(noGeoSep.GPS_SparkFun_LeftRear,'GeoSep');
errorMessage = '';
try
    fcn_Transform_fillGPSENUFields(noGeoSep, baseStationLLA);
catch ME
    errorMessage = ME.message;
end
assert(startsWith(errorMessage,'GPS_SparkFun_LeftRear has no GeoSep'));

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

% (none: the function has no fast mode)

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

%% BUG case: heights were off by 68.4 m (B001)
figNum = 90001;
titleString = 'BUG case: heights were off by 68.4 m (B001)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% Heights were off by 68.4 m here, and by 33.9 m in
% fcn_Transform_convertLLA2ENU. Checked on recorded data: 20 seconds of the
% mapping van at the test track, with two SparkFun receivers and, as an
% independent check, a Hemisphere receiver on the same van.
fprintf(1,'Loading the 20 s recording, 61 MB (a few seconds)...\n');
repoFolder = fileparts(fileparts(which('fcn_Transform_fillGPSENUFields')));
recording = load(fullfile(repoFolder,'Data','MappingVanRawData_Example_20s.mat'));
sparkFun.GPS_SparkFun_LeftRear_GGA  = recording.rawdata.GPS_SparkFun_LeftRear_GGA;
sparkFun.GPS_SparkFun_RightRear_GGA = recording.rawdata.GPS_SparkFun_RightRear_GGA;
byFill    = fcn_Transform_fillGPSENUFields(sparkFun, baseStationLLA);
byConvert = fcn_Transform_convertLLA2ENU(sparkFun, baseStationLLA);

% The Hemisphere's heights go straight to MATLAB's lla2enu, without this
% library's functions. Its GeoSep is empty of values (NaN), and its altitude
% fits a height above the ellipsoid.
hemisphere = recording.rawdata.GPS_Hemisphere_SensorPlatform;
hemisphereENU = lla2enu([hemisphere.Latitude hemisphere.Longitude hemisphere.Altitude], baseStationLLA, 'ellipsoid');

% Tolerance for the average height difference: 1 meter. Why:
% - Measured on 2026-12-27: the SparkFun antennas come out 0.51 m (left) and
%   0.50 m (right) lower than the Hemisphere. This is ASSUMED to be the
%   difference in mounting height; nobody has measured it on the van.
% - Points are compared with the nearest Hemisphere point, 0.7 to 0.8 m away
%   on average, so the slope of the ground adds a few centimeters.
% - A wrong use of GeoSep is off by 34 m or more, far outside 1 m.
heightTolerance = 1;

recordedUnits = fieldnames(sparkFun);
for ith_unit = 1:length(recordedUnits)
    fillENU    = [byFill.(recordedUnits{ith_unit}).xEast    byFill.(recordedUnits{ith_unit}).yNorth    byFill.(recordedUnits{ith_unit}).zUp];
    convertENU = [byConvert.(recordedUnits{ith_unit}).xEast byConvert.(recordedUnits{ith_unit}).yNorth byConvert.(recordedUnits{ith_unit}).zUp];
    % Both functions give the same positions
    assert(isequal(fillENU,convertENU));

    % Height difference to the nearest Hemisphere point, for every row
    heightDifference = zeros(size(fillENU,1),1);
    for ith_row = 1:size(fillENU,1)
        [~, nearest] = min(hypot(hemisphereENU(:,1)-fillENU(ith_row,1),hemisphereENU(:,2)-fillENU(ith_row,2)));
        heightDifference(ith_row) = fillENU(ith_row,3)-hemisphereENU(nearest,3);
    end
    fprintf(1,'%s: %.3f m from the Hemisphere, on average; largest %.3f m.\n',recordedUnits{ith_unit},mean(heightDifference),max(abs(heightDifference)));
    assert(abs(mean(heightDifference))<heightTolerance);
end

% The Hemisphere itself cannot be converted without a decision about GeoSep
errorID = '';
try
    fcn_Transform_fillGPSENUFields(struct('GPS_Hemisphere',hemisphere), baseStationLLA);
catch ME
    errorID = ME.identifier;
end
assert(strcmp(errorID,'fcn_Transform_convertAltitudeToEllipsoidHeight:allNaNGeoSep'));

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
