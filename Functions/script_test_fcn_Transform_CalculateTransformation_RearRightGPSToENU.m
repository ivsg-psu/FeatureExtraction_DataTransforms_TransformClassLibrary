% script_test_fcn_Transform_CalculateTransformation_RearRightGPSToENU
% Exercises the function: fcn_Transform_CalculateTransformation_RearRightGPSToENU
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses made-up antenna positions, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_RearRightGPSToENU
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added a fast mode case: FigNum = -1 makes no figure
% - Added BUG cases for B013 to B018, where they concern this function

% TO-DO:
% (none)

%% Set up the workspace
close all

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

%% DEMO case: a vehicle pointing north
figNum = 10002;
titleString = 'DEMO case: a vehicle pointing north';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

front     = [100 203 5]; % ENU positions of the three antennas, in meters
rearLeft  = [ 99 200 5];
rearRight = [101 200 5];
M_GPSToENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front, rearLeft, rearRight);

% For automatic testing only: check the results
% The antenna frame starts at the rear right antenna; its x-axis points
% forward (north) and its y-axis points left (west)
assert(max(abs(transform(M_GPSToENU,[0 0 0; 1 0 0; 0 1 0; 0 0 1])-[101 200 5; 101 201 5; 100 200 5; 101 200 6]),[],'all')<1e-12);

%% DEMO case: with a plot
figNum = 10001;
titleString = 'DEMO case: with a plot';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

fcn_Transform_CalculateTransformation_RearRightGPSToENU(front, rearLeft, rearRight, [], figNum);

% For automatic testing only: check the results
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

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

%% TEST case: the other antennas come out at their places on the vehicle
figNum = 20001;
titleString = 'TEST case: the other antennas come out at their places on the vehicle';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
for ith_row = 1:size(front,1)
    M_GPSToENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(ith_row,:), rearLeft(ith_row,:), rearRight(ith_row,:));
    assert(max(abs(transform(M_GPSToENU,[2.8 0.75 0; 0 1.5 0])-[front(ith_row,:); rearLeft(ith_row,:)]),[],'all')<1e-9);
end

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
M_plain = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(1,:), rearLeft(1,:), rearRight(1,:));
M_fast  = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(1,:), rearLeft(1,:), rearRight(1,:), [], -1);
assert(isequal(tform(M_fast),tform(M_plain)));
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


%% BUG case: a second plot in the same figure drew over the first (B017)
figNum = 90001;
titleString = 'BUG case: a second plot in the same figure drew over the first (B017)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_call = 1:2
    printedText = evalc('fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(1,:), rearLeft(1,:), rearRight(1,:), [], figNum);');
end
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(length(findall(figHandle,'Type','quiver'))==3);
assert(isempty(printedText));

%% BUG case: the debug print stopped the function (B016)
figNum = 90002;
titleString = 'BUG case: the debug print stopped the function (B016)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

oldChecks = getenv("MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS"); oldDebug = getenv("MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG");
setenv("MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS","1"); setenv("MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG","1");
printedText = '';
try
    printedText = evalc('fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(1,:), rearLeft(1,:), rearRight(1,:), 1);');
catch
end
setenv("MATLABFLAG_TRANSFORM_FLAG_CHECK_INPUTS",oldChecks); setenv("MATLABFLAG_TRANSFORM_FLAG_DO_DEBUG",oldDebug);
assert(contains(printedText,'STARTING function') && contains(printedText,'ENDING function'));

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
