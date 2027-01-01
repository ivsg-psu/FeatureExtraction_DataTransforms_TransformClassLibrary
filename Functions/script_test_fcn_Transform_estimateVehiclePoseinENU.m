% script_test_fcn_Transform_estimateVehiclePoseinENU
% Exercises the function: fcn_Transform_estimateVehiclePoseinENU
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2023_06_29 by Aneesh Batchu
% - wrote the code originally
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - rewrote and renamed the code
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses the made-up sample drive, so DataClean and raw data are not needed
% - Added checks against the known answers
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
[front, rearLeft, rearRight] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin;
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;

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

%% DEMO case: the pose of the vehicle along a drive
figNum = 10001;
titleString = 'DEMO case: the pose of the vehicle along a drive';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% front, rearLeft, rearRight: ENU positions of the antennas, one row per time
% antennaOffset: the rear right antenna in the vehicle frame, in meters
% M_GPSToVehicle: 4x4 calibration matrix
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);

% For automatic testing only: check the results
assert(isequal(size(vehiclePose),[20 6]));
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-9);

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

%% TEST case: the matrices and the steps between them agree with the poses
figNum = 20001;
titleString = 'TEST case: the matrices and the steps between them agree with the poses';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

[vehiclePose, matrices, steps] = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(max(abs(matrices{3}(1:3,4).'-vehiclePose(3,1:3)))<1e-9);
assert(length(steps)==19);
assert(max(abs(matrices{4}*steps{3}-matrices{3}),[],'all')<1e-9);

%% TEST case: a row with a missing position gives a NaN pose, and only there
figNum = 20002;
titleString = 'TEST case: a row with a missing position gives a NaN pose, and only there';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

frontWithGap = front;
frontWithGap(5,:) = NaN;
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(frontWithGap, rearLeft, rearRight, antennaOffset, M_GPSToVehicle);
assert(isequal(find(any(isnan(vehiclePose),2)),5));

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
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle, [], -1);
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-9);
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

%% BUG case: the function stopped with only its 3 required inputs
figNum = 90001;
titleString = 'BUG case: the function stopped with only its 3 required inputs';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

% With only the 3 required inputs, the function stopped. The default puts
% the vehicle origin at the rear right antenna.
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight);
assert(max(abs(vehiclePose(:,1:3)-rearRight),[],'all')<1e-9);

%% BUG case: the base station input was used as the figure number
figNum = 90005;
titleString = 'BUG case: the base station input was used as the figure number';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

otherBase = [41 -78 300];
fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle, [], figNum, otherBase);
plotted  = findall(findall(groot,'Type','figure','Number',figNum),'Type','scatter');
expected = enu2lla(truth.VehiclePose(1,1:3), otherBase, 'ellipsoid');
assert(abs(plotted(1).LatitudeData(1)-expected(1))<1e-9);

%% BUG case: each plot starts clean (B017)
figNum = 90002;
titleString = 'BUG case: each plot starts clean (B017)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_call = 1:2
    printedText = evalc('fcn_Transform_estimateVehiclePoseinENU(front, rearLeft, rearRight, antennaOffset, M_GPSToVehicle, [], figNum);');
end
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(length(findall(figHandle,'Type','scatter'))==1);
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
