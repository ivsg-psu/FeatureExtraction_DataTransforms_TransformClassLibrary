% script_test_fcn_Transform_transformLiDARToVehicle
% Exercises the function: fcn_Transform_transformLiDARToVehicle
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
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

%% DEMO case: a LiDAR 1 m behind the rear right antenna, turned half around
figNum = 10001;
titleString = 'DEMO case: a LiDAR 1 m behind the rear right antenna, turned half around';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

scans = {[2 0 0 77]};                                     % one scan: [x y z intensity]
antennaOffset  = [-0.65 -0.75 1.68];                      % antenna in the vehicle frame, meters
M_GPSToVehicle = eye(4);                                  % antenna axes parallel to the vehicle's
M_LidarToGPS   = [-1 0 0 -1; 0 -1 0 0; 0 0 1 0; 0 0 0 1]; % LiDAR frame to antenna frame
scansVehicle = fcn_Transform_transformLiDARToVehicle(scans, antennaOffset, M_GPSToVehicle, M_LidarToGPS);

% For automatic testing only: check the results
assert(max(abs(scansVehicle{1}-[-3.65 -0.75 1.68 77]))<1e-12);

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

%% TEST case: a structure comes back as a structure; an empty scan stays empty
figNum = 20001;
titleString = 'TEST case: a structure comes back as a structure; an empty scan stays empty';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

lidar.PointCloud = {scans{1}; []};
lidar.Seq = [1;2];
result = fcn_Transform_transformLiDARToVehicle(lidar, antennaOffset, M_GPSToVehicle, M_LidarToGPS);
assert(isequal(result.PointCloud{1},scansVehicle{1}) && isempty(result.PointCloud{2}));
assert(isequal(result.Seq,[1;2]));

%% TEST case: a LiDAR-to-vehicle matrix given directly
figNum = 20002;
titleString = 'TEST case: a LiDAR-to-vehicle matrix given directly';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

result = fcn_Transform_transformLiDARToVehicle(scans, [], [], [], 'flag_compute', 0, 'T_LV_corrected', [eye(3) [1;2;3]; 0 0 0 1]);
assert(max(abs(result{1}-[3 2 3 77]))<1e-12);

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


%% BUG case: scans given as a row of cells stopped the function (B014)
figNum = 90001;
titleString = 'BUG case: scans given as a row of cells stopped the function (B014)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

result = fcn_Transform_transformLiDARToVehicle([scans scans], antennaOffset, M_GPSToVehicle, M_LidarToGPS);
assert(isequal(result,[scansVehicle scansVehicle])); % the same shape as the input

%% Fail conditions
if 1==0
    % Numbers instead of a cell array or a structure
    fcn_Transform_transformLiDARToVehicle([1 2 3], antennaOffset, M_GPSToVehicle, M_LidarToGPS);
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
