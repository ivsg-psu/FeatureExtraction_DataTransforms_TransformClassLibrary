% script_test_fcn_Transform_findMatchingSensors
% Exercises the function: fcn_Transform_findMatchingSensors

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

sensors = struct('GPS_Front',1,'Diag_gps_Left',2,'Lidar',3);

%% DEMO cases: figure numbers start with 1
% DEMO case: sensors whose names contain 'GPS', in capitals or not
names = fcn_Transform_findMatchingSensors(sensors, 'GPS');
assert(isequal(names,{'GPS_Front';'Diag_gps_Left'}));

%% TEST cases: figure numbers start with 2
% TEST case: no match, and an empty name, which matches all
assert(isempty(fcn_Transform_findMatchingSensors(sensors, 'Camera')));
assert(length(fcn_Transform_findMatchingSensors(sensors, ''))==3);

%% Fast Mode Tests: figure numbers start with 8
assert(length(fcn_Transform_findMatchingSensors(sensors, 'GPS', -1))==2);

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
