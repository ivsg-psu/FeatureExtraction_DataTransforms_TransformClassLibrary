% script_test_fcn_Transform_pullDataFromFieldAcrossAllSensors
% Exercises the function: fcn_Transform_pullDataFromFieldAcrossAllSensors

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

sensors.GPS_A  = struct('GPS_Time',[1;2;3],'Speed',[7;8;9]);
sensors.GPS_B  = struct('GPS_Time',[4;5]);
sensors.Lidar  = struct('GPS_Time',6);

%% DEMO cases: figure numbers start with 1
% DEMO case: one field, from every sensor whose name contains 'GPS'
[values, names] = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'GPS');
assert(isequal(values,{[1;2;3],[4;5]}));
assert(isequal(names,{'GPS_A';'GPS_B'}));

%% TEST cases: figure numbers start with 2
% TEST case: a sensor without the field gives an empty entry
values = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'Speed', 'GPS');
assert(isequal(values{1},[7;8;9]) && isempty(values{2}));

% TEST case: first and last entries
values = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'GPS', 'first_row');
assert(isequal(values,{1,4}));
values = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'GPS', 'last_row');
assert(isequal(values,{3,5}));

% TEST case: no sensor with that name
[values, names] = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'Camera');
assert(isempty(values{1}) && isempty(names));

%% Fast Mode Tests: figure numbers start with 8
values = fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'GPS', [], [], -1);
assert(isequal(values,{[1;2;3],[4;5]}));

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    fcn_Transform_pullDataFromFieldAcrossAllSensors(sensors, 'GPS_Time', 'GPS', 'middle_row');
end
