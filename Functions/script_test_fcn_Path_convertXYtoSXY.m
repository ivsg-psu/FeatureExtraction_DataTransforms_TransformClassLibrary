% script_test_fcn_Path_convertXYtoSXY
% Exercises the function: fcn_Path_convertXYtoSXY

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: distances along a path with a 3-4-5 corner
X = [0; 3; 3]; % meters
Y = [0; 4; 6];
pathSXY = fcn_Path_convertXYtoSXY(X, Y);
assert(isequal(pathSXY,[0 0 0; 5 3 4; 7 3 6]));

%% TEST cases: figure numbers start with 2
% TEST case: X and Y of different lengths are refused
flagFailed = false;
try
    fcn_Path_convertXYtoSXY([1;2],[1;2;3]);
catch
    flagFailed = true;
end
assert(flagFailed);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    fcn_Path_convertXYtoSXY([1;2],[1;2;3]);
end
