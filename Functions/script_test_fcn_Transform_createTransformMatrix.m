% script_test_fcn_Transform_createTransformMatrix
% Exercises the function: fcn_Transform_createTransformMatrix

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a pose at [1 2 3], turned 90 degrees to the left
pose = [1 2 3 0 0 pi/2]; % [x y z roll pitch yaw], in meters and radians
M_transform = fcn_Transform_createTransformMatrix(pose);
assert(max(abs(M_transform-[0 -1 0 1; 1 0 0 2; 0 0 1 3; 0 0 0 1]),[],'all')<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: it agrees with fcn_Transform_CreateTransformationMatrix
pose = [4 5 6 0.1 -0.2 2.5];
M_other = fcn_Transform_CreateTransformationMatrix(pose(1:3),pose(4),pose(5),pose(6));
assert(max(abs(fcn_Transform_createTransformMatrix(pose)-tform(M_other)),[],'all')<1e-12);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
