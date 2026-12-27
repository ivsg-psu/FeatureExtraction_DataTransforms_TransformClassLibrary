% script_test_fcn_Transform_CalculateAnglesofRotation
% Exercises the function: fcn_Transform_CalculateAnglesofRotation

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a vehicle turned 30 degrees to the left
matrix = [cosd(30) -sind(30) 0 5; sind(30) cosd(30) 0 6; 0 0 1 7; 0 0 0 1]; % 4x4 transform
[roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(matrix); % in radians
assert(max(abs([roll pitch yaw]-[0 0 pi/6]))<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: roll, pitch and yaw together, from a matrix written out here
angles = [0.1 -0.2 2.5];
rotX = [1 0 0; 0 cos(angles(1)) -sin(angles(1)); 0 sin(angles(1)) cos(angles(1))];
rotY = [cos(angles(2)) 0 sin(angles(2)); 0 1 0; -sin(angles(2)) 0 cos(angles(2))];
rotZ = [cos(angles(3)) -sin(angles(3)) 0; sin(angles(3)) cos(angles(3)) 0; 0 0 1];
matrix = [rotZ*rotY*rotX [1;2;3]; 0 0 0 1];
[roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(matrix);
assert(max(abs([roll pitch yaw]-angles))<1e-12);

% TEST case: an se3 object gives the same angles
[roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(se3(matrix));
assert(max(abs([roll pitch yaw]-angles))<1e-12);

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: the figure number input stopped with an index error
figNum = 90001;
[~, ~, yaw] = fcn_Transform_CalculateAnglesofRotation(matrix,[],figNum);
assert(abs(yaw-angles(3))<1e-12);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% Fail conditions
if 1==0
    % (none written)
end
