% script_test_fcn_Transform_CalculateAngleBetweenVectors
% Exercises the function: fcn_Transform_CalculateAngleBetweenVectors

% REVISION HISTORY:
%
% 2024_04_20 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added checks of the values; before, the script only printed them
% - Renamed from script_fcn_Transform_CalculateAngleBetweenVectors

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: the angle between two vectors 60 degrees apart
vector1 = [1 0 0];
vector2 = [1 sqrt(3) 0];
angle = fcn_Transform_CalculateAngleBetweenVectors(vector1, vector2); % in radians
assert(abs(rad2deg(angle)-60)<1e-10);

% DEMO case: with a plot
figNum = 10001;
angle = fcn_Transform_CalculateAngleBetweenVectors(vector1, vector2, figNum);
assert(abs(rad2deg(angle)-60)<1e-10);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% TEST cases: figure numbers start with 2
% TEST case: same direction, opposite direction, and 120 degrees
assert(fcn_Transform_CalculateAngleBetweenVectors([1 0 1],[1 0 1])<1e-7);
assert(abs(fcn_Transform_CalculateAngleBetweenVectors([1 0 1],[-1 0 -1])-pi)<1e-7);
assert(abs(rad2deg(fcn_Transform_CalculateAngleBetweenVectors([-1 sqrt(3) 0],[1 0 0]))-120)<1e-10);

%% Fast Mode Tests: figure numbers start with 8
% (none: with 2 inputs the function already skips its checks)

%% BUG cases
% BUG: N x 3 inputs gave 3 wrong angles, one per column, instead of N
angles = fcn_Transform_CalculateAngleBetweenVectors([1 0 0; 0 1 0; 0 0 1; 1 0 0],[0 1 0; 0 1 0; 0 0 -2; 1 1 0]);
assert(isequal(size(angles),[4 1]));
assert(all(abs(rad2deg(angles)-[90; 0; 180; 45])<1e-6));

% BUG: rounding could make the angle a complex number
rng(1);
vectors = rand(1000,3);
assert(isreal(fcn_Transform_CalculateAngleBetweenVectors(vectors,vectors*3)));

%% Fail conditions
if 1==0
    % (none written)
end
