% script_test_fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem
% Exercises the function: fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses made-up antenna positions, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_Basis_GPSCoordinateSystem

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a vehicle pointing north
front     = [100 203 5]; % ENU positions of the three antennas, in meters
rearLeft  = [ 99 200 5];
rearRight = [101 200 5];
[xUnit, yUnit, zUnit] = fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem(front, rearLeft, rearRight);
assert(max(abs(xUnit-[0 1 0]))<1e-12);  % x is forward, which is north
assert(max(abs(yUnit-[-1 0 0]))<1e-12); % y is left, which is west
assert(max(abs(zUnit-[0 0 1]))<1e-12);  % z is up

% DEMO case: with a plot
figNum = 10001;
fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem(front, rearLeft, rearRight, [], [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% TEST cases: figure numbers start with 2
% TEST case: tilted antennas still give three perpendicular unit vectors
[xUnit, yUnit, zUnit] = fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem([3 1 0.4], [0 1.5 0.1], [0 0 0]);
basis = [xUnit; yUnit; zUnit];
assert(max(abs(basis*basis.'-eye(3)),[],'all')<1e-12);
assert(abs(det(basis)-1)<1e-12); % right-handed

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
