% script_test_fcn_Transform_CalculateTransformation_RearRightGPSToENU
% Exercises the function: fcn_Transform_CalculateTransformation_RearRightGPSToENU

% REVISION HISTORY:
%
% 2024_11_05 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Uses made-up antenna positions, so DataClean and raw data are not needed
% - Added checks against the known answers
% - Renamed from script_test_fcn_Transform_RearRightGPSToENU

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: a vehicle pointing north
front     = [100 203 5]; % ENU positions of the three antennas, in meters
rearLeft  = [ 99 200 5];
rearRight = [101 200 5];
M_GPSToENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front, rearLeft, rearRight);
% The antenna frame starts at the rear right antenna; its x-axis points
% forward (north) and its y-axis points left (west)
assert(max(abs(transform(M_GPSToENU,[0 0 0; 1 0 0; 0 1 0; 0 0 1])-[101 200 5; 101 201 5; 100 200 5; 101 200 6]),[],'all')<1e-12);

% DEMO case: with a plot
figNum = 10001;
fcn_Transform_CalculateTransformation_RearRightGPSToENU(front, rearLeft, rearRight, [], figNum);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

%% TEST cases: figure numbers start with 2
% TEST case: the other antennas come out at their places on the vehicle
[sampleData, truth] = fcn_Transform_fillSampleDrive;
[front, rearLeft, rearRight] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
for ith_row = 1:size(front,1)
    M_GPSToENU = fcn_Transform_CalculateTransformation_RearRightGPSToENU(front(ith_row,:), rearLeft(ith_row,:), rearRight(ith_row,:));
    assert(max(abs(transform(M_GPSToENU,[2.8 0.75 0; 0 1.5 0])-[front(ith_row,:); rearLeft(ith_row,:)]),[],'all')<1e-9);
end

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % (none written)
end
