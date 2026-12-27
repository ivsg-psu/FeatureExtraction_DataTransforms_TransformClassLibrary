% script_test_fcn_Transform_CreateTransformationMatrix
% Exercises the function: fcn_Transform_CreateTransformationMatrix

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: move by [1 2 3] and turn 90 degrees about the z-axis
translation = [1 2 3]; % meters, as [x y z]
xAngle = 0;            % radians, about the x-axis
yAngle = 0;            % radians, about the y-axis
zAngle = pi/2;         % radians, about the z-axis
M_transform = fcn_Transform_CreateTransformationMatrix(translation, xAngle, yAngle, zAngle);
assert(max(abs(transform(M_transform,[1 0 0])-[1 3 3]))<1e-12);

%% TEST cases: figure numbers start with 2
% TEST case: the angles come back out, in the same order
M_transform = fcn_Transform_CreateTransformationMatrix([0 0 0], 0.1, -0.2, 2.5);
[roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(M_transform);
assert(max(abs([roll pitch yaw]-[0.1 -0.2 2.5]))<1e-12);

% TEST case: a wrong translation is refused
badInputs = {[1 2], 'abc', [1 NaN 3], [1;2;3]};
for ith_input = 1:length(badInputs)
    errorID = '';
    try
        fcn_Transform_CreateTransformationMatrix(badInputs{ith_input},0,0,0);
    catch ME
        errorID = ME.identifier;
    end
    assert(strcmp(errorID,'fcn_Transform_CreateTransformationMatrix:badTranslation'));
end

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % Translation with 2 columns
    fcn_Transform_CreateTransformationMatrix([1 2],0,0,0);
end
