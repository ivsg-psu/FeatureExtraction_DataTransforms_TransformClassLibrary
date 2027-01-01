% script_test_fcn_Transform_CreateTransformationMatrix
% Exercises the function: fcn_Transform_CreateTransformationMatrix
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks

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

%% DEMO case: move by [1 2 3] and turn 90 degrees about the z-axis
figNum = 10001;
titleString = 'DEMO case: move by [1 2 3] and turn 90 degrees about the z-axis';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

translation = [1 2 3]; % meters, as [x y z]
xAngle = 0;            % radians, about the x-axis
yAngle = 0;            % radians, about the y-axis
zAngle = pi/2;         % radians, about the z-axis
M_transform = fcn_Transform_CreateTransformationMatrix(translation, xAngle, yAngle, zAngle);

% For automatic testing only: check the results
assert(max(abs(transform(M_transform,[1 0 0])-[1 3 3]))<1e-12);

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

%% TEST case: the angles come back out, in the same order
figNum = 20001;
titleString = 'TEST case: the angles come back out, in the same order';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

M_transform = fcn_Transform_CreateTransformationMatrix([0 0 0], 0.1, -0.2, 2.5);
[roll, pitch, yaw] = fcn_Transform_CalculateAnglesofRotation(M_transform);
assert(max(abs([roll pitch yaw]-[0.1 -0.2 2.5]))<1e-12);

%% TEST case: a wrong translation is refused
figNum = 20002;
titleString = 'TEST case: a wrong translation is refused';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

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

% (none)

%% Fail conditions
if 1==0
    % Translation with 2 columns
    fcn_Transform_CreateTransformationMatrix([1 2],0,0,0);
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
