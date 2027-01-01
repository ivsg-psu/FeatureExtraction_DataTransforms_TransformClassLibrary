% script_test_fcn_Transform_CalculateAngleBetweenVectors
% Exercises the function: fcn_Transform_CalculateAngleBetweenVectors
%
% IVSG template: test script v1.3 (2026-12-28)

% REVISION HISTORY:
%
% 2024_04_20 by Xinyu Cao, xfc5113@psu.edu
% - wrote the code originally
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Added checks of the values; before, the script only printed them
% - Renamed from script_fcn_Transform_CalculateAngleBetweenVectors
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and case numbers as in template v1.11; same checks
% - Added a fast mode case: FigNum = -1 makes no figure
% - Added BUG cases for B013 to B018, where they concern this function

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

%% DEMO case: the angle between two vectors 60 degrees apart
figNum = 10002;
titleString = 'DEMO case: the angle between two vectors 60 degrees apart';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

vector1 = [1 0 0];
vector2 = [1 sqrt(3) 0];
angle = fcn_Transform_CalculateAngleBetweenVectors(vector1, vector2); % in radians

% For automatic testing only: check the results
assert(abs(rad2deg(angle)-60)<1e-10);

%% DEMO case: with a plot
figNum = 10001;
titleString = 'DEMO case: with a plot';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

angle = fcn_Transform_CalculateAngleBetweenVectors(vector1, vector2, figNum);

% For automatic testing only: check the results
assert(abs(rad2deg(angle)-60)<1e-10);
assert(~isempty(findall(groot,'Type','figure','Number',figNum)));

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

%% TEST case: same direction, opposite direction, and 120 degrees
figNum = 20001;
titleString = 'TEST case: same direction, opposite direction, and 120 degrees';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

assert(fcn_Transform_CalculateAngleBetweenVectors([1 0 1],[1 0 1])<1e-7);
assert(abs(fcn_Transform_CalculateAngleBetweenVectors([1 0 1],[-1 0 -1])-pi)<1e-7);
assert(abs(rad2deg(fcn_Transform_CalculateAngleBetweenVectors([-1 sqrt(3) 0],[1 0 0]))-120)<1e-10);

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

%% FAST mode: FigNum = -1 makes no figure
figNum = 80001;
titleString = 'FAST mode: FigNum = -1 makes no figure';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

numFiguresBefore = length(findall(groot,'Type','figure'));
angle = fcn_Transform_CalculateAngleBetweenVectors([1 0 0], [1 sqrt(3) 0], -1);
assert(abs(rad2deg(angle)-60)<1e-10);
assert(length(findall(groot,'Type','figure'))==numFiguresBefore);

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

%% BUG case: N x 3 inputs gave 3 wrong angles, one per column, instead of N
figNum = 90001;
titleString = 'BUG case: N x 3 inputs gave 3 wrong angles, one per column, instead of N';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

angles = fcn_Transform_CalculateAngleBetweenVectors([1 0 0; 0 1 0; 0 0 1; 1 0 0],[0 1 0; 0 1 0; 0 0 -2; 1 1 0]);
assert(isequal(size(angles),[4 1]));
assert(all(abs(rad2deg(angles)-[90; 0; 180; 45])<1e-6));

%% BUG case: rounding could make the angle a complex number
figNum = 90002;
titleString = 'BUG case: rounding could make the angle a complex number';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

rng(1);
vectors = rand(1000,3);
assert(isreal(fcn_Transform_CalculateAngleBetweenVectors(vectors,vectors*3)));

%% BUG case: a second plot in the same figure drew over the first (B017)
figNum = 90003;
titleString = 'BUG case: a second plot in the same figure drew over the first (B017)';
fprintf(1,'Figure %.0f: %s\n',figNum, titleString);

for ith_call = 1:2
    printedText = evalc('fcn_Transform_CalculateAngleBetweenVectors([1 0 0; 0 1 0], [0 1 0; 0 0 1], figNum);');
end
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(length(findall(figHandle,'Type','quiver'))==2);
assert(isempty(printedText));

%% Fail conditions
if 1==0
    % (none written)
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
