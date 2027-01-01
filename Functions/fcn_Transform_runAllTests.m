function results = fcn_Transform_runAllTests(options)
% fcn_Transform_runAllTests
% Finds the test scripts of this repo, runs them one after another, and lists
% which passed and which stopped. The list is made by looking in the folders,
% so a new test script is included without any change here.
%
% FORMAT:
%
%      results = fcn_Transform_runAllTests(...
%          (NamePattern='script_test_*.m'))
%
% INPUTS:
%
%      (OPTIONAL INPUTS, as Name=Value)
%
%      NamePattern: which test scripts to run. Default is all of them.
%      Example: 'script_test_fcn_Transform_transform*.m'
%
% OUTPUTS:
%
%      results: a table with one row per test script: Name, FlagPassed,
%      Seconds, and Message (the error message, if it stopped)
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
%      results = fcn_Transform_runAllTests;
%      assert(all(results.FlagPassed))
%
%     See the script: script_test_fcn_Transform_runAllTests
%     for a full test suite.
%
% This function was written on 2026_12_27 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_runAllTests
%   % * Wrote the code originally
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

arguments
    options.NamePattern = 'script_test_*.m'
end

%% Debugging and Input checks
% (this function has no debug mode)

%% check input arguments?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____                   _
%  |_   _|                 | |
%    | |  _ __  _ __  _   _| |_ ___
%    | | | '_ \| '_ \| | | | __/ __|
%   _| |_| | | | |_) | |_| | |_\__ \
%  |_____|_| |_| .__/ \__,_|\__|___/
%              | |
%              |_|
% See: http://patorjk.com/software/taag/#p=display&f=Big&t=Inputs
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% (none: dir accepts any pattern; one that matches nothing gives an empty table)

%% Main code
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   __  __       _
%  |  \/  |     (_)
%  | \  / | __ _ _ _ __
%  | |\/| |/ _` | | '_ \
%  | |  | | (_| | | | | |
%  |_|  |_|\__,_|_|_| |_|
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
functionsFolder = fileparts(mfilename('fullpath'));
testFiles = dir(fullfile(functionsFolder,'**',options.NamePattern));
% The runner's own test calls the runner, so it is left out here
testFiles = testFiles(~strcmp({testFiles.name},'script_test_fcn_Transform_runAllTests.m'));

numTests = length(testFiles);
Name       = {testFiles.name}.';
FlagPassed = false(numTests,1);
Seconds    = zeros(numTests,1);
Message    = repmat({''},numTests,1);

fprintf(1,'Running %.0f test scripts (about 1 second each; those of the demo figures take longer)...\n',numTests);
for ith_test = 1:numTests
    startTime = tic;
    [~, testOutput, Message{ith_test}] = fcn_INTERNAL_runOneTest(fullfile(testFiles(ith_test).folder,testFiles(ith_test).name)); %#ok<ASGLU>
    Seconds(ith_test) = toc(startTime);
    FlagPassed(ith_test) = isempty(Message{ith_test});
    if FlagPassed(ith_test)
        fprintf(1,'  passed   %5.1f s  %s\n',Seconds(ith_test),Name{ith_test});
    else
        fprintf(1,'  STOPPED  %5.1f s  %s\n           %s\n',Seconds(ith_test),Name{ith_test},Message{ith_test});
    end
end
results = table(Name,FlagPassed,Seconds,Message);
fprintf(1,'%.0f of %.0f passed.\n',sum(FlagPassed),numTests);

%% Plot the results (for debugging)?
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   _____       _
%  |  __ \     | |
%  | |  | | ___| |__  _   _  __ _
%  | |  | |/ _ \ '_ \| | | |/ _` |
%  | |__| |  __/ |_) | |_| | (_| |
%  |_____/ \___|_.__/ \__,_|\__, |
%                            __/ |
%                           |___/
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% (nothing to plot)

end % Ends main function

%% Functions follow

%% fcn_INTERNAL_runOneTest
function [flagPassed, testOutput, message] = fcn_INTERNAL_runOneTest(testPath)
% Runs one script and catches its error, if any. Its printed output is kept
% out of the list. The folder is put back, and the figures it made are closed.
figuresBefore = findall(groot,'Type','figure');
folderBefore  = pwd;
message = '';
testOutput = '';
try
    testOutput = evalc('fcn_INTERNAL_runInOwnWorkspace(testPath)');
catch ME
    message = strrep(ME.message,newline,' ');
    whereInTest = find(strcmp({ME.stack.file},testPath),1);
    if ~isempty(whereInTest)
        message = sprintf('line %.0f: %s',ME.stack(whereInTest).line,message);
    end
end
flagPassed = isempty(message);
cd(folderBefore);
figuresNow = findall(groot,'Type','figure');
close(figuresNow(~ismember(figuresNow,figuresBefore)));
end % Ends fcn_INTERNAL_runOneTest

%% fcn_INTERNAL_runInOwnWorkspace
function fcn_INTERNAL_runInOwnWorkspace(testPath)
% The script's variables live only in here. Some test scripts use "clear",
% which would otherwise remove the variables of the function that runs them.
run(testPath);
end % Ends fcn_INTERNAL_runInOwnWorkspace
