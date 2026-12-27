% script_test_fcn_Transform_runAllTests
% Exercises the function: fcn_Transform_runAllTests

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

%% DEMO cases: figure numbers start with 1
% DEMO case: run only the tests whose names match a pattern
results = fcn_Transform_runAllTests(NamePattern='script_test_fcn_Path_*.m');
assert(height(results)==1);
assert(results.FlagPassed);

%% TEST cases: figure numbers start with 2
% TEST case: a test that stops is listed with its line, and does not stop the
% others. The failing script is made here, in the Functions folder, because
% the runner looks only there; it is removed right after.
testFolder = fileparts(which('fcn_Transform_runAllTests')); % for automatic testing only
failingTest = fullfile(testFolder,'script_test_zzTemporary_fails.m');
assert(~isfile(failingTest)); % never write over a real file
fid = fopen(failingTest,'w');
fprintf(fid,'clear\nerror(''made to fail'');\n');
fclose(fid);
cleanupFile = onCleanup(@() delete(failingTest));
results = fcn_Transform_runAllTests(NamePattern='script_test_zzTemporary_*.m');
clear cleanupFile
assert(~results.FlagPassed);
assert(strcmp(results.Message{1},'line 2: made to fail'));

%% Fast Mode Tests: figure numbers start with 8
% (none: the function has no fast mode)

%% BUG cases
% BUG: a test script that uses "clear" stopped the runner itself. The failing
% script above begins with "clear" for this reason.

%% Fail conditions
if 1==0
    % (none written)
end
