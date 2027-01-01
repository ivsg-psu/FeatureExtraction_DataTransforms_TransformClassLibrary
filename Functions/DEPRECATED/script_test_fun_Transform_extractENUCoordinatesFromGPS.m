% script_test_fun_Transform_extractENUCoordinatesFromGPS
% Tests the wrapper fun_Transform_extractENUCoordinatesFromGPS: it warns, and gives the
% results of fcn_Transform_extractENUCoordinatesFromGPS

% REVISION HISTORY:
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

lastwarn('');
sampleData = fcn_Transform_fillSampleDrive;
[oldResults{1:4}] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
[~, warningID] = lastwarn;
[newResults{1:4}] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);
assert(isequal(oldResults,newResults));
assert(strcmp(warningID,'Transform:deprecated'));
