% script_test_fcn_Path_convertXYtoSXY
% Tests the wrapper fcn_Path_convertXYtoSXY: it warns, and gives the
% results of fcn_Transform_convertXYtoSXY

% REVISION HISTORY:
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

lastwarn('');
[oldResults{1:1}] = fcn_Path_convertXYtoSXY([0; 3; 3], [0; 4; 6]);
[~, warningID] = lastwarn;
[newResults{1:1}] = fcn_Transform_convertXYtoSXY([0; 3; 3], [0; 4; 6]);
assert(isequal(oldResults,newResults));
assert(strcmp(warningID,'Transform:deprecated'));
