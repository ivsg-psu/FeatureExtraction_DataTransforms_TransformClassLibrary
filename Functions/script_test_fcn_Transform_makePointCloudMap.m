% script_test_fcn_Transform_makePointCloudMap
% Exercises the function: fcn_Transform_makePointCloudMap
%
% IVSG template: test script v1.2 (2026-12-12)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - wrote the code originally

%% Set up the workspace
close all

[sampleData, truth] = fcn_Transform_fillSampleDrive(UnitSuffix='_GGA');

%% DEMO cases: figure numbers start with 1
% DEMO case: one map from a drive, with a plot
% sampleData: one merged drive, with three GPS units and the LiDAR
% truth: here, only its calibration of the made-up van is used
figNum = 10001;
[maps, vehiclePose] = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FigNum=figNum);
assert(isequal(size(maps),[1 1]) && isequal(size(maps{1},2),5));
figHandle = findall(groot,'Type','figure','Number',figNum);
assert(~isempty(findobj(figHandle,'Type','axes')));

% The poses are right. 1 mm: times near 1.7e9 s are stored to about 0.2
% microseconds, and the van drives 10 m/s
assert(max(abs(vehiclePose-truth.VehiclePose),[],'all')<1e-3);

% Every map point is one of the fixed points of the made-up scene
for ith_point = 1:size(truth.PointsENU,1)
    flagSamePoint = maps{1}(:,4)==ith_point; % the intensity numbers the points
    assert(max(abs(maps{1}(flagSamePoint,1:3)-truth.PointsENU(ith_point,:)),[],'all')<1e-3);
end

%% TEST cases: figure numbers start with 2
% TEST case: motion compensation. The made-up scans are taken in one instant,
% not over 0.09 s, so compensation moves their points; only its pieces and
% times are checked here
[mapsSplit, poseSplit] = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FlagMotionCompensation=true, PieceDuration=0.02);
assert(size(poseSplit,1)>size(vehiclePose,1));
assert(size(mapsSplit{1},2)==5);

% TEST case: a smaller box keeps fewer points
smallBox = struct('X_lim',[-3 3],'Y_lim',[-3 3],'Z_lim',[-1 1]);
mapsSmall = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, RegionOfInterest=smallBox);
assert(size(mapsSmall{1},1)<size(maps{1},1));

% TEST case: another GPS unit without GeoSep does not stop it
moreData = sampleData;
moreData.GPS_Hemisphere_SensorPlatform = struct('GPS_Time',1,'Latitude',40,'Longitude',-77,'Altitude',300,'GeoSep',NaN);
mapsMore = fcn_Transform_makePointCloudMap(moreData, Calibration=truth);
assert(isequal(mapsMore,maps));

% TEST case: the van's own calibration is found from any folder
oldFolder = cd(tempdir); % for automatic testing only
mapsVan = fcn_Transform_makePointCloudMap(sampleData);
cd(oldFolder);           % for automatic testing only
assert(~isempty(mapsVan{1}));

% TEST case: saving, and never over an existing file
saveFolder = tempname; % for automatic testing only: a new, empty folder
cleanupFolder = onCleanup(@() rmdir(saveFolder,'s'));
fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, SaveFolder=saveFolder, MapName='test');
savedMap = load(fullfile(saveFolder,'test_01.mat'));
assert(isequal(savedMap.pointCloudENU,maps{1}));
assert(isfile(fullfile(saveFolder,'test_01.ply')));
errorID = '';
try
    fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, SaveFolder=saveFolder, MapName='test');
catch ME
    errorID = ME.identifier;
end
assert(strcmp(errorID,'fcn_Transform_makePointCloudMap:fileExists'));
clear cleanupFolder

% TEST case: a missing sensor is named
errorMessage = '';
try
    fcn_Transform_makePointCloudMap(rmfield(sampleData,'GPS_SparkFun_Front_GGA'), Calibration=truth);
catch ME
    errorMessage = ME.message;
end
assert(contains(errorMessage,'GPS_SparkFun_Front_GGA'));

%% Fast Mode Tests: figure numbers start with 8
mapsFast = fcn_Transform_makePointCloudMap(sampleData, Calibration=truth, FigNum=-1);
assert(isequal(mapsFast,maps));

%% BUG cases
% (none)

%% Fail conditions
if 1==0
    % Not a structure
    fcn_Transform_makePointCloudMap([1 2 3]);
end
