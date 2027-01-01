%% script_demo_Transform_lidarToMap
% Demo: from LiDAR scans, each in the LiDAR's own tilted frame, to one map in
% ENU: first to the vehicle frame, then a box around the vehicle, then ENU.
%
% How to run: first run script_demo_Transform from the repo root (it puts
% this repo's folders on the path), then either choose this demo from its
% menu, or type:
%       script_demo_Transform_lidarToMap
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Transform_lidarToMap
%
% It shows its work as panels in one figure, played by
% fcn_Transform_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Units in this demo: positions in meters.
%
% This script was written on 2026_12_27 by S. Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu
%
% IVSG template: demo script v2.2 (2026-12-28)

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - First write of the script
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Axis labels and the line on units as in template v1.11

% TO-DO:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu
% - (fill in items here)


%% Settings for this demo
secondsPerStep = 2; % how long each step shows while playing

%% Check that this repo is set up
% Demo scripts use the repo's functions, so the path must be set first.
if ~exist('fcn_Transform_transformLiDARToVehicle','file') || ~exist('fcn_Transform_demoPanels','file')
	error('Run script_demo_Transform first, from the repo root: it puts this repo''s folders on the path.');
end

%% The goal, and the panel to start at
% The menu sets demoMenuChoice just before it runs this script, so the
% figure carries the option's number. A reader (or an explanation file)
% may set demoStartPanel to open the demo at that panel.
if exist('demoMenuChoice','var')
	demoLabel = sprintf('Demo %s', demoMenuChoice);
	clear demoMenuChoice
else
	demoLabel = 'Demo';
end
goalText = sprintf('%s: from LiDAR scans to one map', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% A made-up drive past level ground and a wall
[sampleData, truth] = fcn_Transform_fillSampleDrive;
[frontENU, rearLeftENU, rearRightENU] = fun_Transform_extractENUCoordinatesFromGPS(sampleData);
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin; % the rear right antenna in the vehicle frame, meters
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;                  % 4x4, antenna frame to vehicle frame
M_LidarToGPS   = truth.M_transform_LiDARVelodyne_to_RearRightGPS;     % 4x4, LiDAR frame to antenna frame

% From the LiDAR frame to the vehicle frame
lidarVehicle = fcn_Transform_transformLiDARToVehicle(sampleData.Lidar_Velodyne_Rear, antennaOffset, M_GPSToVehicle, M_LidarToGPS);

% Keep only the points in a box around the vehicle
regionOfInterest = struct('X_lim',[-10 10],'Y_lim',[-40 40],'Z_lim',[-5 10]); % meters
lidarKept = fcn_Transform_filterPointCloudInROI(lidarVehicle, regionOfInterest);

% From the vehicle frame to ENU, each scan with the vehicle's pose
[lidarENU, vehiclePose] = fcn_Transform_transformVehicleToENU(lidarKept, frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);

% What the drawing function needs, in one structure. exampleScan is the scan
% that panels 2 to 4 look at
exampleScan = 14;
sceneData.ScanLidar        = sampleData.Lidar_Velodyne_Rear.PointCloud{exampleScan};
sceneData.ScanVehicle      = lidarVehicle.PointCloud{exampleScan};
sceneData.ScanKept         = lidarKept.PointCloud{exampleScan};
sceneData.RegionOfInterest = regionOfInterest;
sceneData.ScansENU         = lidarENU.PointCloud;
sceneData.VehiclePose      = vehiclePose;
numScans  = length(lidarENU.PointCloud);
numPoints = sum(cellfun(@(scan) size(scan,1), lidarENU.PointCloud));
numInScan = size(sceneData.ScanVehicle,1);
numKept   = size(sceneData.ScanKept,1);

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene of that panel (its
% "stage"), from scratch, so any panel can be shown again. Panel 5 has one
% step per scan.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): put the points of many LiDAR scans, taken while driving, into one map'}, ...
	1, secondsPerStep, drawStage(1)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): scan %.0f of %.0f, from the side, in the LiDAR''s own frame. The level ground looks tilted, because the LiDAR is', exampleScan, numScans)}, ...
	1, secondsPerStep, drawStage(2)); ...
	fcn_INTERNAL_makePanel({'Panel 3: the same points in the vehicle frame. Now the ground is level and the wall upright, to within the vehicle''s small tilt'}, ...
	1, secondsPerStep, drawStage(3)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 4: keep only the points in a box around the vehicle: %.0f of %.0f points', numKept, numInScan)}, ...
	1, secondsPerStep, drawStage(4)); ...
	fcn_INTERNAL_makePanel({'Panel 5: from the vehicle frame to ENU, scan by scan, seen from above. Later scans add fewer points: the vehicle leaves them behind'}, ...
	numScans, secondsPerStep/8, drawStage(5)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 6 (summary): %.0f scans gave one map of %.0f points.', numScans, numPoints); ...
	'Notice: the vehicle moved, but the points of every scan land in the same places, as the points of fixed things must.'; ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawStage(6))];

%% Play the panels
fcn_Transform_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Transform_lidarToMap', StartPanel=startPanel);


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
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% fcn_INTERNAL_makePanel
function panel = fcn_INTERNAL_makePanel(lines, numSteps, secondsPerStep, drawFunction)
% One panel, with the fields fcn_Transform_demoPanels reads
panel.Lines = lines;
panel.Nsteps = numSteps;
panel.Seconds = secondsPerStep;
panel.DrawFcn = drawFunction;
end % Ends fcn_INTERNAL_makePanel

%% fcn_INTERNAL_drawScene
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex)
% Draws one stage into cleared axes: 1 the empty map, 2 a scan in the LiDAR
% frame from the side, 3 the same in the vehicle frame, 4 with the box, 5 the
% scans in ENU from above up to scan stepIndex, 6 the finished map.
stepLines = {};
grid(demoAxes,'on');
axis(demoAxes,'equal');
colorPoints  = [0 0.35 0.75];
colorDropped = [0.70 0.70 0.70];

if any(stage == [2 3 4])
	% From the side: x to the right, z up. The square plot is 26 m wide
	if 2 == stage
		scan = sceneData.ScanLidar;
		plot(demoAxes, scan(:,1), scan(:,3), 'o', 'MarkerSize', 5, 'MarkerFaceColor', colorPoints, 'MarkerEdgeColor', 'none', ...
			'DisplayName', 'Points of one scan');
		plot(demoAxes, 0, 0, 's', 'MarkerSize', 12, 'MarkerFaceColor', [1 0.8 0], 'MarkerEdgeColor', 'k', 'DisplayName', 'LiDAR');
		xlim(demoAxes, [-7 19]);
		ylim(demoAxes, [-13 13]);
		xlabel(demoAxes, 'X of the LiDAR frame [m]');
		ylabel(demoAxes, 'Z of the LiDAR frame [m]');
	else
		scan = sceneData.ScanVehicle;
		if 4 == stage
			box = sceneData.RegionOfInterest;
			fill(demoAxes, box.X_lim([1 2 2 1]), box.Z_lim([1 1 2 2]), [0.93 0.97 0.93], 'EdgeColor', [0 0.5 0], 'LineWidth', 2, ...
				'DisplayName', 'The box, 20 m long and 15 m high');
			plot(demoAxes, scan(:,1), scan(:,3), 'o', 'MarkerSize', 5, 'MarkerFaceColor', colorDropped, 'MarkerEdgeColor', 'none', ...
				'DisplayName', 'Points left out');
			scan = sceneData.ScanKept;
			pointsName = 'Points kept';
		else
			pointsName = 'Points of the same scan';
		end
		plot(demoAxes, scan(:,1), scan(:,3), 'o', 'MarkerSize', 5, 'MarkerFaceColor', colorPoints, 'MarkerEdgeColor', 'none', ...
			'DisplayName', pointsName);
		plot(demoAxes, 0, 0, 'p', 'MarkerSize', 16, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'DisplayName', 'Vehicle origin');
		xlim(demoAxes, [-21 11]);
		ylim(demoAxes, [-14 18]);
		xlabel(demoAxes, 'X of the vehicle frame, forward [m]');
		ylabel(demoAxes, 'Z of the vehicle frame, up [m]');
	end
	legend(demoAxes); % fcn_Transform_demoPanels places it under the plot, centered
	return
end

% Stages 1, 5 and 6: the map from above
xlim(demoAxes, [392 418]);
ylim(demoAxes, [192 218]);
xlabel(demoAxes, 'X East [m]');
ylabel(demoAxes, 'Y North [m]');
if 1 == stage
	return
end
if 5 == stage
	numScansShown = stepIndex;
else
	numScansShown = length(sceneData.ScansENU);
end
mapPoints = cell2mat(sceneData.ScansENU(1:numScansShown));
plot(demoAxes, mapPoints(:,1), mapPoints(:,2), 'o', 'MarkerSize', 5, 'MarkerFaceColor', colorPoints, 'MarkerEdgeColor', 'none', ...
	'DisplayName', 'Map points');
if 5 == stage
	thisScan = sceneData.ScansENU{stepIndex};
	if ~isempty(thisScan) % the last scans may have no points left inside the box
		plot(demoAxes, thisScan(:,1), thisScan(:,2), 'o', 'MarkerSize', 9, 'MarkerEdgeColor', [0.85 0.45 0], 'LineWidth', 1.5, ...
			'DisplayName', 'Points of this scan');
	end
	stepLines = {sprintf('Scan %.0f of %.0f: %.0f points added, %.0f points in the map', stepIndex, length(sceneData.ScansENU), ...
		size(thisScan,1), size(mapPoints,1))};
end
poses = sceneData.VehiclePose(1:numScansShown,:);
plot(demoAxes, poses(:,1), poses(:,2), 'r-', 'LineWidth', 2, 'DisplayName', 'Path of the vehicle');
plot(demoAxes, poses(end,1), poses(end,2), 'p', 'MarkerSize', 16, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'DisplayName', 'Vehicle origin');
legend(demoAxes);
end % Ends fcn_INTERNAL_drawScene
