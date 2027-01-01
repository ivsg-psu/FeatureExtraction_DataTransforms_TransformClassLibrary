%% script_demo_Transform_vehiclePose
% Demo: from the positions of three GPS antennas to the pose of the vehicle:
% where its origin is, and which way it points.
%
% How to run: first run script_demo_Transform from the repo root (it puts
% this repo's folders on the path), then either choose this demo from its
% menu, or type:
%       script_demo_Transform_vehiclePose
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Transform_vehiclePose
%
% It shows its work as panels in one figure, played by
% fcn_Transform_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Units in this demo: positions in meters, yaw in degrees, time in seconds.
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
if ~exist('fcn_Transform_estimateVehiclePoseinENU','file') || ~exist('fcn_Transform_demoPanels','file')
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
goalText = sprintf('%s: from three GPS antennas to the pose of the vehicle', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% The antenna positions of a made-up drive, in ENU: one row per time, 0.1 s
% apart
[sampleData, truth] = fcn_Transform_fillSampleDrive;
[frontENU, rearLeftENU, rearRightENU] = fcn_Transform_extractENUCoordinatesFromGPS(sampleData);

% The axes of the GPS frame at the first time
[xUnitGPS, yUnitGPS] = fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem(frontENU(1,:), rearLeftENU(1,:), rearRightENU(1,:));

% The pose at every time: [x y z roll pitch yaw], in meters and radians
antennaOffset  = truth.RearRightGPS_offset_relative_to_VehicleOrigin; % the rear right antenna in the vehicle frame, meters
M_GPSToVehicle = truth.M_calibration_GPS_to_Vehicle;                  % how the antenna frame is turned on the vehicle
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);

% What the drawing function needs, in one structure
sceneData.FrontENU      = frontENU;
sceneData.RearLeftENU   = rearLeftENU;
sceneData.RearRightENU  = rearRightENU;
sceneData.XUnitGPS      = xUnitGPS;
sceneData.YUnitGPS      = yUnitGPS;
sceneData.AntennaOffset = antennaOffset;
sceneData.VehiclePose   = vehiclePose;
sceneData.TimeStep      = 0.1; % seconds
firstPose = vehiclePose(1,:);
lastPose  = vehiclePose(end,:);
numTimes  = size(vehiclePose,1);

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again. Panel 6
% has one step per time.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage, stepIndex);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): find where a vehicle is, and which way it points, seen from above'}, ...
	1, secondsPerStep, drawStage(1)); ...
	fcn_INTERNAL_makePanel({'Panel 2 (setup): three GPS antennas on the roof, each with its position in ENU'}, ...
	1, secondsPerStep, drawStage(2)); ...
	fcn_INTERNAL_makePanel({'Panel 3: they give the GPS frame. It starts at the rear right antenna; y points to the rear left one, and x forward'}, ...
	1, secondsPerStep, drawStage(3)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 4: the rear right antenna is %.2f m behind the vehicle origin and %.2f m to its right, so the origin is known', ...
	-antennaOffset(1), -antennaOffset(2))}, 1, secondsPerStep, drawStage(4)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 5: the pose: x = %.1f m east, y = %.1f m north, and yaw = %.1f degrees from east', ...
	firstPose(1), firstPose(2), rad2deg(firstPose(6)))}, 1, secondsPerStep, drawStage(5)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 6: the same, at each of the %.0f times of a drive of %.1f s', numTimes, (numTimes-1)*sceneData.TimeStep)}, ...
	numTimes, secondsPerStep/8, drawStage(6)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 7 (summary): in %.1f s the vehicle drove from the first pose to the last, and yaw went from %.1f to %.1f degrees.', ...
	(numTimes-1)*sceneData.TimeStep, rad2deg(firstPose(6)), rad2deg(lastPose(6))); ...
	'Notice: the vehicle always points along its path, although only antenna positions were measured.'; ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawStage(7))];

%% Play the panels
fcn_Transform_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Transform_vehiclePose', StartPanel=startPanel);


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
% Draws the scene up to a stage into cleared axes, seen from above: 1 the
% empty map, 2 the antennas, 3 the GPS frame, 4 the vehicle origin, 5 the
% pose, 6 the drive up to time stepIndex, 7 the whole drive. Stages 1 to 5
% look closely at the first time; 6 and 7 show the whole drive.
stepLines = {};
grid(demoAxes,'on');
axis(demoAxes,'equal');
xlabel(demoAxes,'X East [m]');
ylabel(demoAxes,'Y North [m]');
firstPose = sceneData.VehiclePose(1,:);

if stage <= 5
	xlim(demoAxes, firstPose(1)+[-3 5]);
	ylim(demoAxes, firstPose(2)+[-3 5]);
	timeIndex = 1;
else
	xlim(demoAxes, [396 420]);
	ylim(demoAxes, [194 218]);
	if 6 == stage
		timeIndex = stepIndex;
	else
		timeIndex = size(sceneData.VehiclePose,1);
	end
end
thisPose = sceneData.VehiclePose(timeIndex,:);

% The outline of the vehicle, as background: 2 m wide, 5 m long
if stage >= 2
	corners = [3.5 1; 3.5 -1; -1.5 -1; -1.5 1; 3.5 1];
	if 7 == stage
		fcn_INTERNAL_drawOutline(demoAxes, firstPose, corners, 'off');
	end
	fcn_INTERNAL_drawOutline(demoAxes, thisPose, corners, 'on');
end

% Stage 6: the path up to now
if stage >= 6
	plot(demoAxes, sceneData.VehiclePose(1:timeIndex,1), sceneData.VehiclePose(1:timeIndex,2), 'k-', 'LineWidth', 1.5, ...
		'DisplayName', 'Path of the vehicle origin');
end

% Stage 2: the three antennas
if stage >= 2
	antennas = [sceneData.FrontENU(timeIndex,1:2); sceneData.RearLeftENU(timeIndex,1:2); sceneData.RearRightENU(timeIndex,1:2)];
	plot(demoAxes, antennas(:,1), antennas(:,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [1 0.8 0], 'MarkerEdgeColor', 'k', ...
		'DisplayName', 'GPS antennas');
	if stage <= 3
		% The rear left name goes above its antenna, clear of the y-axis arrow
		antennaNames  = {'Front','Rear left','Rear right'};
		labelShifts   = [0.2 -0.25; 0 0.25; 0.2 -0.25]; % meters
		sideways      = {'left','center','left'};
		upAndDown     = {'top','bottom','top'};
		for ith_antenna = 1:3
			text(demoAxes, antennas(ith_antenna,1)+labelShifts(ith_antenna,1), antennas(ith_antenna,2)+labelShifts(ith_antenna,2), ...
				sprintf('%s\n(%.1f m, %.1f m)', antennaNames{ith_antenna}, antennas(ith_antenna,1), antennas(ith_antenna,2)), ...
				'HorizontalAlignment', sideways{ith_antenna}, 'VerticalAlignment', upAndDown{ith_antenna});
		end
	end
end

% Stage 3: the axes of the GPS frame, 1 m long
if 3 == stage
	start = sceneData.RearRightENU(1,:);
	quiver(demoAxes, start(1), start(2), sceneData.XUnitGPS(1), sceneData.XUnitGPS(2), 'off', 'Color', [0.8 0 0], 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.6, 'DisplayName', 'x-axis of the GPS frame (1 m)');
	quiver(demoAxes, start(1), start(2), sceneData.YUnitGPS(1), sceneData.YUnitGPS(2), 'off', 'Color', [0 0.5 0], 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.6, 'DisplayName', 'y-axis of the GPS frame (1 m)');
end

% Stage 4: from the rear right antenna to the vehicle origin
if stage >= 4
	if stage <= 5
		plot(demoAxes, [sceneData.RearRightENU(1,1) firstPose(1)], [sceneData.RearRightENU(1,2) firstPose(2)], '-', ...
			'Color', [0.45 0.45 0.45], 'LineWidth', 2, 'DisplayName', 'From the rear right antenna to the origin');
	end
	plot(demoAxes, thisPose(1), thisPose(2), 'p', 'MarkerSize', 16, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', ...
		'DisplayName', 'Vehicle origin');
end

% Stage 5: the direction of the vehicle, and yaw from east at the first time
if stage >= 5
	quiver(demoAxes, thisPose(1), thisPose(2), 3*cos(thisPose(6)), 3*sin(thisPose(6)), 'off', 'Color', [0 0.35 0.75], 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.4, 'DisplayName', 'Forward (3 m)');
end
if 5 == stage
	plot(demoAxes, firstPose(1)+[0 2.5], firstPose(2)*[1 1], '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5, 'DisplayName', 'East');
	arcAngles = linspace(0, firstPose(6), 30);
	plot(demoAxes, firstPose(1)+1.8*cos(arcAngles), firstPose(2)+1.8*sin(arcAngles), '-', 'Color', [0 0.35 0.75], 'LineWidth', 1.5, ...
		'HandleVisibility', 'off');
	text(demoAxes, firstPose(1)+2*cos(firstPose(6)/2), firstPose(2)+2*sin(firstPose(6)/2), sprintf('yaw = %.1f degrees', rad2deg(firstPose(6))), ...
		'Color', [0 0.35 0.75], 'FontWeight', 'bold');
end

if 6 == stage
	stepLines = {sprintf('At %.1f s: x = %.1f m, y = %.1f m, yaw = %.1f degrees', (timeIndex-1)*sceneData.TimeStep, ...
		thisPose(1), thisPose(2), rad2deg(thisPose(6)))};
end
if stage >= 2
	legend(demoAxes); % fcn_Transform_demoPanels places it under the plot, centered
end
end % Ends fcn_INTERNAL_drawScene

%% fcn_INTERNAL_drawOutline
function fcn_INTERNAL_drawOutline(demoAxes, pose, corners, legendVisibility)
% The vehicle's outline from above. corners: [x y] in the vehicle frame,
% meters. Roll and pitch are small in this drive and left out here.
rotation = [cos(pose(6)) -sin(pose(6)); sin(pose(6)) cos(pose(6))];
cornersENU = corners*rotation.' + pose(1:2);
fill(demoAxes, cornersENU(:,1), cornersENU(:,2), [0.92 0.92 0.92], 'EdgeColor', [0.6 0.6 0.6], 'LineWidth', 1, ...
	'DisplayName', 'The vehicle (5 m long)', 'HandleVisibility', legendVisibility);
end % Ends fcn_INTERNAL_drawOutline
