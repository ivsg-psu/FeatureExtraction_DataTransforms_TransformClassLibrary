%% script_demo_Transform_gpsHeights
% Demo: from the altitude a GPS receiver gives to the height above the base
% station (zUp in ENU), and why GeoSep must be added.
%
% How to run: first run script_demo_Transform from the repo root (it puts
% this repo's folders on the path), then either choose this demo from its
% menu, or type:
%       script_demo_Transform_gpsHeights
% To open it at a chosen panel (as an explanation file may ask), set
% demoStartPanel first:
%       demoStartPanel = 3; script_demo_Transform_gpsHeights
%
% It shows its work as panels in one figure, played by
% fcn_Transform_demoPanels: the text at the top narrates each panel, and
% the buttons along the bottom go back and forward, pause, and change
% speed. It prints nothing to the Command Window. It ends when the reader
% presses Close (or q, or Escape) or closes the figure.
%
% Units in this demo: heights in meters.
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
if ~exist('fcn_Transform_convertAltitudeToEllipsoidHeight','file') || ~exist('fcn_Transform_demoPanels','file')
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
goalText = sprintf('%s: from a GPS altitude to a height in ENU', demoLabel);
if exist('demoStartPanel','var')
	startPanel = demoStartPanel;
	clear demoStartPanel
else
	startPanel = 1;
end

%% The work: every result the panels show, computed first
% One reading of the front antenna, from the made-up drive
sampleData = fcn_Transform_fillSampleDrive;
gpsUnit    = sampleData.GPS_SparkFun_Front;
baseStationLLA = [40.86368573 -77.83592832 344.189]; % degrees, degrees, meters above the WGS84 ellipsoid

% The height above the ellipsoid: altitude plus GeoSep
ellipsoidHeights = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit);

% The height above the base station, in ENU
convertedData = fcn_Transform_convertLLA2ENU(struct('GPS_SparkFun_Front',gpsUnit), baseStationLLA);

% What the drawing function needs, in one structure. All in meters
sceneData.Altitude        = gpsUnit.Altitude(1);
sceneData.GeoSep          = gpsUnit.GeoSep(1);
sceneData.EllipsoidHeight = ellipsoidHeights(1);
sceneData.BaseHeight      = baseStationLLA(3);
sceneData.HeightENU       = convertedData.GPS_SparkFun_Front.zUp(1);

%% The panels: one per step of the story
% Each panel's drawing function draws the whole scene up to that panel
% (its "stage"), from scratch, so any panel can be shown again.
drawStage = @(stage) @(demoAxes, stepIndex) fcn_INTERNAL_drawScene(demoAxes, sceneData, stage);
panels = [ ...
	fcn_INTERNAL_makePanel({'Panel 1 (goal): find how high an antenna is above the base station, from what its GPS receiver gives'}, ...
	1, secondsPerStep, drawStage(1)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 2 (setup): the receiver gives an altitude of %.1f m. This is above sea level', sceneData.Altitude)}, ...
	1, secondsPerStep, drawStage(2)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 3: it also gives GeoSep, %.1f m: here, sea level is %.1f m below the WGS84 ellipsoid', sceneData.GeoSep, -sceneData.GeoSep)}, ...
	1, secondsPerStep, drawStage(3)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 4: altitude plus GeoSep is the height above the ellipsoid: %.1f m + (%.1f m) = %.1f m', ...
	sceneData.Altitude, sceneData.GeoSep, sceneData.EllipsoidHeight)}, 1, secondsPerStep, drawStage(4)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 5: the base station is at %.1f m above the same ellipsoid, so the antenna is %.1f m below it: zUp = %.1f m', ...
	sceneData.BaseHeight, -sceneData.HeightENU, sceneData.HeightENU)}, 1, secondsPerStep, drawStage(5)); ...
	fcn_INTERNAL_makePanel({sprintf('Panel 6 (summary): add GeoSep to the altitude, then compare with the base station: zUp = %.1f m.', sceneData.HeightENU); ...
	sprintf('Notice: without GeoSep, the antenna would seem to be %.1f m above the base station.', sceneData.Altitude-sceneData.BaseHeight); ...
	['Press the ' char(215) ' button (or q) to end the demo; the arrow keys step back and forward through it.']}, ...
	1, secondsPerStep, drawStage(6))];

%% Play the panels
fcn_Transform_demoPanels(panels, Goal=goalText, FigureTag='script_demo_Transform_gpsHeights', StartPanel=startPanel);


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
function stepLines = fcn_INTERNAL_drawScene(demoAxes, sceneData, stage)
% Draws the scene up to a stage (1 the empty height scale, 2 the altitude, 3
% GeoSep, 4 the height above the ellipsoid, 5 the base station and zUp, 6
% what a missing GeoSep would give) into cleared axes. The plot is a scale of
% heights; the horizontal axis only keeps the arrows apart.
stepLines = {};
grid(demoAxes,'on');
xlim(demoAxes,[0 10]);
ylim(demoAxes,[325 380]);
xticks(demoAxes,[]);
ylabel(demoAxes,'Height [m]'); % each line's name says what it is measured from

colorAltitude = [0.00 0.35 0.75];
colorGeoSep   = [0.85 0.45 0.00];
colorHeight   = [0.10 0.55 0.10];
colorBase     = [0 0 0];
colorWrong    = [0.80 0.00 0.00];

% Stage 2: the altitude, above sea level
if stage >= 2
	plot(demoAxes, [0.5 4], sceneData.Altitude*[1 1], '-', 'Color', colorAltitude, 'LineWidth', 3, ...
		'DisplayName', 'Altitude from the receiver, above sea level');
	text(demoAxes, 0.5, sceneData.Altitude+1.5, sprintf('Altitude: %.1f m', sceneData.Altitude), 'Color', colorAltitude, 'FontWeight', 'bold');
end

% Stage 3: GeoSep, as an arrow down
if stage >= 3
	quiver(demoAxes, 2.5, sceneData.Altitude, 0, sceneData.GeoSep, 'off', 'Color', colorGeoSep, 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.15, 'DisplayName', 'GeoSep');
	text(demoAxes, 2.3, sceneData.Altitude+0.5*sceneData.GeoSep, sprintf('GeoSep:\n%.1f m', sceneData.GeoSep), 'Color', colorGeoSep, ...
		'FontWeight', 'bold', 'HorizontalAlignment', 'right');
end

% Stage 4: the height above the ellipsoid
if stage >= 4
	plot(demoAxes, [0.5 9.5], sceneData.EllipsoidHeight*[1 1], '-', 'Color', colorHeight, 'LineWidth', 3, ...
		'DisplayName', 'Antenna, above the ellipsoid');
	text(demoAxes, 0.5, sceneData.EllipsoidHeight-1.8, sprintf('Antenna: %.1f m', sceneData.EllipsoidHeight), 'Color', colorHeight, 'FontWeight', 'bold');
end

% Stage 5: the base station, and zUp as an arrow from it to the antenna
if stage >= 5
	plot(demoAxes, [4.5 9.5], sceneData.BaseHeight*[1 1], '-', 'Color', colorBase, 'LineWidth', 3, ...
		'DisplayName', 'Base station, above the ellipsoid');
	text(demoAxes, 4.5, sceneData.BaseHeight+1.5, sprintf('Base station: %.1f m', sceneData.BaseHeight), 'Color', colorBase, 'FontWeight', 'bold');
	quiver(demoAxes, 6, sceneData.BaseHeight, 0, sceneData.EllipsoidHeight-sceneData.BaseHeight, 'off', 'Color', colorHeight, 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.5, 'DisplayName', 'zUp: from the base station to the antenna');
	text(demoAxes, 5.8, (sceneData.BaseHeight+sceneData.EllipsoidHeight)/2, sprintf('zUp = %.1f m', sceneData.HeightENU), 'Color', colorHeight, ...
		'FontWeight', 'bold', 'HorizontalAlignment', 'right');
end

% Stage 6: the wrong answer without GeoSep
if stage >= 6
	quiver(demoAxes, 8.5, sceneData.BaseHeight, 0, sceneData.Altitude-sceneData.BaseHeight, 'off', 'Color', colorWrong, 'LineWidth', 2.5, ...
		'MaxHeadSize', 0.2, 'DisplayName', 'Wrong: GeoSep left out');
	text(demoAxes, 8.3, (sceneData.BaseHeight+sceneData.Altitude)/2, sprintf('Wrong, without\nGeoSep: %.1f m', sceneData.Altitude-sceneData.BaseHeight), ...
		'Color', colorWrong, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
end

if stage >= 2
	legend(demoAxes); % fcn_Transform_demoPanels places it under the plot, centered
end
end % Ends fcn_INTERNAL_drawScene
