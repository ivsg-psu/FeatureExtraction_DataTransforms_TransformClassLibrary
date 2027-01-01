function converted_dataStructure = fcn_Transform_convertLLA2ENU(dataStructure, varargin)

% fcn_Transform_convertLLA2ENU
% Convert all GPS LLA to ENU and save in the dataStructure
%
%
% FORMAT:
%
%      converted_dataStructure = fcn_Transform_convertLLA2ENU(dataStructure,(ref_baseStationLLA),(fid),(fig_num))
%
% INPUTS:
%
%      dataStructure: a data structure to be analyzed. Every field with 'GPS'
%      in its name must have GPS_Time, Latitude, Longitude, Altitude and
%      GeoSep. The height used is Altitude + GeoSep. GeoSep is expected to be
%      negative in the contiguous United States. A missing or NaN GeoSep is
%      an error, and a zero gives a warning: see
%      fcn_Transform_convertAltitudeToEllipsoidHeight
%
%      (OPTIONAL INPUTS)
%
%      ref_baseStationLLA: the base station, [latitude longitude height], in
%      degrees and meters. The height is above the WGS84 ellipsoid, not above
%      sea level. Default is the LTI test track's, with 344.189 m, which Sean
%      Brennan confirmed on 2026-12-27 to be a WGS84 height
%
%      fid: the fileID for the debugging messages. Default is 0, which
%      prints nothing.
% 
%      fig_num: a figure number to plot results. If set to -1, skips any
%      input checking or debugging, no figures will be generated, and sets
%      up code to maximize speed.
%
% OUTPUTS:
%
%      converted_dataStructure: a data structure to be analyzed that includes the following
%      fields, in each GPS unit: xEast, yNorth and zUp, in meters
% 
% DEPENDENCIES:
%
%      fcn_Transform_convertAltitudeToEllipsoidHeight
%      fcn_Transform_pullDataFromFieldAcrossAllSensors
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_convertLLA2ENU
%     for a full test suite.
%
% This function was written on 2024_10_13 by X.Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
%     
% 2024_09_22: xfc5113@psu.edu
% -- wrote the code originally
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_convertLLA2ENU
%   % * Fixed the plot, which stopped with a brace-indexing error
%   % * Calls this library's own copy of the data-pulling function
%   % * Fixed the height: GeoSep is added to the altitude. Before, it was not
%   %   % used. zUp drops by the size of GeoSep, 34.5 m at the test track.
%   %   % Do not mix older saved results with new ones
%   % * A missing or NaN GeoSep is now an error, and a zero gives a warning
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results
% - Fixed: fig_num = -1 (fast mode) stopped the function; it now makes no figure
% - Fixed: a second plot in the same figure drew over the first (B017)

% TO-DO:
% (none)


%% Debugging and Input checks

flag_do_debug = 0; % % % % Flag to plot the results for debugging
flag_check_inputs = 1; % Flag to perform input checking


if flag_do_debug
    st = dbstack; %#ok<*UNRCH>
    fprintf(1,'STARTING function: %s, in file: %s\n',st(1).name,st(1).file);
    debug_fig_num = 999978; %#ok<NASGU>
else
    debug_fig_num = []; %#ok<NASGU>
end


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

if flag_check_inputs
    % Are there the right number of inputs?
    narginchk(1,4);
end


ref_baseStationLLA = [40.86368573 -77.83592832 344.189];
if 2 <= nargin
    temp = varargin{1};
    if ~isempty(temp)
        ref_baseStationLLA = temp;
    end
end

% Does the user want to specify the fid?
fid = 0;
if 3 <= nargin
    temp = varargin{2};
    if ~isempty(temp)
        % Check that the FID works
        % Set the fid value, if the above ferror didn't fail
        fid = temp;  
    end
end
% Does the user want to specify the fig_num?
fig_num = -1;
flag_do_plots = 0;
if 4 <= nargin
    temp = varargin{3};
    if ~isempty(temp) && ~isequal(temp,-1) % -1 is fast mode: no figure
        fig_num = temp;
        flag_do_plots = 1;       
    end
end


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

%% Grab GPS units
[~, sensor_names_GPS_Time] = fcn_Transform_pullDataFromFieldAcrossAllSensors(dataStructure, 'GPS_Time','GPS');

%% Convert LLA to ENU for all GPS units
converted_dataStructure = dataStructure;
for idx_gps_unit = 1:length(sensor_names_GPS_Time)
    GPSUnitName = sensor_names_GPS_Time{idx_gps_unit};
    GPSdataStructure = dataStructure.(GPSUnitName);
    % Height above the ellipsoid: altitude plus GeoSep
    GPS_height = fcn_Transform_convertAltitudeToEllipsoidHeight(GPSdataStructure, UnitName=GPSUnitName);
    GPSLLA_array = [GPSdataStructure.Latitude, GPSdataStructure.Longitude, GPS_height];
    GPSENU_array = lla2enu(GPSLLA_array,ref_baseStationLLA,'ellipsoid');
    % Fill the ENU to the GPS dataStructure
    GPSdataStructure.xEast = GPSENU_array(:,1);
    GPSdataStructure.yNorth = GPSENU_array(:,2);
    GPSdataStructure.zUp = GPSENU_array(:,3);
    converted_dataStructure.(GPSUnitName) = GPSdataStructure;
end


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
if flag_do_plots

    % Each plotting call names its axes, and a second call into the same
    % figure starts clean
    figHandle = figure(fig_num);
    clf(figHandle);
    axesHandle = axes(figHandle);
    hold(axesHandle,'on');
    grid(axesHandle,'on');
    axis(axesHandle,'equal');
    view(axesHandle,3);
    plot_colors = ['r','g','b'];
    for idx_gps_unit = 1:length(sensor_names_GPS_Time)

        GPSdataStructure = converted_dataStructure.(sensor_names_GPS_Time{idx_gps_unit});
        GPSENU_array = [GPSdataStructure.xEast,GPSdataStructure.yNorth,GPSdataStructure.zUp];

        % Colors repeat when there are more than 3 GPS units
        this_color = plot_colors(mod(idx_gps_unit-1,length(plot_colors))+1);
        scatter3(axesHandle,GPSENU_array(:,1), GPSENU_array(:,2),GPSENU_array(:,3),30,this_color,'filled');
        
    end 
    legend(axesHandle,sensor_names_GPS_Time,'Interpreter','none');
    xlabel(axesHandle,'X East [m]');
    ylabel(axesHandle,'Y North [m]')
    zlabel(axesHandle,'Z Up [m]')
    % title(sprintf('%s',sensor_names_GPS_Time{idx_gps_unit}),'interpreter','none','FontSize',12)
end

if flag_do_debug
    if fid > 0
        fprintf(fid,'ENDING function: %s, in file: %s\n\n',st(1).name,st(1).file);
    end
end

end % Ends main function
