function convertedDataStructure = fcn_Transform_fillGPSENUFields(dataStructure, ref_basestation)
% fcn_Transform_fillGPSENUFields
%
% Converts all GPS fields within the input data structure from LLA
% (latitude, longitude, altitude) to ENU (East, North, Up) coordinates and
% fill corresponding fields
%
% FORMAT:
%
%      convertedDataStructure = fcn_Transform_fillGPSENUFields(dataStructure, ref_basestation)
%
% INPUTS:
%   dataStructure      - A structure containing various sensor fields including GPS
%   ref_basestation    - A 1x3 vector [lat, lon, height] used as the ENU
%                        reference origin, in degrees and meters. The height is
%                        above the WGS84 ellipsoid, not above sea level. For the
%                        LTI test track, [40.86368573 -77.83592832 344.189]:
%                        Sean Brennan confirmed on 2026-12-27 that 344.189 m is
%                        a WGS84 height.
%
% OUTPUTS:
%   convertedDataStructure - The updated structure where GPS fields have new fields:
%                             xEast, yNorth, zUp (in meters, ENU frame)
%
% NOTE:
%   This function looks for fields containing 'GPS' in their names.
%   The conversion uses the 'lla2enu' function with the WGS84 ellipsoid model.
%   The height used is Altitude + GeoSep. GeoSep is expected to be negative in
%   the contiguous United States. A missing or NaN GeoSep is an error, and a
%   zero gives a warning: see fcn_Transform_convertAltitudeToEllipsoidHeight.
%
% DEPENDENCIES:
%
%      fcn_Transform_convertAltitudeToEllipsoidHeight
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_fillGPSENUFields
%     for a full test suite.
%
% This function was written on 2025_05_17 by X. Cao
% Questions or comments? xfc5113@psu.edu

% REVISION HISTORY:
%
% 2025_05_17: xfc5113@psu.edu
% -- wrote the code originally
% 2025_11_23: xfc5113@psu.edu
% -- renamed the function to fcn_Transform_fillGPSENUFields
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_fillGPSENUFields
%   % * Fixed the height: GeoSep is added to the altitude, not subtracted.
%   %   % zUp drops by twice the size of GeoSep, 68.9 m at the test track.
%   %   % Do not mix older saved results with new ones
%   % * A missing or NaN GeoSep is now an error, and a zero gives a warning
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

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

% Extract all field names from the structure
fields = fieldnames(dataStructure);
N_fields = length(fields);
convertedDataStructure = dataStructure;

for idx_field = 1:N_fields
    field_name = fields{idx_field};
    
    % Only process fields related to GPS
    if contains(field_name, 'GPS')
        GPS_struct = dataStructure.(field_name);
        converted_GPS_struct = GPS_struct;

        % Extract LLA components
        GPS_Latitude  = GPS_struct.Latitude;
        GPS_Longitude = GPS_struct.Longitude;
        % Height above the ellipsoid: altitude plus GeoSep
        GPS_Height = fcn_Transform_convertAltitudeToEllipsoidHeight(GPS_struct, UnitName=field_name);
        GPS_LLA       = [GPS_Latitude, GPS_Longitude, GPS_Height];  % Nx3
        
        % Convert to ENU coordinates
        GPS_ENU = lla2enu(GPS_LLA, ref_basestation, 'ellipsoid');

        % Assign ENU values to new fields
        converted_GPS_struct.xEast  = GPS_ENU(:,1);
        converted_GPS_struct.yNorth = GPS_ENU(:,2);
        converted_GPS_struct.zUp    = GPS_ENU(:,3);

        % Optional: store ENU arrays based on sensor position keyword
        % if contains(field_name, 'Front')
        %     GPS_Front_ENU_array = GPS_ENU; %#ok<NASGU> 
        % elseif contains(field_name, 'Left')
        %     GPS_LeftRear_ENU_array = GPS_ENU; %#ok<NASGU> 
        % elseif contains(field_name, 'Right')
        %     GPS_RightRear_ENU_array = GPS_ENU; %#ok<NASGU> 
        % end

        % Update the structure with converted GPS
        convertedDataStructure.(field_name) = converted_GPS_struct;
    end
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


end % Ends main function
