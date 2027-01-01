function ellipsoidHeight = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit, options)
% fcn_Transform_convertAltitudeToEllipsoidHeight
% Gives the height above the WGS84 ellipsoid for the positions of one GPS
% unit: the altitude plus GeoSep. MATLAB's lla2enu, used with 'ellipsoid',
% needs this height.
%
% A GPS receiver gives two numbers in its GGA message:
%     Altitude: the height above mean sea level (the geoid)
%     GeoSep:   the height of the geoid above the ellipsoid. EXPECTED SIGN:
%               negative where the geoid lies below the ellipsoid, as in the
%               contiguous United States; about -34 m at the LTI test track.
%
% The formula is always Altitude + GeoSep. The function never changes it
% quietly:
%     GeoSep missing, empty, or NaN in every row: error
%     GeoSep NaN in some rows:                    warning; those rows give NaN
%     GeoSep zero in some rows:                   warning; there, the altitude
%                                                 is taken as a height above
%                                                 the ellipsoid already
%     GeoSep positive in the contiguous US:       warning; probably stored
%                                                 with the opposite sign
%
% If a receiver's Altitude is already a height above the ellipsoid, set its
% GeoSep to 0 on purpose before calling.
%
% FORMAT:
%
%      ellipsoidHeight = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit, (UnitName='GPS unit'))
%
% INPUTS:
%
%      gpsUnit: structure of one GPS unit, with the fields Altitude (N x 1,
%      in meters), GeoSep (N x 1 or a single number, in meters), and, for the
%      check of the sign, Latitude and Longitude (N x 1, in degrees)
%
%      (OPTIONAL INPUTS, as Name=Value)
%
%      UnitName: the name of the GPS unit, used in errors and warnings
%
% OUTPUTS:
%
%      ellipsoidHeight: N x 1, heights above the WGS84 ellipsoid, in meters
%
% DEPENDENCIES:
%
%      (none)
%
% EXAMPLES:
%
%     See the script: script_test_fcn_Transform_convertAltitudeToEllipsoidHeight
%     for a full test suite.
%
% This function was written on 2026_12_27 by Sean Brennan (drafted with Claude)
% Questions or comments? sbrennan@psu.edu

% REVISION HISTORY:
%
% 2026_12_27 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - In fcn_Transform_convertAltitudeToEllipsoidHeight
%   % * Wrote the code originally, so that both GPS converters use one
%   %   % formula for the height
%
% 2027_01_01 by Sean Brennan, sbrennan@psu.edu (drafted with Claude)
% - Section titles and header as in template v1.11; no change to the results

% TO-DO:
% (none)

arguments
    gpsUnit
    options.UnitName = 'GPS unit'
end

%% Debugging and Input checks
% These checks always run: a wrong height gives no other sign that it is wrong
unitName = char(options.UnitName);
howToFix = 'If this altitude is already a height above the WGS84 ellipsoid, set GeoSep to 0 on purpose.';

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
if ~isfield(gpsUnit,'GeoSep') || isempty(gpsUnit.GeoSep)
    error('fcn_Transform_convertAltitudeToEllipsoidHeight:missingGeoSep',...
        '%s has no GeoSep, so its height above the ellipsoid is not known. %s',unitName,howToFix);
end

altitude = gpsUnit.Altitude(:);
geoSep   = double(gpsUnit.GeoSep(:));
if isscalar(geoSep)
    geoSep = repmat(geoSep,length(altitude),1);
end
if length(geoSep)~=length(altitude)
    error('fcn_Transform_convertAltitudeToEllipsoidHeight:badGeoSepSize',...
        '%s has %.0f altitudes but %.0f GeoSep values. They must match, or GeoSep must be a single number.',unitName,length(altitude),length(geoSep));
end
if all(isnan(geoSep))
    error('fcn_Transform_convertAltitudeToEllipsoidHeight:allNaNGeoSep',...
        '%s has only NaN values in GeoSep, so its height above the ellipsoid is not known. %s',unitName,howToFix);
end

numMissing = sum(isnan(geoSep) & ~isnan(altitude));
if numMissing>0
    warning('fcn_Transform_convertAltitudeToEllipsoidHeight:someNaNGeoSep',...
        '%s has NaN in GeoSep in %.0f of %.0f rows. Those rows give NaN.',unitName,numMissing,length(altitude));
end

numZero = sum(geoSep==0);
if numZero>0
    warning('fcn_Transform_convertAltitudeToEllipsoidHeight:zeroGeoSep',...
        '%s has GeoSep = 0 in %.0f of %.0f rows. There, the altitude is taken as a height above the WGS84 ellipsoid already.',unitName,numZero,length(altitude));
end

if isfield(gpsUnit,'Latitude') && isfield(gpsUnit,'Longitude') && any(geoSep>0)
    latitude  = median(gpsUnit.Latitude(:),'omitnan');
    longitude = median(gpsUnit.Longitude(:),'omitnan');
    if latitude>24 && latitude<50 && longitude>-125 && longitude<-66
        warning('fcn_Transform_convertAltitudeToEllipsoidHeight:positiveGeoSep',...
            '%s has a positive GeoSep, but in the contiguous United States it should be negative (about -34 m at the test track). It may be stored with the opposite sign; the heights would then be off by twice its value.',unitName);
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
ellipsoidHeight = altitude + geoSep;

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
