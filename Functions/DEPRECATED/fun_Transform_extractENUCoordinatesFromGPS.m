function varargout = fun_Transform_extractENUCoordinatesFromGPS(varargin)
% fun_Transform_extractENUCoordinatesFromGPS
% DEPRECATED: use fcn_Transform_extractENUCoordinatesFromGPS.
warning('Transform:deprecated', 'fun_Transform_extractENUCoordinatesFromGPS is deprecated: use fcn_Transform_extractENUCoordinatesFromGPS.');
[varargout{1:nargout}] = fcn_Transform_extractENUCoordinatesFromGPS(varargin{:});
end
