function varargout = fcn_Path_convertXYtoSXY(varargin)
% fcn_Path_convertXYtoSXY
% DEPRECATED: use fcn_Transform_convertXYtoSXY.
warning('Transform:deprecated', 'fcn_Path_convertXYtoSXY is deprecated: use fcn_Transform_convertXYtoSXY.');
[varargout{1:nargout}] = fcn_Transform_convertXYtoSXY(varargin{:});
end
