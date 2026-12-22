function [snapped_val, idx] = snap(val, min_val, max_val, N)
% Convert a given value to closest integer ranging from 1 to N
% If requested, store the indices whose values are outside the boundaries
%
% min_val will be converted to 1 and max_val will be converted to N.
%

%------------- BEGIN CODE --------------

if nargout > 1
    idx = find(val < min_val | val > max_val);
end

% Avoid division by zero for singleton grids
span = max_val - min_val;
span(span == 0) = 1;

% Nearest grid point
snapped_val = round( ...
    (val - min_val) ./ span .* (N-1)) + 1;

% Clamp indices to the valid range
snapped_val = max(min(snapped_val, N), 1);

end
%------------- END OF CODE --------------
