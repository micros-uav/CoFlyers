function n = vecnorm(A, p, dim)
%VECNORM Vectorised vector norm for GNU Octave.
%   Same semantics as MATLAB's vecnorm(A, p, dim); Octave's own vecnorm
%   loops over the columns with cellfun and dominates the simulation time.
if nargin < 2 || isempty(p)
    p = 2;
end
if nargin < 3
    dim = find(size(A) ~= 1, 1);
    if isempty(dim)
        dim = 1;
    end
end
if p == 2
    n = sqrt(sum(abs(A) .^ 2, dim));
elseif isinf(p)
    n = max(abs(A), [], dim);
elseif p == 1
    n = sum(abs(A), dim);
else
    n = sum(abs(A) .^ p, dim) .^ (1 / p);
end
end
