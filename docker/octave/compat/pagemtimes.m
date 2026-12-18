function Z = pagemtimes(X, Y)
%PAGEMTIMES Page-wise matrix product for GNU Octave (MATLAB R2020b builtin).
%   Only the two-argument form used by CoFlyers; singleton pages broadcast.
nx = size(X, 3);
ny = size(Y, 3);
n = max(nx, ny);
Z = zeros(size(X, 1), size(Y, 2), n);
for k = 1:n
    Z(:, :, k) = X(:, :, min(k, nx)) * Y(:, :, min(k, ny));
end
end
