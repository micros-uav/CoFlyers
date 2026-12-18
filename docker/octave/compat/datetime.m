function s = datetime(varargin)
%DATETIME Minimal stand-in for GNU Octave: returns the current local time as
%   a char row (only char(datetime('now', ...)) is used by CoFlyers).
c = clock();
s = sprintf('%d_%d_%d_%d_%d_%d_%03d', c(1), c(2), c(3), c(4), c(5), floor(c(6)), round(mod(c(6), 1) * 1000));
end
