function y = heaviside(x)
%HEAVISIDE Numeric Heaviside step for GNU Octave (MATLAB Symbolic Math
%   Toolbox convention): 0 for x < 0, 1/2 for x == 0, 1 for x > 0.
y = 0.5 * (sign(x) + 1);
y(isnan(x)) = NaN;
end
