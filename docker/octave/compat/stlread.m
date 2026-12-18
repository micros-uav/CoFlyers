function TR = stlread(file_name)
%STLREAD Minimal ASCII/binary STL reader for GNU Octave.
%   Returns a struct with the fields Points (N x 3) and ConnectivityList
%   (M x 3), the two triangulation properties used by CoFlyers.
if iscell(file_name)
    file_name = file_name{1};
end
file_name = char(file_name);
if isempty(fileparts(file_name)) && ~exist(file_name, 'file')
    error('stlread: cannot find %s', file_name);
end
p = file_in_loadpath(file_name);
if isempty(p)
    p = file_name;
end
fid = fopen(p, 'r');
raw = fread(fid, Inf, 'uint8=>uint8')';
fclose(fid);
txt = char(raw);
if numel(raw) >= 84 && ~(strncmpi(txt, 'solid', 5) && ~isempty(strfind(txt(1:min(end, 1000)), 'facet')))
    n = double(typecast(raw(81:84), 'uint32'));
    V = zeros(3 * n, 3);
    for k = 1:n
        b = raw(84 + (k - 1) * 50 + (1:50));
        f = double(typecast(b(13:48), 'single'));
        V(3 * k - 2:3 * k, :) = reshape(f, 3, 3)';
    end
else
    num = regexp(txt, 'vertex\s+(\S+)\s+(\S+)\s+(\S+)', 'tokens');
    V = str2double(vertcat(num{:}));
end
[TR.Points, ~, j] = unique(V, 'rows', 'stable');
TR.ConnectivityList = reshape(j, 3, [])';
end
