function [map3d_struct_0, model_stls, ind_models, ind_terrain] = read_map_param_struct(s)
%READ_MAP_PARAM_STRUCT GNU Octave port of utils/xml_read/utils/read_map_param_struct.m
%   Identical logic; model_stls is returned as a cell array of char instead of
%   a MATLAB string array (Octave has no string class).
map3d_struct_0 = [];
model_stls = {};
ind_models = [];
ind_terrain = [];
if ~s.activate
    return
end
field_names = fieldnames(s);
ind_models = find(cellfun(@(x) ~isempty(strfind(x, 'model')), field_names))';
for i = 1:numel(ind_models)
    fn = field_names{ind_models(i)};
    m = s.(fn);
    sub = fieldnames(m);
    no_stl = sub(cellfun(@(x) isempty(strfind(x, 'stl')), sub));
    dim = unique(cellfun(@(x) size(m.(x), 2), no_stl))';
    if numel(dim) > 1
        dim(dim == 1) = [];
        if numel(dim) > 1
            error('Dimension error in %s.', fn);
        end
    end
    rep = @(v) repmat(v, 1, dim / size(v, 2));
    position = rep(m.position);
    rotation = rep(m.rotation);
    scale = rep(m.scale);
    color = rep(m.color);
    alpha = rep(m.alpha);
    static = rep(m.static);
    id_s = zeros(1, dim) - 1;
    if sum(1 - static) > 0
        if ~isfield(m, 'id')
            error('%s has dynamic obstacles, therefore ID needs to be provided.', fn);
        end
        id_s = m.id;
        if size(id_s, 2) ~= dim
            error('Different models need to provide different IDs in %s', fn);
        end
    end
    map3d_struct_0 = [map3d_struct_0, [position; rotation; scale; color; alpha; static; id_s]]; %#ok<AGROW>
    model_stls = [model_stls, repmat({strtrim(char(m.stl))}, 1, dim)]; %#ok<AGROW>
end
ind_terrain = find(cellfun(@(x) ~isempty(strfind(x, 'terrain')), field_names))';

rng_or_default = @(r) ifelse_range(r);
[x_range, activate_x] = rng_or_default(s.x_range);
[y_range, activate_y] = rng_or_default(s.y_range);
[z_range, activate_z] = rng_or_default(s.z_range);

[map3d_struct_0_, model_stls_] = generate_map3d_from_range(x_range, s.x_color, s.x_alpha, activate_x, ...
    y_range, s.y_color, s.y_alpha, activate_y, ...
    z_range, s.z_color, s.z_alpha, activate_z);
% Upstream concatenates "cube.stl" string scalars; in Octave they are chars
% joined end to end, so split them back into one name per model.
if ischar(model_stls_)
    model_stls_ = regexp(model_stls_, '[^\s]+?\.stl', 'match', 'ignorecase');
end
map3d_struct_0 = [map3d_struct_0, map3d_struct_0_];
model_stls = [model_stls, model_stls_];
end

function [r, act] = ifelse_range(r)
if isempty(r)
    r = [0, 1];
    act = false;
else
    act = true;
end
end
