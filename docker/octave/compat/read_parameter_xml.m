function [map3d_faces, map3d_struct, model_stls, params,...
    position0, param_simulink,...
    terrain, terrain_params] = read_parameter_xml(file_name_xml, ps_mofify, flag_write)
%READ_PARAMETER_XML GNU Octave port of the upstream CoFlyers XML reader.
%   Same interface and the same side effects as
%   utils/xml_read/read_parameter_xml.m: it reads the XML parameter file,
%   applies the parameter overrides in ps_mofify, builds the map and writes
%   the auto-generated *_parameters.m / *_generate_desire.m / *_one.m /
%   *_average.m files of the prototype simulator.
%   The upstream version relies on MATLAB-only features (string arrays,
%   xmlread through Java, contains, strlength); this port uses char arrays
%   and cell arrays of char instead. The numerical modules are untouched.
%   eval is used on purpose, as in the upstream reader: the values in the
%   CoFlyers XML files are MATLAB expressions by design (e.g. references to
%   other parameters, zeros(3,n), map generation calls), and they come only
%   from the user's own XML configuration files.

if nargin < 1 || isempty(file_name_xml)
    file_name_xml = 'xml_config_files/parameters.xml';
end
if nargin < 2 || isempty(ps_mofify)
    ps_mofify = struct('param_name_s', {{}}, 'param_value_s', {{}});
end
if nargin < 3
    flag_write = true;
end
file_name_xml = strrep(char(file_name_xml), '\', '/');

first_name = 'CoFlyers';
%%% Parse XML into a tree and then into the struct CoFlyers + deferred list
tree = coflyers_parse_xml_tree(file_name_xml);
[CoFlyers, param_string] = coflyers_tree_to_struct(tree, first_name);
init_map = false;
% map3d_faces / map3d_struct stay undefined until the map is generated, so
% that values referring to them are deferred exactly as upstream.
terrain = []; terrain_params = [];

%%% Apply overrides (GUI / auto-tuning / batch processing)
names_mod = coflyers_to_cellstr(ps_mofify.param_name_s);
values_mod = coflyers_to_cellstr(ps_mofify.param_value_s);
for ii = 1:numel(values_mod)
    param_value = values_mod{ii};
    param_name = names_mod{ii};
    try
        eval([param_name, ';']);
    catch
        error('The name of parameter %s is wrong.', param_name);
    end
    eval([param_name, ' = ', param_value, ';']);
    keep = ~strcmp(param_string(2, :), param_name);
    param_string = param_string(:, keep);
end

%%% Models and terrain of the map module
is_model_fn = @(ps) cellfun(@(n) ~isempty(strfind(n, [first_name, '.map.model'])) && ...
    ~isempty(strfind(n, '.stl')), ps(2, :));
is_terrain_fn = @(ps) cellfun(@(n) ~isempty(strfind(n, [first_name, '.map.terrain.'])), ps(2, :));
if sum(is_terrain_fn(param_string)) > 1
    error('The number of terrain models can only be less than or equal to 1.');
end
num_model = sum(is_model_fn(param_string)) + sum(is_terrain_fn(param_string));

%%% Resolve values that reference other parameters (MATLAB commands)
count = 1;
while size(param_string, 2) > num_model
    is_model = is_model_fn(param_string);
    ind_delete = [];
    for s = 1:size(param_string, 2)
        if is_model(s)
            continue
        end
        field_string = param_string{2, s};
        field_value = param_string{1, s};
        others = param_string(2, :);
        if any(cellfun(@(n) ~isempty(strfind(field_value, n)), others))
            continue
        end
        dot_idx = find(field_string == '.', 1, 'last');
        prefix = field_string(1:dot_idx);
        outs = strsplit(field_string(dot_idx+1:end), '-');
        lhs = strjoin(cellfun(@(x) [prefix, x], outs, 'UniformOutput', false), ',');
        str_eval = ['[', lhs, '] = ', strrep(field_value, '...', ''), ';'];
        try
            eval(str_eval);
            ind_delete = [ind_delete, s]; %#ok<AGROW>
        catch
        end
    end
    param_string(:, ind_delete) = [];

    %%% Safety net: a bare word that is not a function in Octave (e.g. a
    %%% colormap name missing from the path) is kept as a char value instead
    %%% of looping until the 100-pass error.
    if isempty(ind_delete)
        is_model = is_model_fn(param_string);
        is_terrain = is_terrain_fn(param_string);
        for s = size(param_string, 2):-1:1
            v = param_string{1, s};
            if ~is_model(s) && ~is_terrain(s) && ~isempty(regexp(v, '^\s*[A-Za-z]\w*\s*$', 'once')) ...
                    && isempty(strfind(v, '.'))
                eval([param_string{2, s}, ' = strtrim(v);']);
                param_string(:, s) = [];
            end
        end
    end

    count = count + 1;
    if count > 100
        msg = sprintf('Cannot deal with the MATLAB command of %s in %s.\n', param_string{:});
        error('%s file error.\n%s', file_name_xml, msg);
    end

    %%% Get map
    temp = cellfun(@(n) ~isempty(strfind(n, '.map.')), param_string(2, :)) | ...
        cellfun(@(v) ~isempty(strfind(v, '.map.')) || ~isempty(strfind(v, 'map3d_faces')) || ...
        ~isempty(strfind(v, 'map3d_struct')), param_string(1, :));
    if ~init_map && (sum(temp) == numel(temp) || size(param_string, 2) == num_model)
        [map3d_struct_0, model_stls, ~, ind_terrain] = read_map_param_struct(CoFlyers.map);
        [map3d_faces, map3d_struct] = generate_map3d_from_struct(map3d_struct_0, model_stls);
        init_map = true;
        if ~isempty(ind_terrain)
            [terrain, terrain_params] = get_terrain(coflyers_find_file(CoFlyers.map.terrain.png), ...
                CoFlyers.map.terrain.position, CoFlyers.map.terrain.scale);
        end
    end
end
if ~init_map
    [map3d_struct_0, model_stls, ~, ind_terrain] = read_map_param_struct(CoFlyers.map);
    [map3d_faces, map3d_struct] = generate_map3d_from_struct(map3d_struct_0, model_stls);
    if ~isempty(ind_terrain)
        [terrain, terrain_params] = get_terrain(coflyers_find_file(CoFlyers.map.terrain.png), ...
            CoFlyers.map.terrain.position, CoFlyers.map.terrain.scale);
    end
end
position0 = CoFlyers.position__;
param_simulink = CoFlyers.simulink;

CoFlyers = coflyers_remove_xxx(CoFlyers);
params = CoFlyers;

%%% Check params
if size(position0, 1) ~= 3 || size(position0, 2) ~= CoFlyers.number
    error('XML parameter file error: the dimension of ''position__'' must be exactly 3 x number.');
end
if ~isfield(CoFlyers.evaluation, CoFlyers.evaluation_metric_type)
    error('XML parameter file error: unknown type ''%s''.', CoFlyers.evaluation_metric_type);
end
if ~isfield(CoFlyers.swarm, CoFlyers.swarm_algorithm_type)
    error('XML parameter file error: unknown type ''%s''.', CoFlyers.swarm_algorithm_type);
end
if ~isfield(CoFlyers.motion, CoFlyers.motion_model_type)
    error('XML parameter file error: unknown type ''%s''.', CoFlyers.motion_model_type);
end

if ~flag_write
    return
end

%%% Path of the prototype simulator (the upstream read_parameter_xml.m)
path_simulator = fileparts(fileparts(fileparts(which('main_rapid_prototyping'))));
path_simulator = fullfile(path_simulator, 'Prototype_Simulator');
if ~exist(path_simulator, 'dir')
    path_simulator = fileparts(which('main_rapid_prototyping'));
end

[values, values_name, modules_name] = coflyers_values_and_names(params);
coflyers_write_params(fullfile(path_simulator, 'combine_modules'), 'setting_parameters', values, values_name);

for ii = 1:numel(modules_name)
    module_name = modules_name{ii};
    if strcmp(module_name, 'simulink')
        break;
    end
    [values, values_name, submodules_name] = coflyers_values_and_names(params.(module_name));
    dir_name_2 = fullfile(path_simulator, 'lower_layers', [module_name, '_module']);
    coflyers_write_params(dir_name_2, [module_name, '_module_parameters'], values, values_name);
    for jj = 1:numel(submodules_name)
        submodule_name = submodules_name{jj};
        if strcmp(module_name, 'map') && (strcmp(submodule_name, 'terrain') || ~isempty(strfind(submodule_name, 'model')))
            break;
        end
        [values, values_name] = coflyers_values_and_names(params.(module_name).(submodule_name));
        coflyers_write_params(fullfile(dir_name_2, [submodule_name, '_module']), ...
            [submodule_name, '_module_parameters'], values, values_name);
    end
end

%%% Dispatchers of the swarm and evaluation modules
names_swarm = coflyers_struct_fields(CoFlyers.swarm);
coflyers_write_dispatch(fullfile(path_simulator, 'lower_layers', 'swarm_module', 'swarm_module_generate_desire.m'), ...
    '[command_upper_s,control_mode_s] = swarm_module_generate_desire(swarm_algorithm_type, t, states, sample_time, sensor_data_s, map3d_struct, terrain, terrain_params)', ...
    'swarm_algorithm_type', names_swarm, ...
    '[command_upper_s,control_mode_s] = %s_module_generate_desire(t, states, sample_time, sensor_data_s, map3d_struct, terrain, terrain_params);', ...
    'command_upper_s = [];\n\t\tcontrol_mode_s = [];');
names_eva = coflyers_struct_fields(CoFlyers.evaluation);
coflyers_write_dispatch(fullfile(path_simulator, 'lower_layers', 'evaluation_module', 'evaluation_module_one.m'), ...
    'values = evaluation_module_one(evaluation_metric_type, t, states, map3d_faces, map3d_struct, terrain, terrain_params)', ...
    'evaluation_metric_type', names_eva, ...
    'values = %s_module_one(t, states, map3d_faces, map3d_struct, terrain, terrain_params);', 'values = [];');
coflyers_write_dispatch(fullfile(path_simulator, 'lower_layers', 'evaluation_module', 'evaluation_module_average.m'), ...
    'values = evaluation_module_average(evaluation_metric_type, time_series, values_series)', ...
    'evaluation_metric_type', names_eva, ...
    'values = %s_module_average(time_series, values_series);', 'values = [];');
for ii = 1:numel(names_swarm)
    f = fullfile(path_simulator, 'lower_layers', 'swarm_module', [names_swarm{ii}, '_module'], ...
        [names_swarm{ii}, '_module_generate_desire.m']);
    if ~exist(f, 'file')
        error('Swarm submodule %s has no %s (template generation is not ported to Octave).', names_swarm{ii}, f);
    end
end
for ii = 1:numel(names_eva)
    f = fullfile(path_simulator, 'lower_layers', 'evaluation_module', [names_eva{ii}, '_module'], ...
        [names_eva{ii}, '_module_one.m']);
    if ~exist(f, 'file')
        error('Evaluation submodule %s has no %s (template generation is not ported to Octave).', names_eva{ii}, f);
    end
end
% Make Octave reload the regenerated functions
clear -f setting_parameters swarm_module_generate_desire evaluation_module_one evaluation_module_average
clear -f *_module_parameters
end

%% ======================================================================
function c = coflyers_to_cellstr(x)
if isempty(x)
    c = {};
elseif ischar(x)
    c = {x};
elseif iscell(x)
    c = cellfun(@(v) coflyers_value_to_char(v), x, 'UniformOutput', false);
else
    c = arrayfun(@(v) num2str(v, 17), x, 'UniformOutput', false);
end
end

function s = coflyers_value_to_char(v)
if ischar(v)
    s = v;
else
    s = num2str(v, 17);
end
end

function tree = coflyers_parse_xml_tree(file_name)
txt = fileread(file_name);
txt = regexprep(txt, '<!--[\s\S]*?-->', '');
txt = regexprep(txt, '<\?[\s\S]*?\?>', '');
toks = regexp(txt, '<(?<close>/?)(?<name>[A-Za-z_][\w\-\.]*)(?<attrs>(?:\s+[\w\-]+\s*=\s*"[^"]*")*)\s*(?<self>/?)>', 'names');
root = struct('Name', '#root', 'Value', [], 'Children', {{}}, 'IsContainer', true);
stack = {root};
for k = 1:numel(toks)
    tk = toks(k);
    is_close = ~isempty(tk.close);
    name = tk.name;
    attrs = tk.attrs;
    self_close = ~isempty(tk.self);
    if is_close
        node = stack{end};
        stack(end) = [];
        stack{end}.Children{end+1} = node;
        continue
    end
    val = regexp(attrs, 'value\s*=\s*"([^"]*)"', 'tokens', 'once');
    if isempty(val)
        val = [];
    else
        % XML attribute-value normalisation: whitespace characters -> space
        val = regexprep(val{1}, '[\r\n\t]', ' ');
        val = strrep(strrep(strrep(strrep(strrep(val, '&lt;', '<'), '&gt;', '>'), '&quot;', '"'), '&apos;', ''''), '&amp;', '&');
    end
    node = struct('Name', name, 'Value', val, 'Children', {{}}, 'IsContainer', ~self_close);
    if self_close
        stack{end}.Children{end+1} = node;
    else
        stack{end+1} = node; %#ok<AGROW>
    end
end
tree = stack{1}.Children{1};
end

function [result1, result2] = coflyers_tree_to_struct(node, prefix)
result1 = struct();
result2 = cell(2, 0);
count_model = 1;
for i = 1:numel(node.Children)
    ch = node.Children{i};
    name_str = ch.Name;
    if strcmp(name_str, 'model') && strcmp(prefix, 'CoFlyers.map')
        name_str = sprintf('model%d', count_model);
        count_model = count_model + 1;
    end
    full = [prefix, '.', name_str];
    if ~isempty(ch.Value)
        [ok, v] = coflyers_try_eval(ch.Value);
        if ok && isempty(strfind(name_str, '-'))
            result1.(name_str) = v;
        else
            parts = strsplit(name_str, '-');
            for j = 1:numel(parts)
                result1.(parts{j}) = ch.Value;
            end
            result2(:, end+1) = {ch.Value; full}; %#ok<AGROW>
        end
    end
    % A non-self-closing element is a (possibly empty) sub-module, as with
    % xmlread, which reports its whitespace text node as a child.
    if ~isempty(ch.Children) || (ch.IsContainer && isempty(ch.Value))
        [a, b] = coflyers_tree_to_struct(ch, full);
        result1.(name_str) = a;
        result2 = [result2, b]; %#ok<AGROW>
    end
end
end

function [ok__, v__] = coflyers_try_eval(str__)
ok__ = true;
v__ = [];
try
    v__ = eval(['[', str__, '];']);
catch
    ok__ = false;
end
end

function s = coflyers_remove_xxx(s)
fn = fieldnames(s);
for i = 1:numel(fn)
    n = fn{i};
    if numel(n) > 2 && strcmp(n(end-1:end), '__')
        s = rmfield(s, n);
    elseif isstruct(s.(n))
        s.(n) = coflyers_remove_xxx(s.(n));
    end
end
end

function [values, values_name, subfields_name] = coflyers_values_and_names(p)
values = {};
values_name = {};
subfields_name = {};
fn = fieldnames(p);
for i = 1:numel(fn)
    d = p.(fn{i});
    if ~isstruct(d)
        values_name{end+1} = fn{i}; %#ok<AGROW>
        values{end+1} = d; %#ok<AGROW>
    else
        subfields_name{end+1} = fn{i}; %#ok<AGROW>
    end
end
end

function names = coflyers_struct_fields(s)
fn = fieldnames(s);
names = fn(cellfun(@(x) isstruct(s.(x)), fn))';
end

function coflyers_write_params(dir_name, file_name, values, values_name)
if ~exist(dir_name, 'dir')
    mkdir(dir_name);
end
fid = fopen(fullfile(dir_name, [file_name, '.m']), 'w');
fprintf(fid, 'function [%s] = %s()\n', strjoin(values_name, ',...\n'), file_name);
fprintf(fid, ['%%%s \n%% Automatically generated by read_parameter_xml.m (Octave port)\n', ...
    '%% Every time read_parameter_xml.m is run, this function will be generated\n'], upper(file_name));
for i = 1:numel(values_name)
    v = values{i};
    if islogical(v)
        v = double(v);
    end
    if numel(v) == 1
        fprintf(fid, '%s = ', values_name{i});
    else
        fprintf(fid, '%s = [', values_name{i});
    end
    for j = 1:size(v, 1)
        for k = 1:size(v, 2)
            if isnumeric(v(j, k))
                fprintf(fid, '%.12f', v(j, k));
            elseif ischar(v(j, k))
                if v(j, k) == ''''
                    fprintf(fid, '''''''''');
                else
                    fprintf(fid, '''%c''', v(j, k));
                end
            end
            if k ~= size(v, 2)
                fprintf(fid, ', ');
            end
        end
        if j ~= size(v, 1)
            fprintf(fid, '\n');
        end
    end
    if numel(v) == 1
        fprintf(fid, ';\n');
    else
        fprintf(fid, '];\n');
    end
end
fprintf(fid, '\n\nend');
fclose(fid);
end

function coflyers_write_dispatch(file_fullpath, signature, switch_var, names, call_fmt, otherwise_str)
fid = fopen(file_fullpath, 'w');
fprintf(fid, 'function %s\n', signature);
fprintf(fid, '%% Automatically generated by read_parameter_xml.m (Octave port)\n');
fprintf(fid, 'switch %s\n', switch_var);
for i = 1:numel(names)
    fprintf(fid, '\tcase ''%s''\n', names{i});
    fprintf(fid, ['\t\t', call_fmt, '\n'], names{i});
end
fprintf(fid, '\totherwise\n');
fprintf(fid, ['\t\t', otherwise_str, '\n']);
fprintf(fid, 'end\n\nend');
fclose(fid);
end

function f = coflyers_find_file(f)
% MATLAB's imread searches the path; Octave's imread does not.
f = char(f);
if ~isempty(f) && ~isfile(f)
    p = file_in_loadpath(f);
    if ~isempty(p)
        f = p;
    end
end
end
