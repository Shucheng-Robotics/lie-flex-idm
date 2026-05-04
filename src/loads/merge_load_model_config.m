function out = merge_load_model_config(base, override)
%MERGE_LOAD_MODEL_CONFIG Recursively merge two load-model structs.
%   out = merge_load_model_config(base, override) keeps every field from base
%   unless override provides a replacement. Nested structs are merged fieldwise.

out = base;
if nargin < 2 || isempty(override)
    return;
end
if ~isstruct(override)
    error('merge_load_model_config:InvalidOverride', 'Override must be a struct.');
end
names = fieldnames(override);
for i = 1:numel(names)
    name = names{i};
    if isfield(out, name) && isstruct(out.(name)) && isstruct(override.(name))
        out.(name) = merge_load_model_config(out.(name), override.(name));
    else
        out.(name) = override.(name);
    end
end
end
