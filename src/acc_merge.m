function base = acc_merge(base, extra)
%ACC_MERGE  Recursively merge the fields of EXTRA into the struct BASE.

if isempty(extra)
    return;
end
f = fieldnames(extra);
for i = 1:numel(f)
    name = f{i};
    if isfield(base, name) && isstruct(base.(name)) && isstruct(extra.(name))
        base.(name) = acc_merge(base.(name), extra.(name));
    else
        base.(name) = extra.(name);
    end
end
end
