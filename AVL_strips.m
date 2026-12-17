function S = AVL_strips(fname)
    if nargin < 1, fname = 'strips.txt'; end
    lines = splitlines(fileread(fname));
    rows = []; names = {}; surf = ''; inTable = false;

    for i = 1:numel(lines)
        L = lines{i};
        tok = regexp(L,'Surface #\s*\d+\s+(.*?)\s*$','tokens','once');
        if ~isempty(tok)
            surf = tok{1}; inTable = false; continue
        end
        if contains(L,'Strip Forces referred')
            inTable = true; continue
        end
        if inTable
            v = sscanf(L,'%f').'; % header line returns empty
            if numel(v) == 15
                rows(end+1,:) = v; %#ok<AGROW>
                names{end+1,1} = surf; %#ok<AGROW>
            end
        end
    end

    S = array2table(rows,'VariableNames', ...
        {'j','Xle','Yle','Zle','Chord','Area','c_cl','ai','cl_norm', ...
         'cl','cd','cdv','cm_c4','cm_LE','CPx'});
    S.Surface = names;
end