function status = AVL_run(Cond, defl)
    % defl = control deflections in the order AVL numbers them:
    % [L_Aileron_1..n, R_Aileron_1..n, elevator, rudder]  (deg)
    geom_file = 'aircraft.avl';
    cmd_file  = 'aircraft_commands.txt';
    if isfile('avl.exe')
        avl_file = 'avl.exe';
    elseif isfile('avl.sh')
        avl_file = 'avl.sh';
    else
        error('AVL not found: expected avl.exe or avl.sh in %s', pwd);
    end
    assert(isfile(geom_file),'Geometry file not found.');

    % Remove old outputs so AVL doesn't prompt about overwriting
    for f = {'forces.txt','strips.txt','stability.txt'}
        if isfile(f{1}), delete(f{1}); end
    end

    cmds = {sprintf('LOAD %s',geom_file)
            'PLOP'; 'G F'; ''  % graphics off, back to main menu
            'OPER'
            sprintf('A A %g',Cond.alpha)
            sprintf('B B %g',Cond.beta)};
    for i = 1:numel(defl)
        cmds{end+1,1} = sprintf('D%d D%d %g',i,i,defl(i)); %#ok<AGROW>
    end
    cmds = [cmds; {'X'; 'FT'; 'forces.txt'; 'FS'; 'strips.txt'; ...
                   'ST'; 'stability.txt'; ''; 'QUIT'}];

    fid = fopen(cmd_file,'w');
    fprintf(fid,'%s\n',cmds{:});
    fclose(fid);
    
    if ispc
        cmd = sprintf('cd /d "%s" && "%s" < %s', pwd, avl_file, cmd_file);
    else
        cmd = sprintf('cd "%s" && ./%s < %s', pwd, avl_file, cmd_file);
    end
    [status,output] = system(cmd);
    if (status ~= 0)
        fprintf('%s\n',output); % debug help, but FILLS THE CMD WINDOW
    end
    
    assert(isfile('forces.txt') && isfile('strips.txt'),'AVL produced no output.');
end