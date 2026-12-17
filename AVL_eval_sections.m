%% Local function
function m = AVL_eval_sections(u, type)
    % Runs AVL for deflections u and returns section loads (column)
    % type specifies distribution (2 = eff, 3 = mom, else = std)
    Cond = evalin('base','Cond');
    toAVL = evalin('base','toAVL');
    b = evalin('base','b');
    surf_s = evalin('base','surf_s');  surf_q = evalin('base','surf_q');
    surf_e = evalin('base','surf_e');
    AVL_run(Cond, toAVL(u));
    St = AVL_strips();
    m = Section_loads(St, Cond, b, surf_s, surf_e, surf_q, 1, 0, type);
    m = m(:);
end