% A function which takes in basic geometry and surface deflections  and returns an AVL case for that
% aircraft

function file = AVL_case(Cond, Ail, Elevator, Rudder)
    % Generates an AVL run case file for the aircraft.
    %
    % Cond     = flight conditions structure
    % Ail      = aileron deflections structure
    % Elevator = elevator deflection (deg)
    % Rudder   = rudder deflection (deg)
    %
    % Expected Cond fields:
    %   .alpha  = angle of attack (deg)
    %   .beta   = sideslip angle (deg)
    %   .Mach   = Mach number
    %   .V      = freestream velocity (m/s)
    %   .rho    = air density (kg/m^3)
    %
    % Expected Ail fields:
    %   .Right_1, .Left_1, .Right_2, .Left_2, etc.
    %
    % Control deflections are in degrees.

    % Aircraft reference values
    Sref = Cond.Sref;
    Cref = Cond.Cref;
    Bref = Cond.Bref;

    Xref = Cond.Xref;
    Yref = 0;
    Zref = 0;

    % Flight conditions
    alpha = Cond.alpha;
    beta = Cond.beta;
    Mach = Cond.Mach;
    V = Cond.V;
    rho = Cond.rho;

    % Dynamic pressure
    q = 0.5*rho*V^2;

    % Reference angular rates
    p = 0;
    r = 0;

    % Create case file
    file = '';

    file = [file sprintf('Aircraft\n\n')];

    file = [file sprintf('----------------------------------------\n')];
    file = [file sprintf('Run case 1\n\n')];

    % Flight conditions
    file = [file sprintf('Alpha        ->  %.6g\n',alpha)];
    file = [file sprintf('Beta         ->  %.6g\n',beta)];
    file = [file sprintf('Mach         ->  %.6g\n',Mach)];

    file = [file sprintf('pb/2V        ->  %.6g\n',p*Bref/(2*V))];
    file = [file sprintf('qc/2V        ->  0.0\n')];
    file = [file sprintf('rb/2V        ->  %.6g\n\n',r*Bref/(2*V))];

    % Control surface deflections
    file = [file sprintf('----------------------------------------\n')];
    file = [file sprintf('Control deflections\n\n')];

    % Ailerons
    names = fieldnames(Ail);

    for i = 1:numel(names)
        file = [file sprintf('%s -> %.6g\n', ...
            names{i}, Ail.(names{i}))];
    end

    % Elevator and rudder
    file = [file sprintf('elevator -> %.6g\n',Elevator)];
    file = [file sprintf('rudder   -> %.6g\n',Rudder)];

    file = [file sprintf('\n----------------------------------------\n')];

    % Reference parameters
    file = [file sprintf('Sref = %.6g\n',Sref)];
    file = [file sprintf('Cref = %.6g\n',Cref)];
    file = [file sprintf('Bref = %.6g\n',Bref)];

    file = [file sprintf('Xref = %.6g\n',Xref)];
    file = [file sprintf('Yref = %.6g\n',Yref)];
    file = [file sprintf('Zref = %.6g\n',Zref)];

    file = [file sprintf('Density = %.6g\n',rho)];
    file = [file sprintf('Velocity = %.6g\n',V)];
    file = [file sprintf('Dynamic pressure = %.6g\n',q)];

    % Write to disk
    fname = 'aircraft.run';

    fid = fopen(fname,'w');

    if fid < 0
        warning('Could not open %s for writing; file text returned only.',fname);
    else
        fprintf(fid,'%s',file);
        fclose(fid);
    end

end
