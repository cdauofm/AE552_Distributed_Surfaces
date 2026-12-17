
function Results = AVL_results(Cond)

    % Reads AVL output files and returns aerodynamic results.
    %
    % Cond.rho = air density (kg/m^3)
    % Cond.V   = freestream velocity (m/s)
    %
    % Files:
    %   forces.txt = AVL total forces output
    %   strips.txt = AVL strip forces output

    % Read total forces

    fname = 'forces.txt';

    assert(isfile(fname),'AVL forces.txt not found.');

    txt = fileread(fname);

    % Extract values using their AVL labels
    Results.Sref = getValue(txt,'Sref');
    Results.Cref = getValue(txt,'Cref');
    Results.Bref = getValue(txt,'Bref');

    Results.alpha = getValue(txt,'Alpha');
    Results.beta  = getValue(txt,'Beta');
    Results.Mach  = getValue(txt,'Mach');

    % Force coefficients
    Results.CX = getValue(txt,'CXtot');
    Results.CY = getValue(txt,'CYtot');
    Results.CZ = getValue(txt,'CZtot');

    Results.CL = getValue(txt,'CLtot');
    Results.CD = getValue(txt,'CDtot');

    % Moment coefficients
    Results.Cl = getValue(txt,'Cltot');
    Results.Cm = getValue(txt,'Cmtot');
    Results.Cn = getValue(txt,'Cntot');

    % Additional aerodynamic quantities
    Results.CDvis = getValue(txt,'CDvis');
    Results.CDind = getValue(txt,'CDind');
    Results.CLff  = getValue(txt,'CLff');
    Results.CDff  = getValue(txt,'CDff');

    % Dimensional forces and moments

    if nargin >= 1 && isfield(Cond,'rho') && isfield(Cond,'V')

        rho = Cond.rho;
        V = Cond.V;

        q = 0.5*rho*V^2;

        Results.q = q;

        % Forces
        Results.Lift = q*Results.Sref*Results.CL;
        Results.Drag = q*Results.Sref*Results.CD;
        Results.Side = q*Results.Sref*Results.CY;

        % Moments
        Results.Mx = q*Results.Sref*Results.Bref*Results.Cl;
        Results.My = q*Results.Sref*Results.Cref*Results.Cm;
        Results.Mz = q*Results.Sref*Results.Bref*Results.Cn;

    end

    % Read strip forces

    fname = 'strips.txt';

    assert(isfile(fname),'AVL strips.txt not found.');

    Results.Wing.Raw = fileread(fname);

    fprintf('AVL results successfully read.\n');

end

% Extract a numerical value associated with an AVL label

function value = getValue(txt,label)

    % Supports decimal and scientific notation
    number = '[-+]?(?:\d+\.?\d*|\.\d+)(?:[EeDd][-+]?\d+)?';
    
    pattern = ['(?<![A-Za-z])' regexptranslate('escape',label) ...
           '\s*=\s*(' number ')'];

    match = regexp(txt,pattern,'tokens','once');

    if isempty(match)
        error('Could not find AVL output variable: %s',label);
    end

    value = str2double(regexprep(match{1},'[Dd]','E'));

end
