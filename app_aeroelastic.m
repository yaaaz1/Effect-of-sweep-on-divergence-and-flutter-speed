function app_aeroelastic
% App built from the course programmes:
%   Model 1: prog.m            - straight wing, 2-DoF (V-f, V-g, Lambda = 0)
%   Model 2: prog2.m / prog3.m - swept wing, 2-DoF (V-f, V-g, Vdiv and Vflu vs Lambda)
%   Model 3: prog4.m           - swept wing, 3-DoF (V-f, V-g, Vdiv and Vflu vs Lambda)

fig = uifigure('Name', 'Aeroelasticity - straight and swept wing', ...
    'Position', [50 50 1420 840]);
mainGL = uigridlayout(fig, [1 2]);
mainGL.ColumnWidth = {330, '1x'};

%% PARAMETER PANEL
pan = uipanel(mainGL, 'Title', 'Parameters', 'FontWeight', 'bold');
cg = uigridlayout(pan, [18 1]);
cg.RowHeight = {18,26, 18,40, 18,26, 18,26, 18,26, 18,24, 30,30, 18, 26, 220, '1x'};
cg.RowSpacing = 4;

uilabel(cg, 'Text', 'Registration number');
edReg = uieditfield(cg, 'text', 'Value', '2211346');

uilabel(cg, 'Text', 'Model');
ddModel = uidropdown(cg, 'Items', {'Straight wing 2-DoF (prog.m)', ...
    'Swept wing 2-DoF (prog2.m, prog3.m)', 'Swept wing 3-DoF (prog4.m)'}, ...
    'ItemsData', [1 2 3], 'Value', 2, 'ValueChangedFcn', @(~,~) onModelChange());

uilabel(cg, 'Text', 'Maximum speed [m/s]');
edVmax = uieditfield(cg, 'numeric', 'Value', 500, 'Limits', [10 2000]);

uilabel(cg, 'Text', 'Speed step [m/s]');
edStep = uieditfield(cg, 'numeric', 'Value', 0.2, 'Limits', [0.01 10]);

uilabel(cg, 'Text', 'Sweep angle for V-f and V-g plots');
sldLam = uislider(cg, 'Limits', [-30 30], 'Value', 0, 'MajorTicks', -30:5:30, ...
    'MinorTicks', [], 'ValueChangedFcn', @(~,~) onSlider());
lblLam = uilabel(cg, 'Text', 'Lambda = 0 deg');

chkLeg = uicheckbox(cg, 'Text', 'Show legend', 'Value', false, ...
    'ValueChangedFcn', @(~,~) plotAll());
uibutton(cg, 'Text', 'Compute', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) runCalc());
uibutton(cg, 'Text', 'Export', 'ButtonPushedFcn', @(~,~) exportAll());

uilabel(cg, 'Text', 'Speed for frequency and damping table [m/s]');
edVtab = uieditfield(cg, 'numeric', 'Value', 100, 'Limits', [1 2000], ...
    'ValueChangedFcn', @(~,~) updateFD());
tblFD = uitable(cg, 'RowName', {});

tbl = uitable(cg, 'RowName', {});

%% PLOTS
tg = uitabgroup(mainGL);
tab1 = uitab(tg, 'Title', 'Critical speeds');
g1 = uigridlayout(tab1, [1 1]);
axCrit = uiaxes(g1);

tab2 = uitab(tg, 'Title', 'V-f and V-g');
g2 = uigridlayout(tab2, [2 1]);
axF = uiaxes(g2);
axD = uiaxes(g2);

R = [];   % results of the last computation

runCalc();

%% CALLBACKS
    function runCalc()
        reg = strtrim(edReg.Value);
        if numel(reg) < 3 || ~all(isstrprop(reg, 'digit'))
            uialert(fig, 'Enter at least 3 digits.', 'Invalid registration number');
            return
        end
        P.d1 = str2double(reg(end));
        P.d2 = str2double(reg(end-1));
        P.d3 = str2double(reg(end-2));
        P.Vel = 1 : edStep.Value : edVmax.Value;

        model = ddModel.Value;
        if model == 1
            Lam = 0;
        else
            Lam = -30 : 5 : 30;
        end
        R = computeModel(model, Lam, P);

        tbl.ColumnName = {'Lambda [deg]', 'Vdiv [m/s]', 'Vflu [m/s]'};
        if model == 1
            tbl.Data = [];
        else
            tbl.Data = [R.Lam(:), round(R.Vdiv(:), 2), round(R.Vflu(:), 2)];
        end
        plotAll();
    end

    function onModelChange()
        if ddModel.Value == 1
            sldLam.Enable = 'off';
        else
            sldLam.Enable = 'on';
        end
        runCalc();
    end

    function onSlider()
        sldLam.Value = 5 * round(sldLam.Value / 5);
        lblLam.Text = sprintf('Lambda = %d deg', sldLam.Value);
        plotAll();
    end

    function updateFD()
        if isempty(R), return; end
        [~, iV] = min(abs(R.Vel - edVtab.Value));
        [~, iL] = min(abs(R.Lam - sldLam.Value));
        tblFD.ColumnName = {'Mode', 'f [Hz]', 'Damping ratio [%]'};
        tblFD.Data = [(1:R.nM)', round(squeeze(R.freq(:, iV, iL)), 3), ...
                      round(squeeze(R.damp(:, iV, iL)), 3)];
    end

    function plotAll()
        if isempty(R), return; end
        leg = chkLeg.Value;
        modeNames = arrayfun(@(k) sprintf('Mode %d', k), 1:R.nM, 'UniformOutput', false);

        % critical speeds vs sweep angle
        cla(axCrit);
        if R.model == 1
            title(axCrit, 'Straight wing: divergence and flutter speeds are not part of prog.m');
            grid(axCrit, 'on');
        else
            plot(axCrit, R.Lam, R.Vdiv, '-bo', 'LineWidth', 1.5); hold(axCrit, 'on');
            plot(axCrit, R.Lam, R.Vflu, '-rs', 'LineWidth', 1.5); hold(axCrit, 'off');
            title(axCrit, 'Critical speeds vs sweep angle');
            xlabel(axCrit, 'Lambda [deg]'); ylabel(axCrit, 'Speed [m/s]');
            grid(axCrit, 'on');
            if leg, legend(axCrit, {'Divergence', 'Flutter'}, 'Location', 'best');
            else, legend(axCrit, 'off'); end
        end

        % V-f and V-g at the angle chosen with the sweep
        [~, iL] = min(abs(R.Lam - sldLam.Value));
        lamVal = R.Lam(iL);

        cla(axF);
        plot(axF, R.Vel, squeeze(R.freq(:,:,iL))', 'LineWidth', 1.1);
        title(axF, sprintf('Frequency vs speed (Lambda = %g deg)', lamVal));
        xlabel(axF, 'Speed V [m/s]'); ylabel(axF, 'Frequency [Hz]');
        grid(axF, 'on');
        if leg, legend(axF, modeNames, 'Location', 'best'); else, legend(axF, 'off'); end

        cla(axD);
        D = squeeze(R.damp(:,:,iL))';
        jump = [false(1, R.nM); abs(diff(D, 1, 1)) > 50];   % avoid vertical lines at mode switches
        D(jump) = NaN;
        plot(axD, R.Vel, D, 'LineWidth', 1.1); hold(axD, 'on');
        yline(axD, 0, 'r', 'LineWidth', 1.2);
        if R.model ~= 1
            if ~isnan(R.Vdiv(iL)), xline(axD, R.Vdiv(iL), '--m', 'LineWidth', 1.2); end
            if ~isnan(R.Vflu(iL)), plot(axD, R.Vflu(iL), 0, 'bo', 'MarkerFaceColor', 'b'); end
        end
        hold(axD, 'off');
        ylim(axD, [-105 105]);
        title(axD, sprintf('Damping ratio vs speed (Lambda = %g deg)', lamVal));
        xlabel(axD, 'Speed V [m/s]'); ylabel(axD, 'Damping ratio [%]');
        grid(axD, 'on');

        updateFD();
    end

    function exportAll()
        if isempty(R)
            uialert(fig, 'Press Compute first.', 'Export');
            return
        end

        % critical speeds (not for the straight-wing model)
        fid = fopen('results.txt', 'w');
        fprintf(fid, 'Lambda [deg]\tVdiv [m/s]\tVflu [m/s]\n');
        if R.model ~= 1
            for k = 1:numel(R.Lam)
                fprintf(fid, '%g\t%.2f\t%.2f\n', R.Lam(k), R.Vdiv(k), R.Vflu(k));
            end
        end
        fclose(fid);

        % frequencies and damping ratio of all modes, every speed, at the sweep angle
        [~, iL] = min(abs(R.Lam - sldLam.Value));
        fid2 = fopen('freq_damp.txt', 'w');
        fprintf(fid2, 'V [m/s]\t');
        fprintf(fid2, 'f%d [Hz]\t', 1:R.nM);
        fprintf(fid2, 'z%d [%%]\t', 1:R.nM);
        fprintf(fid2, '\n');
        for iV = 1:numel(R.Vel)
            fprintf(fid2, '%.2f\t', R.Vel(iV));
            fprintf(fid2, '%.4f\t', R.freq(:, iV, iL));
            fprintf(fid2, '%.4f\t', R.damp(:, iV, iL));
            fprintf(fid2, '\n');
        end
        fclose(fid2);

        exportgraphics(axCrit, 'critical_speeds.png', 'Resolution', 300);
        exportgraphics(axF, 'freq_vs_speed.png', 'Resolution', 300);
        exportgraphics(axD, 'damping_vs_speed.png', 'Resolution', 300);
        uialert(fig, 'Files saved in the working folder.', ...
            'Export complete', 'Icon', 'success');
    end

end

%% COMPUTATION (formulas from the programmes)
function R = computeModel(model, Lam, P)
s = 7.5; c = 2; m = 100; rho = 1.225; a = 2*pi;
Mth = -1.2;     % unsteady pitch-rate term (prog, prog2, prog3, prog4)
z = 0.01;       % 1% structural damping

xf = (0.400 + 0.015*P.d1) * c;
xA = xf - c/4;
EI = (0.75 + 0.06*P.d3) * 6.0e7;
GJ = (0.75 + 0.06*P.d2) * 2.0e6;

Vel = P.Vel;
nV = numel(Vel);
nL = numel(Lam);
if model == 3, nM = 6; else, nM = 4; end

freq = NaN(nM, nV, nL);
damp = NaN(nM, nV, nL);
detK = NaN(nV, nL);

for iL = 1:nL
    Lambda = deg2rad(Lam(iL));
    cL = cos(Lambda);
    sL = sin(Lambda);
    s0 = s / cL;
    aX = xA*sL/s0;

    if model == 3
        %% prog4.m: 3 DoF, phi1 = xi^2, phi2 = xi^3, psi = xi
        a11 = (m*s0*c)/5;
        a12 = (m*c*s0)/6;
        a13 = m*(s0/4)*(c^2/2 - c*xf);
        a22 = (m*c*s0)/7;
        a23 = m*(s0/5)*(c^2/2 - c*xf);
        a33 = m*(s0/3)*(c^3/3 - c^2*xf + xf^2*c);
        A = [a11 a12 a13; a12 a22 a23; a13 a23 a33];
        E = [4*EI/s0^3, 6*EI/s0^3, 0;
             6*EI/s0^3, 12*EI/s0^3, 0;
             0, 0, GJ/s0];
        [alpha, beta] = rayleigh(A, E, z);

        Zf  = {@(x) (x-aX).^2, @(x) (x-aX).^3, @(x) -xA*cL*(x-aX)};
        Akf = {@(x) 2*sL*x/s0, @(x) 3*sL*x.^2/s0, @(x) cL*x};
        Avf = {@(x) x.^2, @(x) x.^3, @(x) 0*x};
        Kint = zeros(3); Cint = zeros(3);
        for j = 1:3
            for k = 1:3
                Kint(j,k) = integral(@(x) Akf{k}(x).*Zf{j}(x), 0, 1);
                Cint(j,k) = integral(@(x) Avf{k}(x).*Zf{j}(x), 0, 1);
            end
        end

        for iV = 1:nV
            V = Vel(iV); q = 0.5*rho*V^2; p = rho*V;
            Ka = q*c*a*s*Kint;
            Ca = 0.5*p*c*a*s*Cint;
            Ca(3,3) = Ca(3,3) - p*c^3*s*Mth/24;
            C = Ca + alpha*A + beta*E;
            K = Ka + E;
            detK(iV,iL) = det(K)/det(E);
            [freq(:,iV,iL), damp(:,iV,iL)] = modalStates(A, K, C);
        end

    else
        %% prog2.m / prog3.m: 2 DoF (h, theta), swept aerodynamics (eq. 7.44)
        a11 = (m*s0*c)/5;
        a12 = (m*s0)/4*(c^2/2 - c*xf);
        a22 = (m*s0)/3*(c^3/3 - c^2*xf + xf^2*c);
        A = [a11 a12; a12 a22];
        E = [4*EI/s0^3, 0; 0, GJ/s0];
        [alpha, beta] = rayleigh(A, E, z);

        for iV = 1:nV
            V = Vel(iV); q = 0.5*rho*V^2; p = rho*V;
            C = [0.5*p*c*a*s*(1/5 - aX/2 + aX^2/3), 0;
                 -0.5*p*c*a*s*xA*cL*(1/4 - aX/3), -p*c^3*s*Mth/24] + alpha*A + beta*E;
            Ka = [2*c*a*cL*sL*q*(1/4 - (2*xA*sL)/(3*s0) + (xA^2*sL^2)/(2*s0^2)), ...
                  c*a*cL^2*q*(s0/4 - (2*xA*sL)/3 + (xA^2*sL^2)/(2*s0));
                 -2*c*a*xA*cL^2*sL*q*(1/3 - (xA*sL)/(2*s0)), ...
                 -c*a*xA*cL^3*q*(s0/3 - (xA*sL)/2)];
            K = Ka + E;
            detK(iV,iL) = det(K)/det(E);
            [freq(:,iV,iL), damp(:,iV,iL)] = modalStates(A, K, C);
        end
    end

    % mode tracking (as in the programmes)
    [freq(:,:,iL), damp(:,:,iL)] = trackModes(freq(:,:,iL), damp(:,:,iL));
end

% divergence: det(K) changes sign
% flutter: damping of an oscillatory mode goes from + to -, accepted only below divergence
Vdiv = NaN(1,nL);
Vflu = NaN(1,nL);
for iL = 1:nL
    for iV = 1:nV-1
        if detK(iV,iL) > 0 && detK(iV+1,iL) <= 0
            d1_ = detK(iV,iL); d2_ = detK(iV+1,iL);
            Vdiv(iL) = Vel(iV) - d1_*(Vel(iV+1)-Vel(iV))/(d2_-d1_);
            break
        end
    end
    for jj = 1:nM
        for iV = 1:nV-1
            if damp(jj,iV,iL) > 0 && damp(jj,iV+1,iL) <= 0 && ...
               freq(jj,iV,iL) > 0.1 && freq(jj,iV+1,iL) > 0.1
                g1 = damp(jj,iV,iL); g2 = damp(jj,iV+1,iL);
                Vf = Vel(iV) - g1*(Vel(iV+1)-Vel(iV))/(g2-g1);
                if (isnan(Vdiv(iL)) || Vf < Vdiv(iL)) && (isnan(Vflu(iL)) || Vf < Vflu(iL))
                    Vflu(iL) = Vf;
                end
                break
            end
        end
    end
end

R.model = model; R.nM = nM;
R.Lam = Lam; R.Vel = Vel;
R.freq = freq; R.damp = damp;
R.Vdiv = Vdiv; R.Vflu = Vflu;
end

%% HELPER FUNCTIONS
function [alpha, beta] = rayleigh(A, E, z)
% proportional damping D = alpha*A + beta*E, with z1 = z2 = z
om = sort(eig(E, A));
w1 = sqrt(om(1)); w2 = sqrt(om(2));
alpha = 2*w1*w2*(z*w2 - z*w1)/(w2^2 - w1^2);
beta  = 2*(z*w2 - z*w1)/(w2^2 - w1^2);
end

function [f, g] = modalStates(A, K, C)
% frequencies [Hz] and damping [%] from the eigenvalues, sorted by |Im|
n = size(A,1);
Mat = [zeros(n), eye(n); -(A\K), -(A\C)];
lam = eig(Mat);
[~, ord] = sort(abs(imag(lam)));
lam = lam(ord);
f = abs(imag(lam))/(2*pi);
g = -100*real(lam)./abs(lam);
end

function [freq, damp] = trackModes(freq, damp)
% match each mode to the nearest frequency at the previous speed
nM = size(freq,1); nV = size(freq,2);
for iV = 2:nV
    fprev = freq(:,iV-1);
    fcur  = freq(:,iV);
    dcur  = damp(:,iV);
    perm  = zeros(nM,1);
    used  = false(nM,1);
    for jj = 1:nM
        dist = abs(fcur - fprev(jj));
        dist(used) = Inf;
        [~, k] = min(dist);
        perm(jj) = k;
        used(k) = true;
    end
    freq(:,iV) = fcur(perm);
    damp(:,iV) = dcur(perm);
end
end
