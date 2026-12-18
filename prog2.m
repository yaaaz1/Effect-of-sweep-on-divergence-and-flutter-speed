%% SWEPT-WING 2-DOF BINARY MODEL: frequency and damping ratio vs speed
% Matrices as in Wright & Cooper, Sect. 10.2 (eq. 10.8-10.10, 10.14)
% and, for the sweep, eq. 7.44.

clear; clf; close all;

%% System parameters
d1 = 6;             % last digit
d2 = 4;             % second-last digit
d3 = 3;             % third-last digit

s = 7.5;            % semi-span
c = 2;              % chord
m = 100;            % mass per unit area of wing

xf = (0.400 + 0.015 * d1) * c;   % elastic axis (EA) from nose
xA = xf - c/4;                   % distance between aerodynamic centre (c/4) and EA
e = xA / c;                      % eccentricity

EI0 = 6.0e7;
GJ0 = 2.0e6;
EI = (0.75 + 0.06 * d3) * EI0;   % bending rigidity
GJ = (0.75 + 0.06 * d2) * GJ0;   % torsional rigidity

velstart = 1;       % lowest velocity [m/s]
velend = 500;       % maximum velocity [m/s]
velinc = 0.1;       % velocity increment [m/s]
Vel = velstart : velinc : velend;
nV = length(Vel);

a = 2 * pi;         % 2D lift curve slope
rho = 1.225;        % air density
Mthetadot = -1.2;   % unsteady aero damping term

%% Sweep angles
Lam = -30 : 5 : 30;     % sweep angles [deg]
% to verify zero-sweep case impose Lam = 0 : 5 : 0
nL = length(Lam);
nM = 4;                 % 2 DOF -> 4 eigenvalues

%% Sweep angles to plot (choose any subset of Lam)
Lam_plot = [-30, -15, 0, 15, 30];
% to verify zero-sweep case impose Lam_plot = 0
idx_plot = arrayfun(@(x) find(Lam == x), Lam_plot);

%% Arrays
freq = NaN(nM, nV, nL);
damp = NaN(nM, nV, nL);

%% Loop over sweep angle
for iL = 1 : nL
    Lambda = deg2rad(Lam(iL));
    cL = cos(Lambda);
    sL = sin(Lambda);
    s0 = s / cL;
    aX = xA * sL / s0;   % shifted position of the aerodynamic centre
    
    %% Inertia matrix (bending-torsion, book eq. 10.8)
    a11 = (m * s0 * c) / 5;
    a12 = (m * s0) / 4 * (c^2 / 2 - c * xf);
    a22 = (m * s0) / 3 * (c^3 / 3 - c^2 * xf + xf^2 * c);
    A = [a11, a12; a12, a22];

    %% Structural stiffness (uncoupled, book eq. 10.9)
    E = [4 * EI / s0^3, 0;
         0, GJ / s0];

    %% Proportional structural damping D = alpha * A + beta * E
    z1 = 0.01;
    z2 = 0.01;
    omega2 = sort(eig(E, A));
    w1 = sqrt(omega2(1));
    w2 = sqrt(omega2(2));
    alpha = 2 * w1 * w2 * (z1 * w2 - z2 * w1) / (w2^2 - w1^2);
    beta  = 2 * (z2 * w2 - z1 * w1) / (w2^2 - w1^2);

    %% Effective matrices at each speed
    % M_eff * qddot + C_eff * qdot + K_eff * q = 0, with M_eff = A
    icount = 0;
    for V = Vel
        icount = icount + 1;
        q = 0.5 * rho * V^2;    % dynamic pressure
        p = rho * V;

        % Aerodynamic damping (prefactor s; equals eq. 10.14 at Lambda = 0) + structural damping
        C_eff = [0.5 * p * c * a * s * (1/5 - aX/2 + aX^2/3), 0;
                 -0.5 * p * c * a * s * xA * cL * (1/4 - aX/3), -p * c^3 * s * Mthetadot / 24] ...
                + alpha * A + beta * E;
                
        % Aerodynamic stiffness (book eq. 7.44, with sweep)
        K_aero = [2 * c * a * cL * sL * q * (1/4 - (2 * xA * sL)/(3 * s0) + (xA^2 * sL^2)/(2 * s0^2)), ...
                  c * a * cL^2 * q * (s0/4 - (2 * xA * sL)/3 + (xA^2 * sL^2)/(2 * s0));
                 -2 * c * a * xA * cL^2 * sL * q * (1/3 - (xA * sL)/(2 * s0)), ...
                 -c * a * xA * cL^3 * q * (s0/3 - (xA * sL)/2)];
        K_eff = K_aero + E;

        % State-space matrix (4x4)
        Mat = [zeros(2), eye(2); -(A \ K_eff), -(A \ C_eff)];

        % Eigenvalues sorted by |Im|
        lambda = eig(Mat);
        [~, ord] = sort(abs(imag(lambda)));
        lambda = lambda(ord);

        for jj = 1:nM
            freq(jj, icount, iL) = abs(imag(lambda(jj))) / (2 * pi);
            damp(jj, icount, iL) = -100 * real(lambda(jj)) / abs(lambda(jj));
        end
    end
end

%% Mode tracking: match each mode to the nearest frequency at the previous speed
for iL = 1:nL
    for iV = 2:nV
        fprev = freq(:, iV-1, iL);
        fcur  = freq(:, iV,   iL);
        dcur  = damp(:, iV,   iL);
        perm  = zeros(nM, 1);
        used  = false(nM, 1);
        for jj = 1:nM
            dist = abs(fcur - fprev(jj));
            dist(used) = Inf;
            [~, k] = min(dist);
            perm(jj) = k;
            used(k) = true;
        end
        freq(:, iV, iL) = fcur(perm);
        damp(:, iV, iL) = dcur(perm);
    end
end

%% PLOT 1: frequency vs speed
figure;
hold on
grid on
colors = lines(numel(idx_plot));
for k = 1:numel(idx_plot)
    iL = idx_plot(k);
    for jj = 1:nM
        plot(Vel, freq(jj, :, iL), '-', 'Color', colors(k,:), 'LineWidth', 1.2);
    end
end
xlabel('Speed V [m/s]');
ylabel('Frequency [Hz]');
title('Frequency vs speed (2-DOF)');
legend(arrayfun(@(x) sprintf('\\Lambda = %g deg', x), Lam_plot, 'UniformOutput', false), ...
       'Location', 'best');
hold off

%% PLOT 2: damping ratio vs speed
figure;
hold on
grid on
for k = 1:numel(idx_plot)
    iL = idx_plot(k);
    for jj = 1:nM
        plot(Vel, damp(jj, :, iL), '-', 'Color', colors(k,:), 'LineWidth', 1.2);
    end
end
yline(0, 'k--');
xlabel('Speed V [m/s]');
ylabel('Damping ratio [%]');
title('Damping ratio vs speed (2-DOF)');
legend(arrayfun(@(x) sprintf('\\Lambda = %g deg', x), Lam_plot, 'UniformOutput', false), ...
       'Location', 'best');
hold off
