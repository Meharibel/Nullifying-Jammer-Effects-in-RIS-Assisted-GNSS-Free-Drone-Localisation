%VERIFYNUMERICALEQUIVALENCE Compare the refactored search with the original.

repositoryRoot = fileparts(fileparts(mfilename("fullpath")));
addpath(fullfile(repositoryRoot, "code"));

jammerData = load(fullfile(repositoryRoot, "data", "J_rn.mat"));
signalData = load(fullfile(repositoryRoot, "data", "S_rn.mat"));
noiseData = load(fullfile(repositoryRoot, "data", "Noise_rn.mat"));
trajectoryData = load(fullfile(repositoryRoot, "data", "Drone_Trajectory.mat"));

fc = 3.50e9;
c = 3e8;
lambda = c / fc;
dx = 0.5 * lambda;
dy = dx;
Pt = 0.58;
Gt = 1;
Gr = 1;
k = 1.38e-23;
T = 293;
BW = 10e6;
NF = 8;
pn = k * T * BW * 10^(NF / 10);
Fs = 10e3;
snapshots = 20;
Delta_f = 10e6;
t = (0:snapshots-1) / Fs;
freq_shift_matrix = exp(1j * 2 * pi * Delta_f * t);

Mx = 2;
My = 2;
M = Mx * My;
RIS_LO = [0, 100, 3; 100, 100, 3];
BS_LO = [-50, 75, 3];
Jammer_LO = [-50, 100, 3];
Drone_LOC = trajectoryData.Drone_Trajectory(1, 1:3);
Pj = Pt;
max_iterations = 1000;
tolerance = 1e-6;

[az_BR, el_BR] = calculateAngles(BS_LO, RIS_LO(1, :));
G = calculatePhaseShifts(Mx, My, az_BR, el_BR, lambda, dx);
[az_RD, el_RD] = calculateAngles(RIS_LO(1, :), Drone_LOC);
H = calculatePhaseShifts(Mx, My, az_RD, el_RD, lambda, dx);
[az_JR, el_JR] = calculateAngles(Jammer_LO, RIS_LO(1, :));
G_jammer = calculatePhaseShifts(Mx, My, az_JR, el_JR, lambda, dx);

d_ris1_rx = norm(RIS_LO(1, :) - Drone_LOC);
P_rx_W = Pt * Gt * Gr * (lambda / (4 * pi * d_ris1_rx))^2;
SNR_dB = 10 * log10(P_rx_W) - 10 * log10(pn);
Noise = 10^(-SNR_dB / 10) * 1 / sqrt(2) * noiseData.Noise_rn;
J = sqrt(Pj) * jammerData.J_rn;
S = sqrt(Pt) * signalData.S_rn .* freq_shift_matrix;

reference = referenceBeamSearch( ...
    Mx, My, M, H, G, G_jammer, S, J, Noise, ...
    Pt, Pj, lambda, dx, dy, max_iterations, tolerance);

[bestSINR, bestPhi, bestTheta, best_hv_norm2, ...
    best_gv_norm2, best_iter] = findBestBeam( ...
    Mx, My, M, H, G, G_jammer, S, J, Noise, ...
    Pt, Pj, lambda, dx, dy, max_iterations, tolerance);

actual = {bestSINR, bestPhi, bestTheta, best_hv_norm2, ...
    best_gv_norm2, best_iter};
assert(isequaln(reference, actual), ...
    "The refactored beam search changed the original numerical output.");

savedResults = load(fullfile( ...
    repositoryRoot, "results", "data", "Jammin_Result.mat"), ...
    "RIS_LO", "X_s", "bestPhi_s", "bestTheta_s", ...
    "L", "num_el_RIS", "num_Pj_factors");
recomputed_X_s = zeros(size(savedResults.X_s));
A1 = zeros(2, 3);
B1 = zeros(2, 3);

for j = 1:savedResults.L
    for el = 1:savedResults.num_el_RIS
        for Ti = 1:savedResults.num_Pj_factors
            for idx = 1:2
                x1 = savedResults.RIS_LO(idx, 1);
                y1 = savedResults.RIS_LO(idx, 2);
                z1 = savedResults.RIS_LO(idx, 3);
                Azimuth1 = savedResults.bestPhi_s(j, idx, el, Ti) * pi / 180;
                Elevation1 = savedResults.bestTheta_s(j, idx, el, Ti) ...
                    * pi / 180;

                x_E = cos(Elevation1) * cos(Azimuth1);
                y_E = cos(Elevation1) * sin(Azimuth1);
                z_E = sin(Elevation1);
                direction_norm = sqrt(x_E^2 + y_E^2 + z_E^2);
                a1 = x_E / direction_norm;
                a2 = y_E / direction_norm;
                a3 = z_E / direction_norm;

                A1(idx, :) = [a1 * 20 + x1, a2 * 20 + y1, a3 * 20 + z1];
                B1(idx, :) = [x1, y1, z1];
            end

            recomputed_X_s(j, :, el, Ti) = lineXline(A1, B1);
        end
    end
end

assert(isequaln(recomputed_X_s, savedResults.X_s), ...
    "The 3D localization flow changed the saved numerical output.");

fprintf("Exact numerical-equivalence test passed.\n");

function output = referenceBeamSearch( ...
    Mx, My, M, H, G, G_jammer, S, J, Noise, ...
    Pt, Pj, lambda, dx, dy, max_iterations, tolerance)

bestSINR = -inf;
bestPhi = 0;
bestTheta = 0;
best_iter = 0;

for phi = linspace(1, 360, M)
    for theta = linspace(1, 90, M)
        Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy);
        hv_norm2 = zeros(max_iterations, 1);
        gv_norm2 = zeros(max_iterations, 1);
        A = G_jammer;
        v = Phi;
        H_proj = H' * H;

        for iter = 1:max_iterations
            v = H_proj * v;
            v = v - A * (A' * v) / (A' * A);
            v = v ./ abs(v);
            hv_norm2(iter) = norm(H' * v)^2;
            gv_norm2(iter) = norm(A' * v)^2;
            if norm(A' * v) < tolerance
                break;
            end
        end

        optimized_Phi = diag(v);
        H_all = sqrt(Pt) * (H' * optimized_Phi * G * S + S);
        H_jammer = sqrt(Pj) ...
            * (H' * optimized_Phi * G_jammer * J + J);
        SignalPower = norm(H_all)^2;
        InterferencePower = norm(H_jammer)^2;
        NoisePower = norm(Noise)^2;
        SINR = SignalPower / (InterferencePower + NoisePower);

        if SINR > bestSINR
            bestSINR = SINR;
            bestPhi = phi;
            bestTheta = theta;
            best_hv_norm2 = hv_norm2;
            best_gv_norm2 = gv_norm2;
            best_iter = iter;
        end
    end
end

output = {bestSINR, bestPhi, bestTheta, best_hv_norm2, ...
    best_gv_norm2, best_iter};
end
