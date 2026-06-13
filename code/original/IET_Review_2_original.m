

clear all;
clc;
load J_rn.mat
load S_rn.mat
load Noise_rn.mat
load Drone_Trajectory.mat
% Constants and Parameters
% Use MATLAB Profiler to identify performance bottlenecks
profile on;  % Start profiler
fc = 3.50e9; c = 3e8; % Carrier frequency and speed of light
lambda = c / fc; % Wavelength
dx = 0.5 * lambda; dy = dx;
Pt =0.58; % Transmitter power in watts for 3.5GHz power was set to be 0.8
Gt = 1; Gr = 1; % Transmit and receive gains
k = 1.38e-23; T = 293; BW = 10e6; % Boltzmann constant, temperature, bandwidth
NF = 8; % Noise figure in dB
pn = k * T * BW * 10^(NF / 10); % Noise power in Watts
%%%%%%%%%%%%%%
% Parameters
Fs = 10e3;                      % Sampling frequency (10 MHz)
snapshots = 20;                 % Total number of samples or snapshots
T = snapshots / Fs;             % Adjusted duration to achieve 20 samples

% Desired Phase Shift
desired_phase_deg = 20.0;        % Desired phase shift in degrees
desired_phase_rad = deg2rad(desired_phase_deg); % Convert degrees to radians

% Frequency Shift to Achieve Desired Phase Shift
Delta_f = 10e6;%(desired_phase_rad * Fs) / (2 * pi);  % Frequency shift to achieve 2-degree phase

% Time vector
t = (0:snapshots-1) / Fs;

% Apply frequency shift
omega_delta = 2 * pi * Delta_f;                 % Angular frequency shift
freq_shift_matrix = exp(1j * omega_delta * t);  % Frequency shift over time
%%%%%%%%%%%%%%%%
Nsampling = 5;
Mx = 10; My = 10; M = Mx * My; % Number of RIS elements
RIS_LO =[0, 100, 3; 100, 100, 3];%; % Original four RIS locations
%25, 25, 3; 25, 75, 3; 75, 25, 3; 75, 75, 3]; % New positions within the square
BS_LO =[-50, 75,3];  % Base Station location
Jammer_LO = [-50,100, 3]; % Jammer location [150,75, 3];
% Precompute angles and phase shifts
num_RIS = size(RIS_LO, 1);
% Initialize storage arrays
L = size(Drone_Trajectory, 1);
Pj_factors =[0,1,2,3];%, 4, 8, 16, 32, 64]; % Different power levels for the jammer in watts
% Pj_factors = [0, 0.5, 1,2];
Size_Elements =144;%[64,81,100,121];%99,144,169,196];%[1,5,10,15,20,25,30,35,40,45,50,60,70,80,90,100];%100,169,256];144;%
num_Pj_factors = length(Pj_factors);
num_el_RIS = size(Size_Elements, 2);
G_matrix = cell(2, 1);
G_jammer_matrix = cell(2, 1);
for jj = 1:L
    Drone_LOC = Drone_Trajectory(jj, 1:3);
    % Main processing loop
    for idx = 1:num_RIS
        for el = 1:num_el_RIS
            Mx = sqrt(Size_Elements(el));
            My = sqrt(Size_Elements(el));
            M = Mx * My;  % Number of RIS elements

            [az_BR, el_BR] = calculateAngles(BS_LO, RIS_LO(idx, :));
            G = calculatePhaseShifts(Mx, My, az_BR, el_BR, lambda, dx);

            [az_RD, el_RD] = calculateAngles(RIS_LO(idx, :), Drone_LOC);
            az_RD_s(jj, idx) = az_RD * 57.3; el_RD_s(jj, idx) = el_RD * 57.3;
            H = calculatePhaseShifts(Mx, My, az_RD, el_RD, lambda, dx);

            % Distance and path loss calculations
            d_ris1_rx = norm(RIS_LO(idx, :) - Drone_LOC);
            path_loss = lambda / (4 * pi * d_ris1_rx);
            L_Rd = exp(-1i * 2 * pi * d_ris1_rx / lambda) / path_loss;

            P_rx_W = Pt * Gt * Gr * (lambda / (4 * pi * d_ris1_rx))^2;
            SNR_dB = 10 * log10(P_rx_W) - 10 * log10(pn);
            SNR_dB_(jj, idx) = SNR_dB;
            Noise = 10^(-SNR_dB / 10) * 1 / sqrt(2) * Noise_rn;

            % Jammer signal
            [az_JR, el_JR] = calculateAngles(Jammer_LO, RIS_LO(idx, :));
            G_jammer = calculatePhaseShifts(Mx, My, az_JR, el_JR, lambda, dx);

             % Apply frequency shift
             % freq_shift_matrix = exp(1j * omega_delta);

            for pj_idx = 1:num_Pj_factors
                Pj = Pj_factors(pj_idx) * Pt;
                J = sqrt(Pj) * J_rn;%.*freq_shift_matrix;
                S = sqrt(Pt) * S_rn.*freq_shift_matrix;
                % SSB Modulation using a complex exponential to shift the frequency

                % Beam sweeping with alternating optimization
                bestSINR = -inf;
                bestPhi = 0;
                bestTheta = 0;
                best_iter = 0;  % Initialize the best iteration variable

                % Loop through azimuth and elevation beams
                for phi = linspace(1, 360, M)
                    for theta = linspace(1, 90, M)
                        % Reset norm arrays and iteration count before each beam direction
                        

                        % Generate phase shift matrix for the current beam
                        Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy);
                        max_iterations = 1000;
                        hv_norm2 = zeros(max_iterations, 1);
                        gv_norm2 = zeros(max_iterations, 1);
                        % % Jammer Nulling Phase using Alternating Projection
                        max_iterations = 1000;
                        tolerance = 1e-6;

                        A = G_jammer;
                        v = Phi;  % Initial phase vector
                        H_proj = H' * H;

                        for iter = 1:max_iterations
                            % Step 1: Maximize |H^T * v|
                            v = H_proj * v;

                            % Step 2: Projection onto the interference nulling constraint
                            v = v - A * (A' * v) / (A' * A);

                            % Step 3: Normalize to unit modulus
                            v = v ./ abs(v);

                            % Save norms for each iteration
                            hv_norm2(iter) = norm(H' * v)^2;
                            gv_norm2(iter) = norm(A' * v)^2;

                            % Check for convergence
                            if norm(A' * v) < tolerance
                                break;
                            end
                        end

                        % SINR Calculation after nulling the jammer
                        optimized_Phi =diag(v);%diag(Phi);% 
                        H_all = sqrt(Pt)*(H' * optimized_Phi * G * S+S);
                        H_jammer = sqrt(Pj)*(H' * optimized_Phi * G_jammer * J+J);

                        SignalPower = norm(H_all)^2;
                        InterferencePower = norm(H_jammer)^2;
                        NoisePower = norm(Noise)^2;
                        SINR = SignalPower / (InterferencePower + NoisePower);

                        % Save the best SINR and corresponding norms/iterations
                        if SINR > bestSINR
                            bestSINR = SINR;
                            bestPhi = phi;
                            bestTheta = theta;
                            best_hv_norm2 = hv_norm2;  % Save the best desired norm
                            best_gv_norm2 = gv_norm2;  % Save the best jammer norm
                            best_iter = iter;  % Save the number of iterations for the best beam
                        end
                    end
                end
                % Save the best norms and iterations
                hv_norm3(jj, :, idx, el, pj_idx) = best_hv_norm2;
                gv_norm3(jj, :, idx, el, pj_idx) = best_gv_norm2;
                % Save best angles
                bestPhi_s(jj, idx, el, pj_idx) = bestPhi;
                bestTheta_s(jj, idx, el, pj_idx) = bestTheta;
            end
        end
    end
    figure(1)
    plot(log(hv_norm3(jj,:, 1,1, 1)./gv_norm3(jj,:, 1,1, 1))); hold on
    size(bestPhi_s)
end
%%%%%%%%%%=============================
profile viewer;  % Display the profiler results
% end
% L=50;
for j = 1:L
    for el=1:num_el_RIS
        for Ti = 1:num_Pj_factors
            for idx = 1:2
                x1 = RIS_LO(idx, 1); y1 = RIS_LO(idx, 2); z1 = RIS_LO(idx, 3); %+RIS(Ti);
                Azimuth1 = bestPhi_s(j,idx,el,Ti) * pi/180;
                % Azimuth1 = bestPhi_s(j,idx) * pi/180;

                % bestPhi_s(jj,idx,pj_idx) bestPhi_s(jj, idx, el, pj_idx)
                Elevation1 = bestTheta_s(j,idx,el,Ti) * pi/180;

                x_E = cos(Elevation1) * cos(Azimuth1);
                y_E = cos(Elevation1) * sin(Azimuth1);
                z_E = sin(Elevation1); % This is correct

                a1 = x_E / sqrt((x_E)^2 + (y_E)^2 + (z_E)^2);
                a2 = y_E / sqrt((x_E)^2 + (y_E)^2 + (z_E)^2);
                a3 = z_E / sqrt((x_E)^2 + (y_E)^2 + (z_E)^2);

                A1(idx, :) = [a1 * 20 + x1, a2 * 20 + y1, a3 * 20 + z1];
                B1(idx, :) = [x1, y1, z1]; % starting point
            end
            [X, P, R, xx, p, l] = lineXline(A1, B1);
            X_s(j, :, el,Ti) = X; %3D estimated position

        end
    end
end
for Ti =1:num_Pj_factors
    for   el=1:num_el_RIS
        figure(2)
        % el=2;
        positioning_errors = Drone_Trajectory(1:L, 1:3) - X_s(1:L, 1:3, el,Ti) ;
        error_magnitudes_pos = sqrt(sum(positioning_errors.^2, 2));
        % error_magnitudes_pos_s(:,Ti)=error_magnitudes_pos;
        [f, x_position] = ecdf(error_magnitudes_pos);
        plot(x_position, f, 'LineWidth', 1.25); hold on; grid on;
        % legend(arrayfun(@(x) ['P_J = ' num2str(x) 'P_T'], Pj_factors, 'UniformOutput', false));
        xlabel('3D position error [m]');
        ylabel('ECDF');
    end
end
% Supporting functions
function [azimuth, elevation] = calculateAngles(from, to)
vec = to - from;
azimuth = atan2(vec(2), vec(1));
if azimuth < 0
    azimuth = azimuth + 2 * pi;
end
elevation = atan2(vec(3), sqrt(vec(1).^2 + vec(2).^2));
end

function phaseMatrix = calculatePhaseShifts(Mx, My, az, el, lambda, d)
kx = (2 * pi / lambda) * sin(el) * cos(az);
ky = (2 * pi / lambda) * sin(el) * sin(az);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * d, my * d);
phase_shifts = exp(-1i * (kx * MX + ky * MY));
phaseMatrix = reshape(phase_shifts, Mx * My, 1);
end

function Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy)
kx = (2 * pi / lambda) * sind(theta) * cosd(phi);
ky = (2 * pi / lambda) * sind(theta) * sind(phi);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * dx, my * dy);
phase_shifts = exp(-1i * (kx * MX + ky * MY));
Phi = reshape(phase_shifts, [], 1);
end
