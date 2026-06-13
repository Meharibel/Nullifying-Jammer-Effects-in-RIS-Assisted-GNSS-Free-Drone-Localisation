function [bestSINR, bestPhi, bestTheta, best_hv_norm2, ...
    best_gv_norm2, best_iter] = findBestBeam( ...
    Mx, My, M, H, G, G_jammer, S, J, Noise, ...
    Pt, Pj, lambda, dx, dy, max_iterations, tolerance)
%FINDBESTBEAM Run the original beam sweep and alternating projection.

bestSINR = -inf;
bestPhi = 0;
bestTheta = 0;
best_iter = 0;
best_hv_norm2 = zeros(max_iterations, 1);
best_gv_norm2 = zeros(max_iterations, 1);

phi_values = linspace(1, 360, M);
theta_values = linspace(1, 90, M);

for phi = phi_values
    for theta = theta_values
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
end
