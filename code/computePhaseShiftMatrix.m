function Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy)
kx = (2 * pi / lambda) * sind(theta) * cosd(phi);
ky = (2 * pi / lambda) * sind(theta) * sind(phi);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * dx, my * dy);
phase_shifts = exp(-1i * (kx * MX + ky * MY));
Phi = reshape(phase_shifts, [], 1);
end
