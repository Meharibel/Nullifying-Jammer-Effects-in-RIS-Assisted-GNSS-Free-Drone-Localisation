function phaseMatrix = calculatePhaseShifts(Mx, My, az, el, lambda, d)
kx = (2 * pi / lambda) * sin(el) * cos(az);
ky = (2 * pi / lambda) * sin(el) * sin(az);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * d, my * d);
phase_shifts = exp(-1i * (kx * MX + ky * MY));
phaseMatrix = reshape(phase_shifts, Mx * My, 1);
end
