function [azimuth, elevation] = calculateAngles(from, to)
vec = to - from;
azimuth = atan2(vec(2), vec(1));
if azimuth < 0
    azimuth = azimuth + 2 * pi;
end
elevation = atan2(vec(3), sqrt(vec(1).^2 + vec(2).^2));
end
