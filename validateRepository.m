%VALIDATEREPOSITORY Verify the supplied inputs and line-intersection helper.

repositoryRoot = fileparts(mfilename("fullpath"));
codeDirectory = fullfile(repositoryRoot, "code");
dataDirectory = fullfile(repositoryRoot, "data");
addpath(codeDirectory);

trajectoryData = load(fullfile(dataDirectory, "Drone_Trajectory.mat"));
jammerData = load(fullfile(dataDirectory, "J_rn.mat"));
signalData = load(fullfile(dataDirectory, "S_rn.mat"));
noiseData = load(fullfile(dataDirectory, "Noise_rn.mat"));

assert(isequal(size(trajectoryData.Drone_Trajectory), [100 3]));
assert(isequal(size(jammerData.J_rn), [1 20]));
assert(isequal(size(signalData.S_rn), [1 20]));
assert(isequal(size(noiseData.Noise_rn), [1 20]));

lineStarts = [0 0 0; 1 0 0; 0 1 0];
lineEnds = [1 1 1; 0 1 1; 1 0 1];
intersection = lineXline(lineStarts, lineEnds);
assert(all(isfinite(intersection)));

fprintf("Repository validation passed.\n");
