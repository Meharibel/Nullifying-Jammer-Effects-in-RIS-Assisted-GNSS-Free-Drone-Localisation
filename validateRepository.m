%VALIDATEREPOSITORY Verify inputs, helpers, and saved paper results.

repositoryRoot = fileparts(mfilename("fullpath"));
codeDirectory = fullfile(repositoryRoot, "code");
dataDirectory = fullfile(repositoryRoot, "data");
addpath(codeDirectory);

trajectoryData = load(fullfile(dataDirectory, "Drone_Trajectory.mat"));
jammerData = load(fullfile(dataDirectory, "J_rn.mat"));
signalData = load(fullfile(dataDirectory, "S_rn.mat"));
noiseData = load(fullfile(dataDirectory, "Noise_rn.mat"));
savedResults = load(fullfile( ...
    repositoryRoot, "results", "data", "Jammin_Result.mat"), ...
    "Pj_factors", "Size_Elements", "X_s", "bestPhi_s", "bestTheta_s");

assert(isequal(size(trajectoryData.Drone_Trajectory), [100 3]));
assert(isequal(size(jammerData.J_rn), [1 20]));
assert(isequal(size(signalData.S_rn), [1 20]));
assert(isequal(size(noiseData.Noise_rn), [1 20]));
assert(isequal(savedResults.Pj_factors, [0 1 2 3]));
assert(isequal(savedResults.Size_Elements, 144));
assert(isequal(size(savedResults.X_s), [100 3 1 4]));
assert(isequal(size(savedResults.bestPhi_s), [100 2 1 4]));
assert(isequal(size(savedResults.bestTheta_s), [100 2 1 4]));

lineStarts = [0 0 0; 1 0 0; 0 1 0];
lineEnds = [1 1 1; 0 1 1; 1 0 1];
intersection = lineXline(lineStarts, lineEnds);
assert(all(isfinite(intersection)));

fprintf("Repository validation passed.\n");
