%RUNPROJECT Configure paths and execute the structured research script.

repositoryRoot = fileparts(mfilename("fullpath"));
addpath(fullfile(repositoryRoot, "code"));
addpath(fullfile(repositoryRoot, "data"));

run(fullfile(repositoryRoot, "code", "IET_Review_2.m"));
