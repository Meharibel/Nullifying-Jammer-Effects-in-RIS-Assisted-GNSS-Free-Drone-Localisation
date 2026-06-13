# Nullifying Jammer Effects in RIS-Assisted GNSS-Free Drone Localisation

MATLAB source code and fixed simulation inputs associated with:

> M. Meles, A. Rajasekaran, R. Virrankoski, and R. Jantti,
> "Nullifying Jammer Effects in RIS-Assisted GNSS-Free Drone
> Localisation," *Electronics Letters*, vol. 61, no. 1, article e70368,
> 2025.

- DOI: https://doi.org/10.1049/ell2.70368
- Aalto research record:
  https://research.aalto.fi/en/publications/nullifying-jammer-effects-in-ris-assisted-gnss-free-drone-localiz/

## Overview

The project studies jammer nullification and three-dimensional drone
localisation using two reconfigurable intelligent surfaces (RIS). The supplied
MATLAB workflow:

1. loads a fixed drone trajectory and random signal, jammer, and noise samples;
2. constructs the BS-to-RIS, jammer-to-RIS, and RIS-to-drone steering vectors;
3. performs exhaustive azimuth/elevation beam sweeping;
4. applies alternating projection to maximize the desired signal while
   suppressing the jammer;
5. selects the beam with the highest SINR for each RIS;
6. estimates the drone's 3D position from the two RIS direction lines; and
7. plots convergence behavior and the empirical CDF of 3D position error.

The original MATLAB source, variables, constants, calculations, and supplied
figure are preserved byte-for-byte. Repository organization and documentation
were added without editing the scientific source.

## Workflow

```mermaid
flowchart TD
    A["Load fixed MAT inputs"] --> B["Set system, RIS, BS, jammer, and drone parameters"]
    B --> C["Compute channel directions for each drone position and RIS"]
    C --> D["Sweep candidate azimuth and elevation beams"]
    D --> E["Alternating projection: maximize desired signal and null jammer"]
    E --> F["Select candidate with maximum SINR"]
    F --> G["Estimate two RIS-to-drone direction lines"]
    G --> H["Least-squares 3D line intersection"]
    H --> I["Convergence and 3D-error ECDF plots"]
```

## Repository Layout

```text
.
|-- code/
|   |-- IET_Review_2.m
|   `-- lineXline.m
|-- data/
|   |-- Drone_Trajectory.mat
|   |-- J_rn.mat
|   |-- Noise_rn.mat
|   `-- S_rn.mat
|-- docs/
|   |-- FLOW.md
|   `-- VALIDATION.md
|-- paper/
|   |-- paper.pdf
|   `-- README.md
|-- results/
|   |-- figures/
|   |   `-- interference_nulling_probability.png
|   `-- README.md
|-- CITATION.cff
|-- runProject.m
`-- validateRepository.m
```

## Requirements

- MATLAB R2016b or later
- Statistics and Machine Learning Toolbox for `ecdf`

## Run

Open MATLAB in the repository root and run:

```matlab
runProject
```

The original code intentionally performs an exhaustive search. With the
supplied settings it evaluates `16,588,800` azimuth/elevation candidates, each
with up to `1000` alternating-projection iterations. A complete run can
therefore require substantial computation time.

For a quick integrity check without changing or running the exhaustive search:

```matlab
validateRepository
```

## Supplied Result Figure

The following image is the original PNG supplied with the research files. It
has not been restyled, regenerated, or edited.

![Interference nulling probability](results/figures/interference_nulling_probability.png)

## Reproducibility Notes

The source contains a few differences between comments, assigned values, and
the final paper. These are documented in `docs/VALIDATION.md` and were not
silently corrected.

## License

The included paper is distributed under its stated
CC BY-NC-ND open-access terms. No software license has been selected for the
MATLAB code; normal copyright restrictions therefore apply.
