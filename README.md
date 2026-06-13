# Nullifying Jammer Effects in RIS-Assisted GNSS-Free Drone Localisation

MATLAB code, fixed simulation inputs, saved results, and original MATLAB
figures associated with:

> M. Meles, A. Rajasekaran, R. Virrankoski, and R. Jantti,
> "Nullifying Jammer Effects in RIS-Assisted GNSS-Free Drone
> Localisation," *Electronics Letters*, vol. 61, article e70368, 2025.

- DOI: https://doi.org/10.1049/ell2.70368
- Aalto research record:
  https://research.aalto.fi/en/publications/nullifying-jammer-effects-in-ris-assisted-gnss-free-drone-localiz/

## What Is Preserved

- All scientific variable names and assigned values from `IET_Review_2.m`
- The fixed `J_rn`, `S_rn`, `Noise_rn`, and `Drone_Trajectory` arrays
- The original azimuth/elevation beam traversal order
- The original alternating-projection operations and stopping condition
- The original SINR calculation and strict `SINR > bestSINR` selection
- The original 3D line-intersection calculation
- A byte-for-byte copy of the submitted script
- The original MATLAB `.fig` and `.eps` paper figures

The maintained script is organized into small functions to make the workflow
easier to read. No scientific constants, random inputs, equations, or plot data
were replaced.

## Code Flow

```mermaid
flowchart TD
    A["Load fixed MAT inputs"] --> B["Set the original system parameters"]
    B --> C["Compute BS, jammer, RIS, and drone steering vectors"]
    C --> D["Sweep azimuth and elevation candidates in original order"]
    D --> E["Run alternating projection for each candidate"]
    E --> F["Keep the beam with maximum SINR"]
    F --> G["Intersect the two RIS direction lines"]
    G --> H["Plot convergence and 3D-error ECDF"]
```

## Repository Layout

```text
code/
  IET_Review_2.m                 structured main script
  findBestBeam.m                 original beam sweep and APA calculation
  calculateAngles.m
  calculatePhaseShifts.m
  computePhaseShiftMatrix.m
  lineXline.m
  original/IET_Review_2_original.m
data/                            fixed simulation inputs
results/
  data/Jammin_Result.mat         saved 144-element simulation result
  matlab/                        original MATLAB FIG and EPS files
  figures/                       PNG exports made directly by MATLAB
tests/verifyNumericalEquivalence.m
runProject.m
openPaperFigures.m
exportPaperFigures.m
validateRepository.m
```

## Run

Open MATLAB in the repository root:

```matlab
runProject
```

The supplied settings evaluate:

```text
100 positions x 2 RIS x 4 jammer levels x 144 azimuths x 144 elevations
= 16,588,800 beam candidates
```

Each candidate permits up to `1000` alternating-projection iterations, so the
complete simulation is computationally intensive.

Open the exact saved MATLAB figures:

```matlab
openPaperFigures
```

Run repository and numerical-equivalence checks:

```matlab
validateRepository
run("tests/verifyNumericalEquivalence.m")
```

## Original MATLAB Figures

These PNG previews were exported directly from the original `.fig` files with
MATLAB `exportgraphics`. They were not generated or edited by AI.

### Mean 3D Position Error

![Mean 3D position error](results/figures/M_el.png)

### Signal-To-Jammer Ratio

![Signal-to-jammer ratio](results/figures/Signal_to_J_Ratio.png)

### Position Error Bound

![Position error bound](results/figures/PEB_Jam.png)

### 3D Position Error ECDF

![3D position error ECDF](results/figures/Position_CDF.png)

### 3D Trajectory

![3D trajectory](results/figures/3D_Trajectory.png)

## License

The paper is distributed under its stated CC BY-NC-ND open-access terms. No
software license has been selected for the MATLAB code; normal copyright
restrictions apply.
