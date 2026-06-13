# Code Flow

## Inputs

The script starts by loading fixed jammer, desired-signal, noise, and drone
trajectory arrays. This avoids new random draws between executions.

## Signal Model

The assigned settings include:

| Setting | Source value |
|---|---:|
| Carrier frequency | `3.50e9` Hz |
| Frequency shift | `10e6` Hz |
| Transmit power | `0.58` W |
| RIS element spacing | `lambda/2` |
| RIS locations | `[0 100 3]`, `[100 100 3]` |
| BS location | `[-50 75 3]` |
| Jammer location | `[-50 100 3]` |
| RIS elements | `144` |
| Jammer-power factors | `[0 1 2 3]` |
| APA maximum iterations | `1000` |
| APA tolerance | `1e-6` |

## Optimisation

For every trajectory position, RIS, and jammer-power factor, the code sweeps
`144` candidate azimuths and `144` candidate elevations. Each candidate phase
vector is iteratively:

1. projected toward the desired channel;
2. projected away from the jammer channel; and
3. normalized to unit modulus.

The candidate with the highest calculated SINR supplies the estimated
azimuth and elevation.

## 3D Localisation

The selected azimuth and elevation from each of the two RIS surfaces are
converted to direction vectors. `lineXline.m` then finds the least-squares
intersection of the two infinite 3D lines.

## Plots

- Figure 1: logarithmic desired-to-jammer projection norm ratio.
- Figure 2: empirical CDF of 3D position errors.

The repository does not alter these plot commands or their underlying data.
