# Code Flow

## Inputs

`IET_Review_2.m` loads the supplied jammer, desired-signal, noise, and drone
trajectory arrays. The workflow does not call `rand`, `randn`, or replace these
fixed samples.

## Preserved Parameters

| Setting | Value |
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
| Maximum APA iterations | `1000` |
| APA tolerance | `1e-6` |

## Beam Search

`findBestBeam.m` contains the original nested azimuth/elevation sweep. For
every candidate, it applies the same alternating-projection operations,
computes the same signal, interference, and noise powers, and retains the
candidate only when `SINR > bestSINR`.

## 3D Localisation

The main script converts the selected azimuth and elevation from each RIS into
two 3D direction lines. The unchanged `lineXline.m` helper calculates their
least-squares intersection.

## Figures

`IET_Review_2.m` creates its convergence and ECDF figures. The paper figures in
`results/matlab` are the original MATLAB `.fig` and `.eps` artifacts. Run
`openPaperFigures` to inspect them without recreating or restyling them.
