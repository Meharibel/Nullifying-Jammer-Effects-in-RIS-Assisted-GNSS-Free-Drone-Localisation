# Validation And Audit Notes

## Preservation

The supplied MATLAB source, MAT inputs, paper, and PNG were copied without
editing. SHA-256 checksums:

| File | SHA-256 |
|---|---|
| `code/IET_Review_2.m` | `58242BDF30A7D2B34BCC8FFA91E800B0E82A14E03E4FDFE322254B609026E442` |
| `code/lineXline.m` | `2A742B16F5059E474E3B24C625975BC376948E4698980D2C95BCE0935E496EEC` |
| `data/Noise_rn.mat` | `88A06F0D4896F0DCA2E99FC66F72F13EA3320BF9132A9F14B222BCA24800212E` |
| `data/S_rn.mat` | `C2FA236315D08AA9AA5D00E74B6A843450E657661CFC9F980D5FEB87BF776401` |
| `data/Drone_Trajectory.mat` | `5B2EF67041E221E1EB94B0D8D862D23717BEFBB618AD32AF5D4EAAD75C827E1F` |
| `data/J_rn.mat` | `F2D8F2AFBDEC7EC035A4027251AC3E8E6D05252FAAFC2FB33AD2C37F04CF9A74` |
| `results/figures/interference_nulling_probability.png` | `9A79D41B795F56E0032E5D4B211A31706C4C5FDD086AFADB76001BA32AB2A11C` |
| `paper/paper.pdf` | `56DD64812E48443C45CCDB89D137EBB3750C4CC4DDECBF56ECB0E7AE23DD5EB0` |

## Input Checks

- `Drone_Trajectory`: `100 x 3 double`
- `J_rn`: `1 x 20 double`
- `S_rn`: `1 x 20 double`
- `Noise_rn`: `1 x 20 double`
- `lineXline.m` returns a finite result for a three-line 3D smoke test.

## Computational Scale

With the supplied settings, the exhaustive search evaluates:

```text
100 positions x 2 RIS x 4 jammer levels x 144 azimuths x 144 elevations
= 16,588,800 beam candidates
```

Each candidate permits up to `1000` alternating-projection iterations. The
full source was therefore not changed merely to shorten validation time.

## Items Preserved For Author Review

These observations were documented rather than corrected:

1. The code assigns `Pt = 0.58` W, while Table 2 of the paper reports
   `0.5` W and the adjacent source comment mentions `0.8`.
2. The source assigns `Fs = 10e3` Hz, while its comment says `10 MHz`.
3. `desired_phase_deg` and `desired_phase_rad` are calculated, but
   `Delta_f` is directly assigned as `10e6`.
4. `path_loss` and `L_Rd` are calculated but are not subsequently used.
5. `Nsampling`, `G_matrix`, and `G_jammer_matrix` are retained but unused.
6. The convergence arrays have length `1000`; entries after an early break
   remain zero and are retained in the plotted arrays.
7. The final ECDF plot contains four nulling cases from `Pj_factors` but the
   legend command is commented out.
8. The paper's Figure 4 compares no-jamming, jamming, and nulling scenarios;
   this supplied script focuses on the alternating-projection/nulling flow.
9. `profile viewer` opens MATLAB's interactive profiler after the exhaustive
   optimisation stage.

## Code Analyzer

MATLAB Code Analyzer reports eleven performance/style messages in the original
script, primarily dynamic array growth plus use of `clear all`. These were not
edited because the repository intentionally preserves the source.
