# Validation

## Original Source

`code/original/IET_Review_2_original.m` is a byte-for-byte archive of the
submitted script.

SHA-256:

```text
58242BDF30A7D2B34BCC8FFA91E800B0E82A14E03E4FDFE322254B609026E442
```

## Exact Numerical Regression

`tests/verifyNumericalEquivalence.m` evaluates the original beam-search block
and `findBestBeam.m` with the same fixed signal, jammer, noise, geometry,
candidate order, tolerance, and maximum iteration count.

The test uses `isequaln` on:

- best SINR
- best azimuth
- best elevation
- desired-channel norm history
- jammer-channel norm history
- selected iteration count
- all 400 saved 3D positions reconstructed from the selected angles

This is an exact equality check, not a tolerance-based visual comparison.

## MATLAB Analyzer

MATLAB R2026a reports no analyzer messages for the extracted calculation
functions or the regression test. The main script retains one warning for
`clear all`, which is preserved from the original script.

## Saved Result

`results/data/Jammin_Result.mat` contains:

- `Pj_factors = [0 1 2 3]`
- `Size_Elements = 144`
- `X_s` with size `100 x 3 x 1 x 4`
- `bestPhi_s` with size `100 x 2 x 1 x 4`
- `bestTheta_s` with size `100 x 2 x 1 x 4`

## Figure Provenance

The `.fig` and `.eps` files in `results/matlab` are the original MATLAB paper
artifacts. The PNG files in `results/figures` were exported directly from the
`.fig` files using `exportPaperFigures.m`; no plotted values or styles were
changed.
