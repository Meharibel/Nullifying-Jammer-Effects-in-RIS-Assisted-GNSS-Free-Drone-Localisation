# Input Data

The MAT files are unchanged copies of the supplied research inputs.

| File | Variable | Size |
|---|---|---:|
| `Drone_Trajectory.mat` | `Drone_Trajectory` | `100 x 3` |
| `J_rn.mat` | `J_rn` | `1 x 20` |
| `S_rn.mat` | `S_rn` | `1 x 20` |
| `Noise_rn.mat` | `Noise_rn` | `1 x 20` |

`Drone_Trajectory` contains the 100 three-dimensional receiving-drone
positions. The other files contain fixed jammer, desired-signal, and noise
samples used by `code/IET_Review_2.m`.
