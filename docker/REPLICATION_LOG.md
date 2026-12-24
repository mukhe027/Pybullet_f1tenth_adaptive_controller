---
venue: ICRA
year: 2025
repo: mukhe027__Pybullet_f1tenth_adaptive_controller
url: https://github.com/mukhe027/Pybullet_f1tenth_adaptive_controller
commit: 0e5b573
paper: Neural L1 Adaptive Control of Vehicle Lateral Dynamics
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/README.md, docker/run_demo.py, docker/run_case.py, docker/modules/replay/torchDeepAdap/, docker/modules/linear/torchDeepAdap/
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: bundled (the authors' recordings of Fig. 3a, 4, 5, the reference of Fig. 3d and one more run on it)
demo: "authors' gap follower makes the reference paths; recorded inputs replayed; closed-loop linear feedback fitted to the recording; runs the package torchDeepAdap if it is added"
run_command: docker build -t f1tenth-l1:demo . && docker run --rm f1tenth-l1:demo
result: partial
result_detail: "controller package torchDeepAdap is not in the repository, so the paper's Neural-L1 code could not be run; reference paths match the authors' recordings within 0.5 mm (A PASS); open-loop replay of recorded inputs 2 of 6 within 0.25 m (B FAIL, the replay is sensitive to 1e-9 rad); fitted linear feedback loses the path in 2 of 3 seeds (C FAIL, 3 of 3 required), 16 of 20 in a larger check"
fixes: "replacements for the missing torchDeepAdap (replay module, linear feedback module); configured copy of the script at run time (switches, track, steps, home path); Xvfb for the camera image; PyBullet DIRECT for the controller runs; CPU torch wheel with dependencies from PyPI"
image_size: 2.65 GB
build_minutes: 9
work_minutes: 65
date: "2026-12-24"
---

## Summary

The repository simulates an F1TENTH car in PyBullet for the paper's lane-keeping experiments. The controller itself, the Python package `torchDeepAdap`, is **not in the repository** and we did not find it in a public one, so the paper's method could not be run. What can be checked without it was checked against the authors' recordings:

- The authors' gap follower and simulator, with settings changed only, reproduce the recorded reference paths to 0.3 mm (circle) and 0.5 mm (montreal).
- The recordings are the data of the paper: every curve of Fig. 3a, 4 and 5 agrees with one folder.
- Replaying the recorded steering and disturbance follows each recording to within 1 cm for the first 187 to 375 samples (9 to 19 s), then drifts. Open loop, the car is so sensitive that a change of 1e-9 rad in one steering sample moves our own runs apart by up to 1.25 m, so the drift does not point to an error in the code or in the recordings.
- The linear feedback law could be recovered from the recording (residual 0.005 rad). In closed loop it loses the path in 16 of 20 seeds, as in the paper, but in only 2 of the 3 seeds of the criterion.

Result: **partial**. Of the three criteria written before the first run, A passes, and B and C fail.

## Repository

- `f1tenth_bullet_sim.py`: whole experiment; switches are edited by hand. Imports `torchDeepAdap.torch_controller_ackerman`, `.ref_ackerman`, `.ackerman`, `.refLibrary` (lines 19-22), all missing. Open issue #1, "There is no torchDeepAdap module in the project", has no answer.
- Search for the module: GitHub code search finds it only in this file; the author's `Neural-Adaptive-Control` repository is only the project page. It is not in the git history either.
- `gap_follower.py`: makes the reference path from a rendered depth row.
- Paper: arXiv 2405.16358 (same title and DOI). It has no result tables, only figures.

Which recording belongs to which figure. This was checked with the curves in the vector graphics of the paper (arXiv version, page 9): every curve of Fig. 3a, 4 and 5 agrees with its folder within 2 mm or 0.001 rad, and with no other folder. The plot script `plot_paper_combined.py` uses the same folders and labels.

| Folder | Experiment |
| --- | --- |
| `Paper_Plots/Reference` | reference of Fig. 3a (circle_cw) |
| `Paper_Plots/Linear_Feedback`, `L1_Adaptive`, `Deep_MRAC`, `Deep_L1_Adaptive` | LF, L1adap, Deep-MRAC, Neural-L1 in Fig. 3a, 4, 5 |
| `Paper_Plots/Deep_L1_Adaptive_w_c_state` | Neural-L1 with the extra context state (`context_state_ON`), drawn by the plot script, not in the paper |
| `Paper_Plots/BEST_*`, `Best_*`, `Compare_*` | other Neural-L1 runs, not used by the plot script; `Best_*` has a smaller disturbance noise (width about 0.1 rad instead of 0.25), `Compare_*` have no recorded disturbance |
| `read_data/pos_rec_*` | reference of Fig. 3d (montreal), within 1 mm |
| `data_collection` | an adaptive run on the same path, but not a plotted one: it is up to 0.07 and 0.11 m away from the L1adap and Neural-L1 curves of Fig. 3d |
| Fig. 3b, 3c, the runs of Fig. 3d and the hardware runs (Fig. 7-9) | no recordings found, also not in the git history |

## Steps

1. Read the paper, the code, the issue and the recordings; searched for `torchDeepAdap` (not found).
2. Recovered from the recordings, before any simulation:
   - Linear feedback: `u = -2.174 e1 - 0.951 e1' - 1.180 e2 - 0.084 e2' - 0.083 u_prev + 0.381`, residual 0.005 rad. The individual coefficients are not unique (the fit window changes them); the law as a whole is well determined.
   - In the adaptive runs, `u` minus the recorded learned term is a law of the same form with similar coefficients (residual 0.002-0.006 rad): the learned term is simply added. The adaptation gains, filter and network could not be recovered.
3. Criteria, written before the first simulation run and not changed:
   - A: reference paths, largest distance to the recording <= 0.25 m on circle and montreal.
   - B: replay of recorded steering and disturbance, <= 0.25 m for all 6 recordings.
   - C: fitted linear feedback in closed loop, final e1 > 1 m in all of 3 seeds (paper: 4.8 m), with the paper's weights [0.5314, 0.16918, -0.6245, 0.1095] and noise U(0, 0.25), the width seen in the recordings.
4. Build: the PyTorch index alone failed (`No matching distribution found for flit_core`); fixed by taking the dependencies from PyPI.
5. The camera image is used only by the gap follower (check A, with Xvfb). The other runs skip it; one replay gave identical output with the display, without it, and without any image.
6. B failed, so its cause was tested: one steering sample of each circle recording was changed by 1 to 4e-9 rad. Our own replays then differ by up to 1.25 m. One changed `Best_Deep_L1_Adaptive` replay stays within 1 mm of the recording for the whole run. The 0.25 m limit was therefore not a fair demand on an open-loop replay; the FAIL stands. `CHECKS=S` repeats the test with 1e-9 rad.
7. C failed (seed 2 keeps the path). 20 seeds were run for information.
8. The first version of the demo ended with `RESULT: FAIL`. It now prints each criterion, with the same limits, and the exit code only tells if the working parts work: A passes and all runs of B and C finish. `STRICT=1` asks for all criteria.
9. Outside this image we also tried a home-made stand-in for the adaptive controllers, written from the paper; it says nothing about the authors' code, so it is left out here and served only to test that the demo runs a package named `torchDeepAdap` placed in the repository.

All runs: 2 CPU cores, no GPU.

## Result

```
[A] reference_circle             max dev 0.0003 m, final 0.0001 m, 1001 samples, within 1 cm for the first 1001: ok
[A] reference_montreal           max dev 0.0005 m, final 0.0001 m, 801 samples, within 1 cm for the first 801: ok
[B] replay_Linear_Feedback       max dev 0.7967 m, final 0.7889 m, 1001 samples, within 1 cm for the first 252: NOT ok
[B] replay_L1_Adaptive           max dev 1.3152 m, final 1.3152 m, 1001 samples, within 1 cm for the first 234: NOT ok
[B] replay_Deep_MRAC             max dev 0.9043 m, final 0.8738 m, 1001 samples, within 1 cm for the first 187: NOT ok
[B] replay_Deep_L1_Adaptive      max dev 0.1685 m, final 0.1684 m, 1001 samples, within 1 cm for the first 188: ok
[B] replay_Best_Deep_L1_Adaptive max dev 0.1228 m, final 0.1228 m, 1001 samples, within 1 cm for the first 375: ok
[B] replay_montreal              max dev 0.4023 m, final 0.4023 m, 801 samples, within 1 cm for the first 268: NOT ok
[C] linear seed 0: max e1 12.477 m, final e1 12.477 m (authors' recording: final 4.807 m)
[C] linear seed 1: max e1 5.115 m, final e1 5.115 m (authors' recording: final 4.807 m)
[C] linear seed 2: max e1 0.097 m, final e1 0.068 m (authors' recording: final 4.807 m)
[C] linear feedback loses the path (final e1 > 1 m) in 2 of 3 runs
[P] the authors' controllers were not run: no folder torchDeepAdap in the repository
[demo] CRITERIA: A PASS, B FAIL, C FAIL
[demo] WORKING PARTS: reference paths PASS, all runs finished
```

B, why it fails (`CHECKS=S`):

```
[S] Linear_Feedback        1e-9 rad in one steering sample moves the replay by up to 0.862 m
[S] L1_Adaptive            1e-9 rad in one steering sample moves the replay by up to 1.248 m
[S] Deep_MRAC              1e-9 rad in one steering sample moves the replay by up to 0.258 m
[S] Deep_L1_Adaptive       1e-9 rad in one steering sample moves the replay by up to 0.119 m
[S] Best_Deep_L1_Adaptive  1e-9 rad in one steering sample moves the replay by up to 0.002 m
```

Circle track, tracking error e1. "Recording" is computed from the authors' files, one run each:

| Controller | Paper, Fig. 3a/4 | Recording: rms / final e1 | Ours: runs with final e1 > 1 m |
| --- | --- | --- | --- |
| LF | loses the path | 2.92 / 4.81 m | 16 of 20 (law fitted to the recording) |
| Deep-MRAC | loses the path | 3.53 / 5.95 m | not run |
| L1adap | tracks | 0.102 / 0.122 m | not run |
| Neural-L1 | tracks | 0.138 / 0.195 m | not run |

LF with other disturbances, final e1 > 1 m: 9 of 20 with the paper's text (noise [-0.1, 0.1]), 18 of 20 with the script as shipped (first weight 0.2314, noise U(0, 0.15)).

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/mukhe027__Pybullet_f1tenth_adaptive_controller.git
cd mukhe027__Pybullet_f1tenth_adaptive_controller
docker build -t f1tenth-l1:demo .
docker run --rm f1tenth-l1:demo                          # prints FAIL for B and C, exit code 0
docker run --rm -e CHECKS=S f1tenth-l1:demo              # sensitivity of the replays
docker run --rm -e CHECKS=C -e SEEDS=0,1,2,3,4 f1tenth-l1:demo   # more seeds of the linear feedback
mkdir -p out && chmod 777 out
docker run --rm -v "$PWD/out:/out" -e OUT_DIR=/out f1tenth-l1:demo   # keeps recordings and trajectories.png
```

The demo takes about 5 to 10 minutes on 2 cores. With the folder `torchDeepAdap` in the repository root, the same demo also runs the authors' controller on the circle (lines `[P]`).

## Limitations / notes

- The paper's own controllers (L1adap, Deep-MRAC, Neural-L1) were not run. We do not know if `torchDeepAdap` needs other Python packages than those in the image.
- Differences between the paper's text and the released files, circle experiment. They may be wording or settings changed later:
  - Text: R = 10 m, Vx = 10 m/s. Recordings, and the axes of Fig. 3a: R = 8 m (8.1 m for a circle fitted to the whole path, 8.0 m without the first 100 samples), speed 0.5 m/s, which is also the speed of the first hardware experiment. The script commands a wheel speed of 10 rad/s, which gives 0.5 m/s with the 0.05 m wheels of the model, so the "10" may be that wheel speed. We found no note about a scale in the paper.
  - Text: noise uniform in [-0.1, 0.1]. Script: one-sided, U(0, 0.15), with U(0, 0.2), the same width as in the text, in comments.
  - The control loop runs every 25 **steps** of 2 ms, that is every 0.05 s. The error rates and the time axis use 1/25 s, so the "40 s" of Fig. 4 and 5 are 50 s of simulated time.
- In the recorded circle runs, one each, L1adap tracks slightly closer than Neural-L1 (rms 0.102 against 0.138 m). This does not contradict the paper: it calls both superior to the other two there and does not rank them. Its advantage over L1adap is for Fig. 3c and the hardware.
- The lost LF and Deep-MRAC runs end 9.1 m from the circle's centre and the outer wall is at 9.4 m: the car appears to slide along the wall, so the size of their final e1 is set by the wall as well as by the controller.
- e1 is a distance to the reference sample with the same index, so it is never negative and includes lag along the path. The first sample is compared with a placeholder (0, 0), which causes the spike at t = 0 in Fig. 4 and 5.

## Reviewer note (2026-12-24)

Recomputed with a separate script from the authors' recordings and the saved runs: the circle has a radius of 8.1 m and the car drives at 0.50 m/s; the
deviations of the replays (0.797, 1.315, 0.904, 0.169, 0.123 m) and the final errors of the recordings are those of the log. A new fit of the
linear feedback gives the same law (the recorded steering is in degrees: -124.55 / 57.3 = -2.174; residual 0.0048 rad).
The criteria file is older than the first run. `torchDeepAdap` was searched again on GitHub: only the import in this repository. Check B asked too much of an open-loop
replay, but it was fixed before and counts as FAIL. The result stays **partial**: simulator, reference paths and recordings were checked, the method of the paper was not run.
