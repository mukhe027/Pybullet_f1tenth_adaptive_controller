# Headless replication

`f1tenth_bullet_sim.py` imports the package `torchDeepAdap` (`MRAC`, `refModel`, `ackerman`, `refSignal`), which is not in this repository (issue #1). The demo checks what does not need it, against the recordings in `read_data/` and `data_collection/`.

| Check | Runs | In place of `torchDeepAdap` |
| --- | --- | --- |
| A | gap follower makes the reference paths (circle_cw, montreal) | not used by the control |
| B | recorded steering + recorded disturbance through the simulator script | `modules/replay` (plays the recordings back) |
| C | closed-loop linear feedback | `modules/linear` (law fitted to the `Linear_Feedback` recording) |
| P | the authors' controller, only if the package is there | `torchDeepAdap` in the repository root |

```
docker build -t f1tenth-l1:demo .
docker run --rm f1tenth-l1:demo                                      # all checks
docker run --rm -e CHECKS=A f1tenth-l1:demo                          # a subset
docker run --rm -e CHECKS=C -e SEEDS=0,1,2,3,4 f1tenth-l1:demo       # other seeds for C (and P)
docker run --rm -e CHECKS=S f1tenth-l1:demo                          # why B fails: sensitivity of the replays
docker run --rm -v "$PWD/torchDeepAdap:/repo/torchDeepAdap:ro" -e CHECKS=P f1tenth-l1:demo   # the package, without a new build
```

The demo prints PASS or FAIL for A, B and C. The exit code is 0 if A passes and all runs finish; with `-e STRICT=1` it is 0 only if A, B and C all pass. B and C do not (see `REPLICATION_LOG.md`).

To keep the `.npy` recordings and `trajectories.png`, mount a folder that uid 1000 can write to and set `OUT_DIR` to it.

`run_case.py` runs one configuration. It writes a configured copy of the script (switches, track, number of steps, home path) to a temporary folder; the tracked files are not changed.
