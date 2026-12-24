"""Headless demo: three checks against the authors' recordings (Fig. 3a, 3d, 4, 5).

A  reference paths by the authors' gap follower
B  recorded steering + disturbance replayed through the authors' simulator
C  closed-loop linear feedback, law fitted to the authors' recording
S  only with CHECKS=S: how far a change of 1e-9 rad in one steering sample moves
   the replays of B
P  only if the folder torchDeepAdap is in the repository: the authors' controller

The limits of A, B and C were fixed before the first run. The exit code is 0 if
A passes and all runs of B and C finish; with STRICT=1, if A, B and C all pass.
"""
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
PAPER = "read_data/read_plots/Paper_Plots/"
CIRCLE = ["--track", "circle_cw", "--steps", "25000", "--reference", PAPER + "Reference"]
MONTREAL = ["--track", "montreal", "--steps", "20000"]
DISTURBANCE = ["--weights", "0.5314,0.16918,-0.6245,0.1095", "--noise", "0,0.25"]
MAX_DEV = 0.25
SEEDS = [int(s) for s in os.environ.get("SEEDS", "0,1,2").split(",")]
CHECKS = os.environ.get("CHECKS", "ABCP")
OUT = Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="f1tenth_demo_"))


def load(folder, name):
    return np.load(Path(folder) / f"{name}.npy").astype(float).ravel()


def path_of(folder):
    return np.column_stack([load(folder, "pos_rec_x"), load(folder, "pos_rec_z")])


def deviation(run, recording):
    a, b = path_of(run), path_of(recording)
    n = min(len(a), len(b))
    gap = np.linalg.norm(a[:n] - b[:n], axis=1)
    apart = np.flatnonzero(gap > 0.01)
    return gap.max(), gap[-1], n, apart[0] if len(apart) else n


def simulate(name, *options):
    out = OUT / name
    command = [sys.executable, str(REPO / "docker/run_case.py"), "--out", str(out), *options]
    if "--direct" not in options:
        command = ["xvfb-run", "-a", "-s", "-screen 0 800x600x24", *command]
    done = subprocess.run(command, capture_output=True, text=True, check=False)
    if done.returncode:
        raise RuntimeError(f"{name}: {done.stderr[-2000:]}")
    return out


def run_all(jobs):
    with ThreadPoolExecutor(2) as pool:
        futures = {name: pool.submit(simulate, name, *options) for name, options in jobs.items()}
        return {name: future.result() for name, future in futures.items()}


def check_paths(label, jobs, recordings):
    ok = True
    for name, out in run_all(jobs).items():
        worst, final, n, close = deviation(out, REPO / recordings[name])
        good = worst <= MAX_DEV
        ok &= good
        print(f"[{label}] {name:28s} max dev {worst:.4f} m, final {final:.4f} m, {n} samples, "
              f"within 1 cm for the first {close}: {'ok' if good else 'NOT ok'}", flush=True)
    return ok


def check_a():
    jobs = {"reference_circle": ["--module", "none", *CIRCLE[:4]],
            "reference_montreal": ["--module", "none", *MONTREAL]}
    return check_paths("A", jobs, {"reference_circle": PAPER + "Reference",
                                   "reference_montreal": "read_data"})


def check_b():
    names = ["Linear_Feedback", "L1_Adaptive", "Deep_MRAC", "Deep_L1_Adaptive",
             "Best_Deep_L1_Adaptive"]
    recordings = {"replay_" + n: PAPER + n for n in names}
    jobs = {n: ["--module", "replay", "--direct", "--recording", r, *CIRCLE] for n, r in recordings.items()}
    recordings["replay_montreal"] = "data_collection"
    jobs["replay_montreal"] = ["--module", "replay", "--direct", "--recording", "data_collection",
                               "--reference", "read_data", *MONTREAL]
    return check_paths("B", jobs, recordings)


def sensitivity():
    names = ["Linear_Feedback", "L1_Adaptive", "Deep_MRAC", "Deep_L1_Adaptive",
             "Best_Deep_L1_Adaptive"]
    jobs = {f"S_{n}_{nudge}": ["--module", "replay", "--direct", "--recording", PAPER + n,
                               "--nudge", nudge, *CIRCLE] for n in names for nudge in ("0", "1e-9")}
    out = run_all(jobs)
    for name in names:
        worst = deviation(out[f"S_{name}_1e-9"], out[f"S_{name}_0"])[0]
        print(f"[S] {name:22s} 1e-9 rad in one steering sample moves the replay by up to {worst:.3f} m",
              flush=True)


def closed_loop(label, module, seeds, recorded):
    jobs = {f"{label}_seed{s}": ["--module", module, "--direct", "--seed", str(s),
                                 *CIRCLE, *DISTURBANCE] for s in seeds}
    finals = []
    for seed, out in zip(seeds, run_all(jobs).values()):
        e1 = load(out, "e1_rec")
        finals.append(e1[-1])
        print(f"[{label}] {module} seed {seed}: max e1 {e1[2:].max():.3f} m, final e1 {e1[-1]:.3f} m "
              f"(authors' recording: final {load(REPO / PAPER / recorded, 'e1_rec')[-1]:.3f} m)", flush=True)
    return finals


def check_c():
    finals = closed_loop("C", "linear", SEEDS, "Linear_Feedback")
    lost = sum(final > 1.0 for final in finals)
    print(f"[C] linear feedback loses the path (final e1 > 1 m) in {lost} of {len(finals)} runs")
    return lost == len(finals)


def plot():
    shown = {"LF": "Linear_Feedback", "L1adap": "L1_Adaptive", "Deep-MRAC": "Deep_MRAC",
             "Neural-L1": "Deep_L1_Adaptive"}
    closed = {"LF": f"C_seed{SEEDS[0]}", "Neural-L1": f"P_seed{SEEDS[0]}"}
    figure, axes = plt.subplots(1, 3, figsize=(16, 5))
    reference = path_of(REPO / PAPER / "Reference")
    for name, folder in shown.items():
        sources = [(axes[0], REPO / PAPER / folder), (axes[1], OUT / f"replay_{folder}"),
                   (axes[2], OUT / closed.get(name, "none"))]
        for axis, source in sources:
            if source.exists():
                points = path_of(source)
                axis.plot(points[:, 1], points[:, 0], label=name)
    titles = ["Authors' recordings (Fig. 3a)", "Replay of recorded inputs",
              "Closed loop (LF: law fitted to the recording)"]
    for axis, title in zip(axes, titles):
        axis.plot(reference[:, 1], reference[:, 0], "k--", label="reference")
        axis.set(title=title, xlabel="z (m)", ylabel="x (m)")
        axis.legend()
    figure.savefig(OUT / "trajectories.png", dpi=110)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    checks = {"A": check_a, "B": check_b, "C": check_c}
    results = {k: run() for k, run in checks.items() if k in CHECKS}
    if "S" in CHECKS:
        sensitivity()
    if "P" in CHECKS:
        if (REPO / "torchDeepAdap").is_dir():
            closed_loop("P", "package", SEEDS, "Deep_L1_Adaptive")
        else:
            print("[P] the authors' controllers were not run: no folder torchDeepAdap in the repository")
    plot()
    if results:
        print("[demo] CRITERIA: " + ", ".join(f"{k} {'PASS' if v else 'FAIL'}" for k, v in results.items()))
    paths = f"reference paths {'PASS' if results['A'] else 'FAIL'}, " if "A" in results else ""
    print(f"[demo] WORKING PARTS: {paths}all runs finished")
    if os.environ.get("STRICT") == "1":
        return 0 if all(results.values()) else 1
    return 0 if results.get("A", True) else 1


if __name__ == "__main__":
    sys.exit(main())
