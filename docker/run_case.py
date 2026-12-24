"""Run the authors' f1tenth_bullet_sim.py headless in one configuration.

The script is not edited: a configured copy is written to a temporary folder.
Only the switches the authors change by hand (controller on/off, disturbance,
track, number of steps), their absolute home path and the GUI connection are
set. Output: the authors' own .npy recordings, copied to --out.
"""
import argparse
import contextlib
import os
import random
import re
import runpy
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import pybullet

REPO = Path(__file__).resolve().parent.parent
HOME_PATH = "/home/mukhe027/workspace/f1tenth_bullet"


def replace_once(text, pattern, new):
    """Replace one uncommented assignment and fail if it is not unique."""
    text, count = re.subn(pattern, lambda _: new, text, flags=re.MULTILINE)
    if count != 1:
        raise RuntimeError(f"{count} matches for {pattern!r}")
    return text


def configured_script(args, work):
    text = (REPO / "f1tenth_bullet_sim.py").read_text()
    control = 0 if args.module == "none" else 1
    adaptive = 0 if args.module == "linear" else args.adaptive
    disturbance = 0 if args.module == "none" else 1
    text = replace_once(text, r"^pratik_cntrl_ON = 1", f"pratik_cntrl_ON = {control}")
    text = replace_once(text, r"^adaptive_cntrl_ON = 1", f"adaptive_cntrl_ON = {adaptive}")
    text = replace_once(text, r"^disturbance_on = 1", f"disturbance_on = {disturbance}")
    text = replace_once(text, r"^total_iter = 20000", f"total_iter = {args.steps} ")
    text = text.replace("./tracks/montreal/montreal.sdf",
                        f"./tracks/{args.track}/{args.track}.sdf")
    if args.weights:
        text = replace_once(
            text, r"^ +trueWeights = np.array\(\[0.2314, 0.16918, -0.5245, 0.1095\]\)",
            " " * 16 + f"trueWeights = np.array([{args.weights}])")
    if args.noise:
        text = replace_once(text, r"^ +disturbance = random.uniform\(0,0.15\) \+ delta",
                            " " * 20 + f"disturbance = random.uniform({args.noise}) + delta")
    text = text.replace(HOME_PATH, str(work))
    script = work / "f1tenth_bullet_sim.py"
    script.write_text(text)
    return script


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module", choices=["none", "replay", "linear", "package"], required=True,
                        help="none: gap follower; replay: recorded inputs; linear: fitted linear "
                             "feedback; package: the authors' torchDeepAdap, in the repository root")
    parser.add_argument("--adaptive", type=int, default=1, choices=[0, 1],
                        help="adaptive_cntrl_ON for the authors' package")
    parser.add_argument("--recording", help="folder to replay (module replay)")
    parser.add_argument("--nudge", type=float, default=0.0,
                        help="change of one recorded steering sample (rad), module replay")
    parser.add_argument("--reference", help="folder with the reference recording")
    parser.add_argument("--track", default="circle_cw")
    parser.add_argument("--steps", type=int, default=25000)
    parser.add_argument("--weights", help="four disturbance weights, comma separated")
    parser.add_argument("--noise", help="bounds of the uniform noise, e.g. 0,0.2")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--direct", action="store_true",
                        help="PyBullet without display and without camera image, which only the "
                             "gap follower and context_state_ON = 1 need")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    if args.direct and args.module == "none":
        parser.error("the gap follower needs the camera image")
    if args.module == "package" and not (REPO / "torchDeepAdap").is_dir():
        parser.error("torchDeepAdap is not in the repository root")

    work = Path(tempfile.mkdtemp(prefix="f1tenth_"))
    for name in ("tracks", "urdf", "gap_follower.py"):
        (work / name).symlink_to(REPO / name)
    (work / "data_collection").mkdir()
    if args.reference:
        shutil.copytree(REPO / args.reference, work / "read_data",
                        ignore=shutil.ignore_patterns("read_plots"))
    script = configured_script(args, work)

    # torchDeepAdap is imported in every mode; docker/modules holds the replacements.
    if args.module == "package":
        sys.path.insert(0, str(REPO))
        import torch
        torch.manual_seed(args.seed)
    else:
        module = "replay" if args.module == "replay" else "linear"
        sys.path.insert(0, str(REPO / "docker" / "modules" / module))
    sys.path.insert(0, str(work))
    if args.recording:
        os.environ["REPLAY_DIR"] = str(REPO / args.recording)
        os.environ["NUDGE"] = str(args.nudge)

    random.seed(args.seed)
    np.random.seed(args.seed)
    if args.module == "replay":
        # The recorded disturbance already contains the noise.
        random.uniform = lambda low, high: 0.0
    if args.direct:
        connect = pybullet.connect
        pybullet.connect = lambda mode, options="": connect(pybullet.DIRECT)
        depth = np.full((480, 640), 0.99)
        pybullet.getCameraImage = lambda *a, **k: (640, 480, None, depth, None)

    log = work / "console.txt"
    with open(log, "w") as stream, contextlib.redirect_stdout(stream):
        try:
            runpy.run_path(str(script), run_name="__main__")
        except SystemExit:
            pass
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for name in sorted((work / "data_collection").glob("*.npy")):
        shutil.copy(name, out / name.name)
    shutil.rmtree(work)


if __name__ == "__main__":
    main()
