"""Reproduce the HFD v1 sample conversion without extracting video frames.

The MCAP is reconstructed from the authors' frame-aligned resampled arrays; it
is not the raw ROS bag. Trial labels stay in a separate summary, not the MCAP.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

import numpy as np


EXPECTED = {
    "sample": "4203bc5685002ba959cc6356a5d0b3231a161d6259e6335727b766e30afeee93",
    "labels": "4cfbdd9ee4b7b1b22fe38dc456b60a1be4d4b62e6deeae33b98ac8c75a26019b",
    "classes": "a529dd91b4605fad26745f591f05b68a4511d91560c4c0b75d526ab5c4f8a656",
}
TRIALS = ("trial0000", "trial0002")


def checked(path, expected):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected:
        raise ValueError(f"SHA-256 mismatch for {path}: {digest}")


def load_array(archive, name):
    file = archive.extractfile(name)
    if file is None:
        raise ValueError(f"missing archive entry {name}")
    return np.load(io.BytesIO(file.read()), allow_pickle=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sample", type=Path, required=True)
    parser.add_argument("--labels", type=Path, required=True)
    parser.add_argument("--classes", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    for key in EXPECTED:
        checked(getattr(args, key), EXPECTED[key])
    args.out.mkdir(parents=True, exist_ok=True)
    classes = json.loads(args.classes.read_text(encoding="utf-8"))
    configs = Path(__file__).resolve().parent
    with tarfile.open(args.sample, "r:gz") as sample, tarfile.open(args.labels, "r:gz") as labels:
        for trial in TRIALS:
            prefix = f"sample_training_set/{trial}/"
            names = load_array(sample, prefix + "joint_names.npy").tolist()
            seconds = load_array(sample, prefix + "head_cam_ts.npy")
            positions = load_array(sample, prefix + "joint_pos_resampled.npy")
            wrench = load_array(sample, prefix + "wrench_resampled.npy")
            if (len(seconds) != len(positions) or len(seconds) != len(wrench)
                    or positions.shape != (len(seconds), len(names))
                    or wrench.shape != (len(seconds), 6)
                    or not all(np.isfinite(x).all() for x in (seconds, positions, wrench))
                    or np.any(seconds < 0)):
                raise ValueError(f"invalid arrays for {trial}")
            times = np.rint(seconds * 1e9).astype(np.uint64)
            if np.any(times[1:] <= times[:-1]):
                raise ValueError(f"non-increasing timestamps in {trial}")
            rows = [{"t_ns": int(t), "position": pos.tolist(),
                     "force": value[:3].tolist(), "torque": value[3:].tolist()}
                    for t, pos, value in zip(times, positions, wrench)]
            row_file = args.out / f"{trial}.json"
            row_file.write_text(json.dumps({"schema": "realityos.resampled_state_rows/v1",
                                          "joint_names": names, "rows": rows}, allow_nan=False), encoding="utf-8")
            mcap = args.out / f"{trial}.mcap"
            subprocess.run([str(args.binary), "adapt-state-rows", str(row_file), "--out", str(mcap)], check=True)
            result = subprocess.run([str(args.binary), "check", str(mcap), "--config",
                                     str(configs / f"{trial}.config.json"), "--out",
                                     str(args.out / f"checked_{trial}"), "--strict"], check=False)
            label_file = labels.extractfile(f"training_labels/{trial}.json")
            if label_file is None:
                raise ValueError(f"missing label for {trial}")
            label = json.load(label_file)
            outcome = classes[label["task"] + " outcomes"][label["outcome"]]
            print(json.dumps({"trial": trial, "label_from_separate_archive": outcome,
                              "robot": label["robot"], "rows": len(rows),
                              "all_zero_wrench_rows": int(np.all(wrench == 0, axis=1).sum()),
                              "strict_exit_code": result.returncode}))
            if result.returncode != 5:
                raise RuntimeError(f"unexpected strict result for {trial}: {result.returncode}")


if __name__ == "__main__":
    main()
