"""Copy one LeRobot episode's named state columns into a row file.

The raw ROS 2 bags for this sample are about 10 GB each. This reads the
published Apache-2.0 parquet subset instead. It does not assign units that
info.json does not state, and it does not copy camera frames.
"""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import pyarrow.parquet as pq


def main() -> int:
    if len(sys.argv) != 4:
        print(
            "usage: extract_lerobot_state.py INFO.json EPISODE.parquet OUT.json",
            file=sys.stderr,
        )
        return 2
    info_path, episode_path, out_path = map(Path, sys.argv[1:])
    info = json.loads(info_path.read_text(encoding="utf-8"))
    names = info["features"]["observation.state"]["names"]
    expected = [
        "joint_positions.0",
        "joint_positions.1",
        "joint_positions.2",
        "joint_positions.3",
        "joint_positions.4",
        "joint_positions.5",
        "wrench.force.x",
        "wrench.force.y",
        "wrench.force.z",
        "wrench.torque.x",
        "wrench.torque.y",
        "wrench.torque.z",
    ]
    start = 19
    if names[start : start + len(expected)] != expected:
        print("observation.state names do not match the dataset card indexes", file=sys.stderr)
        return 2
    table = pq.read_table(episode_path)
    state = table.column("observation.state").to_pylist()
    timestamps = table.column("timestamp").to_pylist()
    rows = []
    for stamp, values in zip(timestamps, state, strict=True):
        rows.append(
            {
                "t_ns": int(round(float(stamp) * 1_000_000_000)),
                "position": [float(values[index]) for index in range(19, 25)],
                "force": [float(values[index]) for index in range(25, 28)],
                "torque": [float(values[index]) for index in range(28, 31)],
            }
        )
    episode_bytes = episode_path.read_bytes()
    body = {
        "schema": "realityos.resampled_state_rows/v1",
        "source_dataset": "shu4dev/aic-cable-insertion_sample",
        "source_license": "Apache-2.0",
        "source_episode": episode_path.name,
        "source_sha256": hashlib.sha256(episode_bytes).hexdigest(),
        "fps": info.get("fps"),
        "robot_type": info.get("robot_type"),
        "joint_names": [f"joint_{index}" for index in range(6)],
        "note": (
            "Timestamps are the LeRobot timestamp column converted from seconds to "
            "nanoseconds. They are not the original bag header, publish, or capture "
            "clocks. Camera frames were not copied. info.json does not state wrench "
            "or joint units, so none were assigned."
        ),
        "rows": rows,
    }
    out_path.write_text(json.dumps(body), encoding="utf-8")
    print(f"rows={len(rows)} sha256={body['source_sha256']} out={out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
