"""Bounded LeRobot v3 check benchmark on the public PushT numeric shard.

Downloads only info.json, episode metadata, and one numeric data shard. No video
is fetched or opened. Controlled mutations are applied to temporary copies.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

REPO_ID = "lerobot/pusht"
REVISION = "7628202a2180972f291ba1bc6723834921e72c19"
FILES = (
    "meta/info.json",
    "meta/episodes/chunk-000/file-000.parquet",
    "data/chunk-000/file-000.parquet",
)
EXPECTED_SHA256 = {
    "meta/info.json": "0b46becc21ad92b117da1e95daf44110bb21d0bde75638b4ad167c8ccd959d38",
    "meta/episodes/chunk-000/file-000.parquet": "bc1226f33d3d1635ec1954f9942073709be8e106fde5f4f16b9d52edc4e0ebc4",
    "data/chunk-000/file-000.parquet": "9abc0431f12d10c33b5b37b1bf1e6e557c8ae1c8c29fb86658969e48fcbbbf01",
}
INJECTIONS = ("none", "duplicate_timestamp", "nonfinite_action", "missing_action")
TARGET_DIAGNOSTICS = {
    "python": {
        "duplicate_timestamp": "timestamp_order",
        "nonfinite_action": "numeric_validity:action",
        "missing_action": "missing_required_feature:action",
    },
    "rust": {
        "duplicate_timestamp": "timestamp_order",
        "nonfinite_action": "numeric_validity:action",
        "missing_action": "required_feature:action",
    },
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(64 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def target_defect_detected(injection: str, implementation: str, findings: list[str]) -> bool:
    if injection == "none":
        return False
    try:
        target = TARGET_DIAGNOSTICS[implementation][injection]
    except KeyError as exc:
        raise ValueError(f"no target diagnostic configured for {implementation}/{injection}") from exc
    return any(finding == target or finding.startswith(f"{target}:") for finding in findings)


def ensure_sample(root: Path) -> None:
    for relative in FILES:
        destination = root / relative
        if not destination.is_file():
            destination.parent.mkdir(parents=True, exist_ok=True)
            url = f"https://huggingface.co/datasets/{REPO_ID}/resolve/{REVISION}/{relative}?download=true"
            request = urllib.request.Request(url, headers={"User-Agent": "SimTooReal bounded evaluation"})
            with urllib.request.urlopen(request, timeout=60) as response:
                destination.write_bytes(response.read())
        actual = sha256(destination)
        if actual != EXPECTED_SHA256[relative]:
            raise RuntimeError(f"source hash mismatch for {relative}: {actual}")
    if list(root.rglob("*.mp4")):
        raise RuntimeError("benchmark input root unexpectedly contains video files")


def copy_numeric_subset(source: Path, destination: Path) -> None:
    for relative in FILES:
        target = destination / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / relative, target)


def inject(source: Path, destination: Path, kind: str) -> None:
    copy_numeric_subset(source, destination)
    if kind == "none":
        return
    import pyarrow as pa
    import pyarrow.parquet as pq

    data_path = destination / FILES[-1]
    table = pq.read_table(data_path)
    if kind == "duplicate_timestamp":
        episode = table.column("episode_index").to_pylist()
        stamps = table.column("timestamp").to_pylist()
        indexes = table.column("index").to_pylist()
        first = next(i for i, value in enumerate(episode) if value == 0)
        second = next(i for i, value in enumerate(episode) if value == 0 and indexes[i] > indexes[first])
        stamps[second] = stamps[first]
        table = table.set_column(table.schema.get_field_index("timestamp"), "timestamp", pa.array(stamps, type=table.schema.field("timestamp").type))
    elif kind == "nonfinite_action":
        actions = table.column("action").to_pylist()
        episode = table.column("episode_index").to_pylist()
        row = next(i for i, value in enumerate(episode) if value == 0)
        actions[row][0] = float("nan")
        table = table.set_column(table.schema.get_field_index("action"), "action", pa.array(actions, type=table.schema.field("action").type))
    elif kind == "missing_action":
        table = table.drop(["action"])
    else:
        raise ValueError(kind)
    pq.write_table(table, data_path, compression="snappy")


def python_reference(dataset: Path, config_path: Path) -> dict[str, Any]:
    """Independent PyArrow implementation of the same bounded checks."""
    import pyarrow.parquet as pq

    started = time.perf_counter()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    info = json.loads((dataset / "meta/info.json").read_text(encoding="utf-8"))
    metadata_files = sorted((dataset / "meta/episodes").rglob("*.parquet"))
    episodes = []
    metadata_columns = [
        "episode_index", "length", "dataset_from_index", "dataset_to_index",
        "data/chunk_index", "data/file_index", "tasks",
    ]
    for path in metadata_files:
        table = pq.read_table(path, columns=metadata_columns)
        episodes.extend(table.to_pylist())
    episodes.sort(key=lambda episode: episode["episode_index"])
    findings: list[str] = []
    if len(episodes) != info.get("total_episodes"):
        findings.append("episode_metadata_count")
    next_index = 0
    for expected, episode in enumerate(episodes):
        length = int(episode["length"])
        start = int(episode["dataset_from_index"])
        end = int(episode["dataset_to_index"])
        if episode["episode_index"] != expected or end - start != length or start != next_index:
            findings.append("episode_metadata_integrity")
        next_index = end

    required = set(config.get("required_features", []))
    limits = config.get("limits", [])
    numeric = required | {item["feature"] for item in limits}
    timestamp = config.get("timestamp_feature", "timestamp")
    outcome_features = set(config.get("outcome_label_features", []))
    columns = numeric | outcome_features | {timestamp, "episode_index", "index"}
    by_shard: dict[tuple[int, int], list[dict[str, Any]]] = defaultdict(list)
    for episode in episodes:
        key = (int(episode["data/chunk_index"]), int(episode["data/file_index"]))
        by_shard[key].append(episode)
    episode_state: dict[int, dict[str, Any]] = {
        int(ep["episode_index"]): {
            "rows": 0, "last_timestamp": None, "timestamp_bad": False,
            "index_bad": False, "nonfinite": Counter(), "outcomes": Counter(),
            "expected_from": int(ep["dataset_from_index"]), "length": int(ep["length"]),
        }
        for ep in episodes
    }
    info_features = info.get("features", {})
    source_files: list[dict[str, Any]] = []
    for relative in FILES:
        path = dataset / relative
        source_files.append({"path": relative, "sha256": sha256(path), "bytes": path.stat().st_size})
    template = info.get("data_path", "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet")
    for (chunk, file_index), shard_episodes in by_shard.items():
        relative = template.replace("{chunk_index:03d}", f"{chunk:03d}").replace("{file_index:03d}", f"{file_index:03d}")
        path = dataset / relative
        schema_names = set(pq.ParquetFile(path).schema_arrow.names)
        for feature in required:
            if feature not in schema_names:
                findings.append(f"missing_required_feature:{feature}")
        selected_columns = sorted(columns & schema_names)
        table = pq.read_table(path, columns=selected_columns)
        for row_number, row in enumerate(table.to_pylist()):
            episode_index = row.get("episode_index")
            if episode_index not in episode_state:
                continue
            state = episode_state[episode_index]
            position = state["rows"]
            state["rows"] += 1
            observed_index = row.get("index")
            if observed_index != state["expected_from"] + position:
                state["index_bad"] = True
            stamp = row.get(timestamp)
            if stamp is None or not math.isfinite(float(stamp)):
                state["timestamp_bad"] = True
            elif state["last_timestamp"] is not None and float(stamp) <= state["last_timestamp"]:
                state["timestamp_bad"] = True
            state["last_timestamp"] = None if stamp is None else float(stamp)
            for feature in numeric:
                value = row.get(feature)
                values = value if isinstance(value, list) else [value]
                if value is None or any(item is None or not math.isfinite(float(item)) for item in values):
                    state["nonfinite"][feature] += 1
            for feature in outcome_features:
                label = row.get(feature)
                state["outcomes"][str(label)] += 1
    for episode_index, state in episode_state.items():
        if state["rows"] != state["length"]:
            findings.append(f"episode_row_count:{episode_index}")
        if state["index_bad"]:
            findings.append(f"episode_row_boundaries:{episode_index}")
        if state["timestamp_bad"]:
            findings.append(f"timestamp_order:{episode_index}")
        for feature in numeric:
            if state["nonfinite"][feature]:
                findings.append(f"numeric_validity:{feature}:{episode_index}")
    outcome_counts = Counter()
    for state in episode_state.values():
        outcome_counts.update(state["outcomes"])
    return {
        "implementation": "independent_pyarrow_reference",
        "dataset_version": info["codebase_version"],
        "episode_count": len(episodes),
        "frame_count": sum(state["rows"] for state in episode_state.values()),
        "findings": sorted(set(findings)),
        "detected": bool(findings),
        "outcome_label_counts": dict(sorted(outcome_counts.items())),
        "source_files": source_files,
        "video_files_read": 0,
        "wall_time_ms": (time.perf_counter() - started) * 1000,
    }


def run_monitored(command: list[str]) -> tuple[subprocess.CompletedProcess[str], float, int | None]:
    try:
        import psutil
    except ImportError as exc:
        raise RuntimeError("peak-memory sampling needs psutil (python -m pip install psutil)") from exc
    started = time.perf_counter()
    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as stdout_file, tempfile.TemporaryFile(
        mode="w+t", encoding="utf-8"
    ) as stderr_file:
        process = subprocess.Popen(command, stdout=stdout_file, stderr=stderr_file, text=True)
        proc = psutil.Process(process.pid)
        peak = 0
        while process.poll() is None:
            try:
                peak = max(peak, proc.memory_info().rss)
                for child in proc.children(recursive=True):
                    try:
                        peak = max(peak, child.memory_info().rss)
                    except psutil.Error:
                        pass
            except psutil.Error:
                pass
            time.sleep(0.01)
        stdout_file.seek(0)
        stderr_file.seek(0)
        stdout = stdout_file.read()
        stderr = stderr_file.read()
    result = subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
    return result, (time.perf_counter() - started) * 1000, peak or None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset-root", type=Path, help="local copy; if omitted, fetch the three pinned non-video files")
    parser.add_argument("--shadow-binary", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    if args.out_dir.exists():
        raise SystemExit(f"refusing to overwrite {args.out_dir}")
    args.out_dir.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="lerobot-pusht-benchmark-") as temporary:
        temporary_root = Path(temporary)
        source = args.dataset_root or temporary_root / "source"
        ensure_sample(source)
        metadata = json.loads((source / "meta/info.json").read_text(encoding="utf-8"))
        cases: list[dict[str, Any]] = []
        baseline_report: Path | None = None
        for kind in INJECTIONS:
            dataset = temporary_root / f"dataset-{kind}"
            inject(source, dataset, kind)
            out = args.out_dir / kind
            out.mkdir()
            python_command = [sys.executable, __file__, "--python-worker", str(dataset), str(args.config)]
            python_process, python_wall, python_peak = run_monitored(python_command)
            if python_process.returncode != 0:
                raise RuntimeError(f"Python reference failed: {python_process.stderr}")
            python_result = json.loads(python_process.stdout)

            rust_command = [
                str(args.shadow_binary), "check-lerobot", str(dataset), "--config", str(args.config),
                "--strict", "--out", str(out),
            ]
            if baseline_report is not None:
                rust_command.extend(["--baseline", str(baseline_report)])
            rust_process, rust_wall, rust_peak = run_monitored(rust_command)
            if kind == "none":
                if rust_process.returncode != 0:
                    raise RuntimeError(f"Rust clean check failed: {rust_process.stderr}")
                baseline_report = out / "LEROBOT_REPORT.json"
            elif rust_process.returncode != 3:
                raise RuntimeError(f"Rust did not return expected controlled-deviation code for {kind}: {rust_process.returncode}; {rust_process.stderr}")
            rust_report = json.loads((out / "LEROBOT_REPORT.json").read_text(encoding="utf-8"))
            rust_checks = rust_report["checks"] + [
                check for episode in rust_report["episodes"] for check in episode["checks"]
            ]
            rust_findings = sorted({check["name"] for check in rust_checks if check["status"] == "fail"})
            python_findings = python_result["findings"]
            outcome_counts: dict[str, Counter[str]] = defaultdict(Counter)
            for episode in rust_report["episodes"]:
                for label in episode.get("outcome_labels", []):
                    outcome_counts[label["feature"]].update(label["value_counts"])
            cases.append({
                "injection": kind,
                "expected": "clean" if kind == "none" else "detected",
                "python": {
                    "detected": python_result["detected"],
                    "findings": python_findings,
                    "target_defect_detected": target_defect_detected(kind, "python", python_findings),
                    "target_diagnostic": TARGET_DIAGNOSTICS["python"].get(kind),
                    "outcome_label_counts": python_result["outcome_label_counts"],
                    "wall_ms_external": python_wall,
                    "peak_rss_bytes_sampled": python_peak,
                },
                "rust": {
                    "exit_code": rust_process.returncode,
                    "findings": rust_findings,
                    "target_defect_detected": target_defect_detected(kind, "rust", rust_findings),
                    "outcome_label_counts": {
                        feature: dict(sorted(counts.items()))
                        for feature, counts in sorted(outcome_counts.items())
                    },
                    "baseline_status": (rust_report.get("baseline_comparison") or {}).get("status"),
                    "semantic_fingerprint": rust_report["semantic_fingerprint"],
                    "evidence_sha256": rust_report["evidence_sha256"],
                    "report_sha256": sha256(out / "LEROBOT_REPORT.json"),
                    "baseline_report_sha256": (rust_report.get("baseline_comparison") or {}).get("baseline_report_sha256"),
                    "target_diagnostic": TARGET_DIAGNOSTICS["rust"].get(kind),
                    "wall_ms_external": rust_wall,
                    "wall_ms_reported": rust_report["timing"]["wall_time_ms"],
                    "peak_rss_bytes_sampled": rust_peak,
                    "source_file_bytes": rust_report["timing"]["source_file_bytes"],
                    "video_files_read": rust_report["source_identity"]["video_files_read"],
                },
            })

    controlled = [case for case in cases if case["injection"] != "none"]
    clean_case = next(case for case in cases if case["injection"] == "none")
    results = {
        "schema": "simtooreal.lerobot_v3_benchmark/v1",
        "implementation_identity": {
            "repository_head_at_run": subprocess.check_output(
                ["git", "rev-parse", "HEAD"], cwd=Path(__file__).resolve().parents[1], text=True
            ).strip(),
            "rust_checker_binary_sha256": sha256(args.shadow_binary.resolve()),
            "benchmark_and_python_reference_sha256": sha256(Path(__file__).resolve()),
            "requirements_sha256": sha256(args.config.resolve()),
            "python_version": platform.python_version(),
            "pyarrow_version": __import__("pyarrow").__version__,
            "psutil_version": __import__("psutil").__version__,
        },
        "dataset": {
            "repo_id": REPO_ID,
            "revision": REVISION,
            "license": "MIT (dataset page metadata)",
            "codebase_version": metadata["codebase_version"],
            "episodes": metadata["total_episodes"],
            "frames": metadata["total_frames"],
            "downloaded_files": list(FILES),
            "video_files_downloaded": 0,
            "source_sha256": EXPECTED_SHA256,
        },
        "checks": [
            "episode metadata counts and global row boundaries",
            "configured required state and action presence",
            "finite state and action values",
            "strict per-episode timestamp ordering",
            "task success labels are counted as annotations only",
            "exact comparison with the selected baseline report",
        ],
        "controlled_injections": {
            "true_positives": sum(case["rust"]["target_defect_detected"] for case in controlled),
            "cases": len(controlled),
            "false_negatives": sum(not case["rust"]["target_defect_detected"] for case in controlled),
            "python_rust_target_agreement": sum(
                case["python"]["target_defect_detected"] == case["rust"]["target_defect_detected"]
                for case in controlled
            ),
            "abstentions": sum(case["rust"]["exit_code"] == 5 for case in controlled),
            "clean_source_python_detected": clean_case["python"]["detected"],
            "clean_source_rust_exit_code": clean_case["rust"]["exit_code"],
            "clean_false_positive": bool(clean_case["rust"]["exit_code"] != 0 or clean_case["rust"]["findings"]),
            "coverage_scope": ["duplicate or decreasing timestamp", "non-finite action value", "missing required action column"],
        },
        "cases": cases,
        "limitations": [
            "One public simulated robotics dataset and three controlled mutations do not estimate performance on arbitrary real-world defects.",
            "The public source has no calibrated physical-unit declarations for its state/action features; no physical limits were applied.",
            "Peak RSS is sampled every 10 ms and may miss short-lived maxima.",
            "One process run per case is reported for runtime and sampled peak RSS; this is not a statistical performance comparison.",
            "Python reference and Rust checker implement the same declared checks independently; agreement is not independent physical truth.",
            "A changed baseline is a review signal, not proof of physical failure.",
            "The v0.1.0 release source has no check-lerobot command or native LeRobot v3 reader, so release execution metrics are not comparable.",
        ],
        "reproduction": {
            "command": "python -B tools/benchmark_lerobot_v3_public.py --dataset-root <pinned-three-file-dataset> --shadow-binary <realityos-shadow> --config <requirements.json> --out-dir <new-output-directory>",
            "rust_tests": ["python -B -m unittest -v tools.test_benchmark_lerobot_v3_monitor"],
        },
    }
    result_path = args.out_dir / "BENCHMARK.json"
    result_path.write_text(json.dumps(results, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({"result": str(result_path), "cases": len(cases), "true_positives": results["controlled_injections"]["true_positives"]}))
    return 0


def python_worker(dataset: Path, config_path: Path) -> int:
    result = python_reference(dataset, config_path)
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "--python-worker":
        raise SystemExit(python_worker(Path(sys.argv[2]), Path(sys.argv[3])))
    raise SystemExit(main())
