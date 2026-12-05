from __future__ import annotations
import argparse, hashlib, json, platform, shutil, subprocess, sys, tempfile, urllib.request
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools import benchmark_lerobot_v3_public as ref
REPO = "lerobot/aloha_sim_transfer_cube_scripted"
REV = "c5467ba9059e4c65f27775ced212076980a173fb"
FILES = ("meta/info.json", "meta/episodes/chunk-000/file-000.parquet", "data/chunk-000/file-000.parquet")
CAP = 5_000_000
HASHES = {
    FILES[0]: "18de12c3529c1d6dcde6fe191891a5c34e4bc8168a22a7bb007c05e4014b6ea7",
    FILES[1]: "96acb6fdda23b08b1ee91ab2d54a6f0916ff53756830ab4e4dea908d2962ff74",
    FILES[2]: "4c74dc47dd06f33105116031d9024abaa1080847dbff99629be01a2d6367e441",
}
TARGETS = {
    "duplicate_timestamp": ("timestamp_order", "timestamp_order"),
    "nonfinite_action": ("numeric_validity:action", "numeric_validity:action"),
    "missing_action": ("missing_required_feature:action", "required_feature:action"),
}
ref.FILES = FILES

def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(65536), b""):
            h.update(block)
    return h.hexdigest()

def fetch(root: Path) -> dict:
    out, total = {}, 0
    for rel in FILES:
        path = root / rel
        if not path.is_file():
            path.parent.mkdir(parents=True, exist_ok=True)
            url = f"https://huggingface.co/datasets/{REPO}/resolve/{REV}/{rel}?download=true"
            req = urllib.request.Request(url, headers={"User-Agent": "SimTooReal bounded engineering evaluation"})
            with urllib.request.urlopen(req, timeout=60) as response:
                data = response.read(CAP + 1)
            if len(data) > CAP:
                raise RuntimeError(f"input exceeds cap: {rel}")
            path.write_bytes(data)
        size = path.stat().st_size
        digest = sha(path)
        if digest != HASHES[rel]:
            raise RuntimeError(f"pinned source hash mismatch for {rel}: {digest}")
        total += size
        out[rel] = {"bytes": size, "sha256": digest}
    if total > CAP or any(p.suffix.lower() in {".mp4", ".mkv", ".webm"} for p in root.rglob("*") if p.is_file()):
        raise RuntimeError("source exceeds frozen payload/video boundary")
    return {"files": out, "total_bytes": total}

def labels(report: dict) -> dict:
    counts = defaultdict(Counter)
    for ep in report["episodes"]:
        for item in ep.get("outcome_labels", []):
            counts[item["feature"]].update(item["value_counts"])
    return {k: dict(sorted(v.items())) for k, v in sorted(counts.items())}

def failures(report: dict) -> list[str]:
    checks = list(report["checks"])
    checks += [c for ep in report["episodes"] for c in ep["checks"]]
    return sorted({c["name"] for c in checks if c["status"] == "fail"})

def normalize_labels(counts: dict, report: dict) -> dict:
    feature_names = {label["feature"] for ep in report["episodes"] for label in ep.get("outcome_labels", [])}
    if len(feature_names) != 1:
        raise RuntimeError(f"benchmark reference expects one configured annotation feature, found {sorted(feature_names)}")
    feature = next(iter(feature_names))
    dtype = report["feature_definitions"].get(feature, {}).get("dtype")
    values = {str(key).lower() if dtype == "bool" else str(key): count for key, count in counts.items()}
    return {feature: dict(sorted(values.items()))}

def change_action(source: Path, target: Path) -> None:
    ref.copy_numeric_subset(source, target)
    import pyarrow as pa
    import pyarrow.parquet as pq
    path = target / FILES[-1]
    table = pq.read_table(path)
    actions = table.column("action").to_pylist()
    actions[0][0] = float(actions[0][0]) + 0.25
    ix = table.schema.get_field_index("action")
    table = table.set_column(ix, "action", pa.array(actions, type=table.schema.field("action").type))
    pq.write_table(table, path, compression="snappy")

def run_case(kind: str, source: Path, config: Path, binary: Path, out: Path, baseline: Path | None) -> dict:
    temp = Path(tempfile.mkdtemp(prefix="simtooreal-aloha-"))
    try:
        dataset = temp / "dataset"
        if kind in {"clean", "clean_repeat"}:
            ref.copy_numeric_subset(source, dataset)
        elif kind == "baseline_change":
            change_action(source, dataset)
        else:
            ref.inject(source, dataset, kind)
        pycmd = [sys.executable, str(Path(__file__).resolve()), "--python-worker", str(dataset), str(config)]
        pyproc, pyms, pyrss = ref.run_monitored(pycmd)
        if pyproc.returncode:
            raise RuntimeError(f"Python reference failed: {pyproc.stderr}")
        py = json.loads(pyproc.stdout)
        case_out = out / kind
        case_out.mkdir()
        cmd = [str(binary), "check-lerobot", str(dataset), "--config", str(config), "--strict", "--out", str(case_out)]
        if baseline:
            cmd += ["--baseline", str(baseline)]
        rustproc, rms, rrss = ref.run_monitored(cmd)
        report_path = case_out / "LEROBOT_REPORT.json"
        report = json.loads(report_path.read_text(encoding="utf-8"))
        rf, pf = failures(report), py["findings"]
        python_labels = normalize_labels(py["outcome_label_counts"], report)
        if kind in {"clean", "clean_repeat"}:
            if rustproc.returncode or rf or pf:
                raise RuntimeError(f"clean case failed: {rustproc.returncode}, {rf}, {pf}")
            if report["episode_count"] != 50 or sum(e["row_count"] for e in report["episodes"]) != 20000:
                raise RuntimeError("clean episode/frame count mismatch")
            if labels(report) != python_labels:
                raise RuntimeError("outcome annotation mismatch")
            if report["camera_alignment"] != "not_claimed" or report["source_identity"]["video_files_read"] != 0:
                raise RuntimeError("camera/video boundary mismatch")
            if not any(x["feature"] == "observation.images.top" and x["dtype"] == "video" for x in report["unsupported_modalities"]):
                raise RuntimeError("video modality was not reported unsupported")
        elif kind == "baseline_change":
            if rustproc.returncode != 3 or pf or [x for x in rf if x != "approved_baseline_comparison"]:
                raise RuntimeError(f"baseline change produced unexpected finding: {rf}, {pf}")
            if report["baseline_comparison"]["status"] != "changed":
                raise RuntimeError("baseline deviation was not reported")
        else:
            py_target, rust_target = TARGETS[kind]
            if rustproc.returncode != 3:
                raise RuntimeError(f"{kind}: expected Rust exit 3, got {rustproc.returncode}")
            if not ref.target_defect_detected(kind, "python", pf) or not ref.target_defect_detected(kind, "rust", rf):
                raise RuntimeError(f"{kind}: target defect missed: Python {pf}; Rust {rf}")
            if py_target not in pf and not any(x.startswith(py_target + ":") for x in pf):
                raise RuntimeError(f"{kind}: Python diagnostic differs from protocol: {pf}")
            if rust_target not in rf:
                raise RuntimeError(f"{kind}: Rust diagnostic differs from protocol: {rf}")
        return {
            "case": kind,
            "python": {"findings": pf, "target_detected": ref.target_defect_detected(kind, "python", pf) if kind in TARGETS else None,
                       "outcome_label_counts_raw": py["outcome_label_counts"], "outcome_label_counts_normalized": python_labels, "wall_ms": pyms, "peak_rss_bytes_sampled": pyrss},
            "rust": {"exit_code": rustproc.returncode, "findings": rf,
                     "target_detected": ref.target_defect_detected(kind, "rust", rf) if kind in TARGETS else None,
                     "baseline_status": (report.get("baseline_comparison") or {}).get("status"),
                     "episode_count": report["episode_count"], "frame_count": sum(e["row_count"] for e in report["episodes"]),
                     "outcome_label_counts": labels(report), "semantic_fingerprint": report["semantic_fingerprint"],
                     "evidence_sha256": report["evidence_sha256"], "report_sha256": sha(report_path),
                     "wall_ms_external": rms, "wall_ms_reported": report["timing"]["wall_time_ms"],
                     "peak_rss_bytes_sampled": rrss, "source_file_bytes": report["timing"]["source_file_bytes"],
                     "video_files_read": report["source_identity"]["video_files_read"]},
        }
    finally:
        shutil.rmtree(temp)

def worker(dataset: Path, config: Path) -> int:
    print(json.dumps(ref.python_reference(dataset, config), sort_keys=True))
    return 0

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset-root", type=Path)
    ap.add_argument("--shadow-binary", type=Path, required=True)
    ap.add_argument("--config", type=Path, required=True)
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()
    binary, config, out = args.shadow_binary.resolve(), args.config.resolve(), args.out_dir.resolve()
    if not binary.is_file():
        raise SystemExit(f"checker binary not found: {binary}")
    if out.exists():
        raise SystemExit(f"refusing to overwrite {out}")
    out.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="simtooreal-aloha-source-") as temp:
        source = (args.dataset_root or (Path(temp) / "source")).resolve()
        source_info = fetch(source)
        info = json.loads((source / FILES[0]).read_text(encoding="utf-8"))
        cases = [run_case("clean", source, config, binary, out, None)]
        baseline = out / "clean" / "LEROBOT_REPORT.json"
        cases.append(run_case("clean_repeat", source, config, binary, out, None))
        if cases[0]["rust"]["semantic_fingerprint"] != cases[1]["rust"]["semantic_fingerprint"]:
            raise RuntimeError("semantic fingerprint changed across independent clean processes")
        if cases[0]["rust"]["evidence_sha256"] != cases[1]["rust"]["evidence_sha256"]:
            raise RuntimeError("evidence fingerprint changed across independent clean processes")
        for kind in ("duplicate_timestamp", "nonfinite_action", "missing_action", "baseline_change"):
            cases.append(run_case(kind, source, config, binary, out, baseline))
    defects = [c for c in cases if c["case"] in TARGETS]
    tp = sum(bool(c["rust"]["target_detected"]) for c in defects)
    result = {
        "schema": "simtooreal.lerobot_v3_benchmark/v1",
        "implementation_identity": {
            "repository_head_at_run": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
            "runner_sha256": sha(Path(__file__).resolve()), "checker_binary_sha256": sha(binary),
            "requirements_sha256": sha(config), "protocol_sha256": sha(Path(__file__).with_name("BENCHMARK_PROTOCOL.md")),
            "expected_outcomes_sha256": sha(Path(__file__).with_name("EXPECTED_OUTCOMES.json")),
            "python_reference_sha256": sha(ROOT / "tools" / "benchmark_lerobot_v3_public.py"),
            "python_version": platform.python_version(), "pyarrow_version": __import__("pyarrow").__version__,
            "psutil_version": __import__("psutil").__version__,
        },
        "dataset": {
            "repo_id": REPO, "revision": REV, "license": "Apache-2.0", "codebase_version": info["codebase_version"],
            "robot_type": info["robot_type"], "episodes": info["total_episodes"], "frames": info["total_frames"],
            "fps": info["fps"], "observation_state_shape": info["features"]["observation.state"]["shape"],
            "action_shape": info["features"]["action"]["shape"], "units_declared": False,
            "source_files": source_info["files"], "total_source_bytes": source_info["total_bytes"], "video_files_downloaded": 0, "video_files_opened": 0,
        },
        "checks": ["LeRobot version/features", "episode metadata and global row boundaries", "required state/action presence",
                   "finite numeric values", "strict per-episode timestamps", "preserve next.done annotation",
                   "comparison with clean pinned-source report"],
        "controlled_defects": {
            "true_positives": tp, "cases": len(defects), "false_negatives": len(defects)-tp,
            "abstentions": sum(c["rust"]["exit_code"] == 5 for c in defects),
            "rust_python_target_agreement": sum(c["rust"]["target_detected"] == c["python"]["target_detected"] for c in defects),
            "clean_false_positives": int(bool(cases[0]["rust"]["findings"])), "clean_cases_observed": 1,
            "scope": ["duplicate timestamp", "NaN action value", "missing required action column"],
        },
        "reproducibility": {
            "clean_semantic_equal": cases[0]["rust"]["semantic_fingerprint"] == cases[1]["rust"]["semantic_fingerprint"],
            "clean_evidence_equal": cases[0]["rust"]["evidence_sha256"] == cases[1]["rust"]["evidence_sha256"],
            "baseline_change_status": cases[-1]["rust"]["baseline_status"],
        },
        "cases": cases,
        "limitations": [
            "One simulated public dataset and three controlled defects do not estimate natural defect prevalence or arbitrary fault detection.",
            "Motor arrays have no declared physical units; actuator limits and command-observation discrepancies were not evaluated.",
            "Video metadata is reported but its payload is not fetched or opened; camera alignment is not claimed.",
            "next.done is an annotation, not task success/failure or data usability.",
            "Runtime and RSS are single process observations per case; RSS sampling is every 10 ms.",
            "The Python PyArrow implementation is an independent check implementation, not independent physical evidence.",
            "The current v0.1.0 release lacks a LeRobot v3 reader, so runtime is not comparable.",
            "The benchmark clean report is not a customer-approved baseline; a changed signal is a review finding.",
            "Hashes/fingerprints do not prove authenticity, truth, custody, or approval.",
        ],
        "reproduction_command": "cargo build --offline --jobs 1 -p realityos-verify --bin realityos-shadow; python -B examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/run_benchmark.py --shadow-binary target/debug/realityos-shadow.exe --config examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/requirements.json --out-dir examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/benchmark-20261205-run03",
        
    }
    result_path = out / "BENCHMARK.json"
    result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rows = ["# ALOHA simulated transfer-cube LeRobot v3 benchmark", "",
            f"- Revision {REV}; Apache-2.0; {source_info['total_bytes']:,} metadata/numeric bytes; video downloaded/opened: 0",
            f"- Clean source: 50 episodes / 20,000 frames; next.done retained as annotation",
            f"- Controlled defects: {tp}/3 detected; false negatives {3-tp}; abstentions {result['controlled_defects']['abstentions']}; clean false positives {result['controlled_defects']['clean_false_positives']}",
            f"- Rust/PyArrow target agreement: {result['controlled_defects']['rust_python_target_agreement']}/3",
            f"- Independent process fingerprints equal: semantic={result['reproducibility']['clean_semantic_equal']}, evidence={result['reproducibility']['clean_evidence_equal']}", "",
            "| Case | Python target | Rust target | Rust exit | Rust wall ms | RSS MiB sampled |", "|---|---:|---:|---:|---:|---:|"]
    for c in cases:
        rr, pp = c["rust"], c["python"]
        rss = (rr["peak_rss_bytes_sampled"] or 0) / (1024*1024)
        rows.append(f"| {c['case']} | {pp['target_detected']} | {rr['target_detected']} | {rr['exit_code']} | {rr['wall_ms_external']:.1f} | {rss:.1f} |")
    rows += ["", "## Limits", "",
             "The source names 14 motors but declares no physical units. No actuator limits or command-observation discrepancy were evaluated. Camera alignment is not claimed. next.done remains an annotation and is not interpreted as task success, failure, or data usability. One simulated dataset and three injected defects do not estimate natural defect prevalence or arbitrary fault detection. RealityOS Shadow v0.1.0 has no native LeRobot v3 reader, so its runtime is not comparable. Hashes identify content but do not prove authenticity, truth, or approval.", "",
             "## Reproduction", "",
             "cargo build --offline --jobs 1 -p realityos-verify --bin realityos-shadow",
             "python -B examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/run_benchmark.py --shadow-binary target/debug/realityos-shadow.exe --config examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/requirements.json --out-dir examples/shadow-hold/external/lerobot-aloha-sim-transfer-cube-v3/benchmark-20261205-run03",
             "The runner verifies pinned hashes, limits input to 5 MB, downloads no video, and refuses to overwrite output."]
    (out / "BENCHMARK.md").write_text("\n".join(rows) + "\n", encoding="utf-8")
    print(json.dumps({"result": str(result_path), "cases": len(cases), "true_positives": tp, "source_bytes": source_info["total_bytes"]}))
    return 0

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--python-worker":
        raise SystemExit(worker(Path(sys.argv[2]), Path(sys.argv[3])))
    raise SystemExit(main())