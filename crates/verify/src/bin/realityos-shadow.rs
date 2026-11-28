//! Offline recorded-grasp shadow check. Not a safety controller and not a hardware authority.

use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;
use std::time::Instant;

use realityos_ros2::cdr_msgs::{encode_joint_state, Header, JointStateMsg};
use realityos_ros2::native::{
    read_bytes, read_path, write_bag, BagCompression, OutgoingMessage, COMPRESSED_IMAGE_SCHEMA,
    JOINT_STATE_SCHEMA,
};
use realityos_verify::regression::{
    check_path, compare_exit_status, compare_paths, finalize_cli_report, load_config,
    render_compare_markdown, render_markdown as render_regression, sha256_file,
};
use realityos_verify::shadow_hold::{
    check_recording, pack_frozen_trial, pack_synthetic, render_markdown, write_json_pretty,
    Requirements,
};

fn main() -> ExitCode {
    let mut args = env::args().skip(1).collect::<Vec<_>>();
    let Some(command) = args.first().cloned() else {
        usage();
        return ExitCode::from(2);
    };
    args.remove(0);
    let result = match command.as_str() {
        "inspect" => cmd_inspect(&args),
        "check" if args.first().is_some_and(|arg| !arg.starts_with("--")) => {
            cmd_check_config(&args)
        }
        "check" => cmd_check(&args).map(|()| 0),
        "compare" => cmd_compare(&args),
        "pack-frozen" => cmd_pack_frozen(&args).map(|()| 0),
        "pack-synthetic" => cmd_pack_synthetic(&args).map(|()| 0),
        "bench" => cmd_bench(&args).map(|()| 0),
        "bench-scale" => cmd_bench_scale(&args),
        _ => {
            usage();
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(code) => ExitCode::from(code),
        Err(error) => {
            eprintln!("realityos-shadow: {error}");
            ExitCode::from(4)
        }
    }
}

fn usage() {
    eprintln!(
        "\
usage:
  realityos-shadow inspect RECORDING [--out DIR]
  realityos-shadow check RECORDING --config FILE [--out DIR] [--strict]
  realityos-shadow compare BASELINE CANDIDATE --config FILE [--out DIR] [--strict]
  realityos-shadow bench-scale --out DIR
  realityos-shadow check --mcap FILE --requirements FILE --out DIR
  realityos-shadow pack-frozen --root DIR --trial ID --out DIR
  realityos-shadow pack-synthetic --kind vertical_hold|horizontal_pinch --out DIR
  realityos-shadow bench --mcap FILE --requirements FILE --iterations N

Exit 0: no requirement violation or confirmed failure. Stored class checks_incomplete means a check is inconclusive, so that code is not a completed check. With --strict, stored class strict_inconclusive matches exit 5 and is not a completed check.
Exit 2: usage.
Exit 3: a requirement violation or confirmed failure is present.
Exit 4: the tool could not read or run.
Exit 5: --strict and a requested check is unavailable or inconclusive.
An anomaly does not by itself select exit 3.
A legacy check, pack, or bench error is a tool error and exits 4."
    );
}

fn cmd_inspect(args: &[String]) -> Result<u8, String> {
    let recording = positional(args, 0, "RECORDING")?;
    let read = read_path(Path::new(&recording), &BTreeSet::new()).map_err(|err| err.to_string())?;
    let json = serde_json::to_string_pretty(&read.inspection).map_err(|err| err.to_string())?;
    if let Some(out) = optional(args, "--out") {
        let dir = Path::new(&out);
        fs::create_dir_all(dir).map_err(|err| err.to_string())?;
        fs::write(dir.join("INSPECTION.json"), &json).map_err(|err| err.to_string())?;
        println!("inspection out={}", dir.display());
    } else {
        println!("{json}");
    }
    Ok(0)
}

fn cmd_check_config(args: &[String]) -> Result<u8, String> {
    let recording = positional(args, 0, "RECORDING")?;
    let config = load_config(Path::new(&flag(args, "--config")?)).map_err(|err| err.to_string())?;
    let strict = args.iter().any(|arg| arg == "--strict");
    let mut report = check_path(Path::new(&recording), &config).map_err(|err| err.to_string())?;
    let code = finalize_cli_report(&mut report, strict);
    write_product(
        optional(args, "--out").as_deref(),
        "REGRESSION_REPORT.json",
        "REGRESSION_REPORT.md",
        &report,
        &render_regression(&report),
    )?;
    println!(
        "exit_code={code} exit_class={} violations={} anomalies={} sha256={} wall_ms={}",
        report.exit_class,
        count_kind(&report, "requirement_violation"),
        count_kind(&report, "anomaly"),
        report.recording_sha256,
        report.timing.wall_time_ms
    );
    Ok(code)
}

fn cmd_compare(args: &[String]) -> Result<u8, String> {
    let baseline = positional(args, 0, "BASELINE")?;
    let candidate = positional(args, 1, "CANDIDATE")?;
    let config = load_config(Path::new(&flag(args, "--config")?)).map_err(|err| err.to_string())?;
    let strict = args.iter().any(|arg| arg == "--strict");
    let report = compare_paths(Path::new(&baseline), Path::new(&candidate), &config)
        .map_err(|err| err.to_string())?;
    let code = compare_exit_status(&report, strict);
    write_product(
        optional(args, "--out").as_deref(),
        "COMPARE_REPORT.json",
        "COMPARE_REPORT.md",
        &report,
        &render_compare_markdown(&report),
    )?;
    println!(
        "exit_code={code} exit_class={} comparison_findings={} baseline={} candidate={}",
        report.exit_class,
        report.findings.len(),
        report.baseline_sha256,
        report.candidate_sha256
    );
    Ok(code)
}

fn cmd_bench_scale(args: &[String]) -> Result<u8, String> {
    let out = flag(args, "--out")?;
    if flag(args, "--messages").is_err() {
        return bench_scale_each_size_in_its_own_process(&out);
    }
    let messages: u32 = flag(args, "--messages")?
        .parse()
        .map_err(|_| "--messages must be 1000, 10000, or 100000".to_string())?;
    if !matches!(messages, 1_000 | 10_000 | 100_000) {
        return Err("--messages must be 1000, 10000, or 100000".into());
    }
    let row = bench_one_size(Path::new(&out), messages)?;
    println!(
        "{}",
        serde_json::to_string_pretty(&row).map_err(|err| err.to_string())?
    );
    Ok(0)
}

fn bench_scale_each_size_in_its_own_process(out: &str) -> Result<u8, String> {
    let exe = std::env::current_exe().map_err(|err| format!("cannot find this executable: {err}"))?;
    let mut rows = Vec::new();
    for messages in [1_000u32, 10_000, 100_000] {
        let output = std::process::Command::new(&exe)
            .args([
                "bench-scale",
                "--out",
                out,
                "--messages",
                &messages.to_string(),
            ])
            .output()
            .map_err(|err| format!("cannot run size {messages}: {err}"))?;
        if !output.status.success() {
            return Err(format!(
                "size {messages} failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
        let row: serde_json::Value = serde_json::from_slice(&output.stdout).map_err(|err| {
            format!(
                "size {messages} did not return a row: {err}; {}",
                String::from_utf8_lossy(&output.stdout)
            )
        })?;
        rows.push(row);
    }
    let body = serde_json::to_string_pretty(&rows).map_err(|err| err.to_string())?;
    let dir = Path::new(out);
    fs::create_dir_all(dir).map_err(|err| err.to_string())?;
    fs::write(dir.join("SCALE_BENCH.json"), &body).map_err(|err| err.to_string())?;
    println!("{body}");
    Ok(0)
}

fn bench_one_size(dir: &Path, messages: u32) -> Result<serde_json::Value, String> {
    fs::create_dir_all(dir).map_err(|err| err.to_string())?;
    {
        let mut outgoing = Vec::new();
        outgoing.push(OutgoingMessage {
            topic: "/cam/image/compressed".into(),
            schema_name: "sensor_msgs/msg/CompressedImage".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: COMPRESSED_IMAGE_SCHEMA.into(),
            log_time_ns: 1,
            publish_time_ns: None,
            sequence: 1,
            payload: vec![0x5A; 65_536],
        });
        for index in 0..messages {
            let time = 1_000_000 + u64::from(index) * 10_000_000;
            let payload = encode_joint_state(&JointStateMsg {
                header: Header {
                    sec: (time / 1_000_000_000) as i32,
                    nanosec: (time % 1_000_000_000) as u32,
                    frame_id: "base".into(),
                },
                name: vec!["j1".into()],
                position: vec![index as f64 * 1.0e-4],
                velocity: vec![0.0],
                effort: vec![],
            })
            .map_err(|err| err.to_string())?;
            outgoing.push(OutgoingMessage {
                topic: "/joint_states".into(),
                schema_name: "sensor_msgs/msg/JointState".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: JOINT_STATE_SCHEMA.into(),
                log_time_ns: time,
                publish_time_ns: None,
                sequence: index + 1,
                payload,
            });
        }
        let bytes = write_bag(&outgoing, BagCompression::Zstd, true, Some(65_536))
            .map_err(|err| err.to_string())?;
        let path = dir.join(format!("scale_{messages}.mcap"));
        fs::write(&path, &bytes).map_err(|err| err.to_string())?;
        let mut topics = BTreeSet::new();
        topics.insert("/joint_states".into());
        let started = Instant::now();
        let read = read_bytes(&bytes, &topics).map_err(|err| err.to_string())?;
        let wall_ms = started.elapsed().as_millis();
        let memory = current_process_memory();
        let file_sha256 = sha256_file(&path).map_err(|err| err.to_string())?;
        let (working_set_bytes, private_bytes, memory_error) = match &memory {
            Ok((working, private)) => (Some(*working), Some(*private), None),
            Err(err) => (None, None, Some(err.as_str())),
        };
        return Ok(serde_json::json!({
            "messages": messages,
            "decoded_joint_samples": read.decoded.joints.len(),
            "file_bytes": bytes.len(),
            "bytes_read": read.stats.bytes_read,
            "chunks_read": read.stats.chunks_read,
            "chunks_skipped": read.stats.chunks_skipped,
            "max_chunk_request_bytes": read.stats.max_chunk_request_bytes,
            "max_read_chunk_uncompressed_bytes": read.stats.max_read_chunk_uncompressed_bytes,
            "wall_ms": wall_ms,
            "working_set_bytes": working_set_bytes,
            "private_bytes": private_bytes,
            "memory_error": memory_error,
            "memory_note": "This process decoded only this size. working_set_bytes and private_bytes are sampled after the decode returns, while the file bytes and decoded samples are still held. This is not an allocator peak and not a fleet measurement. wall_ms uses a 1 ms timer. A value of 0 is that timer's floor, not a measured sub-millisecond decode.",
            "file_sha256": file_sha256,
        }));
    }
}

fn current_process_memory() -> Result<(u64, u64), String> {
    let pid = std::process::id();
    let output = std::process::Command::new("powershell")
        .args([
            "-NoProfile",
            "-Command",
            &format!(
                "$p = Get-Process -Id {pid}; Write-Output $p.WorkingSet64; Write-Output $p.PrivateMemorySize64"
            ),
        ])
        .output()
        .map_err(|err| format!("cannot sample process memory: {err}"))?;
    if !output.status.success() {
        return Err(format!(
            "cannot sample process memory: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ));
    }
    let text = String::from_utf8_lossy(&output.stdout);
    let mut lines = text.lines().filter(|line| !line.trim().is_empty());
    let working = lines
        .next()
        .ok_or("process memory sample did not include a working set")?
        .trim()
        .parse::<u64>()
        .map_err(|err| format!("cannot parse working set: {err}"))?;
    let private = lines
        .next()
        .ok_or("process memory sample did not include private bytes")?
        .trim()
        .parse::<u64>()
        .map_err(|err| format!("cannot parse private bytes: {err}"))?;
    Ok((working, private))
}

fn write_product(
    out: Option<&str>,
    json_name: &str,
    markdown_name: &str,
    value: &impl serde::Serialize,
    markdown: &str,
) -> Result<(), String> {
    let json = serde_json::to_string_pretty(value).map_err(|err| err.to_string())?;
    if let Some(out) = out {
        let dir = Path::new(out);
        fs::create_dir_all(dir).map_err(|err| err.to_string())?;
        fs::write(dir.join(json_name), json).map_err(|err| err.to_string())?;
        fs::write(dir.join(markdown_name), markdown).map_err(|err| err.to_string())?;
    } else {
        println!("{json}");
    }
    Ok(())
}

fn count_kind(report: &realityos_verify::regression::Report, kind: &str) -> usize {
    report
        .checks
        .iter()
        .flat_map(|check| check.findings.iter())
        .filter(|finding| finding.kind == kind)
        .count()
}

fn positional(args: &[String], index: usize, name: &str) -> Result<String, String> {
    args.iter()
        .filter(|arg| !arg.starts_with("--"))
        .nth(index)
        .cloned()
        .filter(|value| !value.is_empty())
        .ok_or_else(|| format!("{name} is required"))
}

fn optional(args: &[String], name: &str) -> Option<String> {
    flag(args, name).ok()
}

fn cmd_check(args: &[String]) -> Result<(), String> {
    let mcap = flag(args, "--mcap")?;
    let requirements_path = flag(args, "--requirements")?;
    let out = flag(args, "--out")?;
    let requirements = read_requirements(Path::new(&requirements_path))?;
    let bytes = fs::read(&mcap).map_err(|err| format!("cannot read {mcap}: {err}"))?;
    let report = check_recording(&bytes, &requirements).map_err(|err| err.to_string())?;
    write_report(&out, &report)
}

fn cmd_pack_frozen(args: &[String]) -> Result<(), String> {
    let root = flag(args, "--root")?;
    let trial = flag(args, "--trial")?;
    let out = flag(args, "--out")?;
    let packed = pack_frozen_trial(
        Path::new(&root),
        "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
        "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
        "robots/bundles/arm_gripper_lift/model.xml",
        &trial,
    )
    .map_err(|err| err.to_string())?;
    write_pack(&out, &packed.mcap, &packed.requirements, &packed.manual)
}

fn cmd_pack_synthetic(args: &[String]) -> Result<(), String> {
    let kind = flag(args, "--kind")?;
    let out = flag(args, "--out")?;
    let packed = pack_synthetic(&kind).map_err(|err| err.to_string())?;
    write_pack(&out, &packed.mcap, &packed.requirements, &packed.manual)
}

fn cmd_bench(args: &[String]) -> Result<(), String> {
    let mcap = flag(args, "--mcap")?;
    let requirements_path = flag(args, "--requirements")?;
    let iterations: u32 = flag(args, "--iterations")?
        .parse()
        .map_err(|_| "--iterations must be a positive integer".to_string())?;
    if iterations == 0 {
        return Err("--iterations must be a positive integer".into());
    }
    let requirements = read_requirements(Path::new(&requirements_path))?;
    let bytes = fs::read(&mcap).map_err(|err| format!("cannot read {mcap}: {err}"))?;
    let started = Instant::now();
    let mut detected = false;
    for _ in 0..iterations {
        let report = check_recording(&bytes, &requirements).map_err(|err| err.to_string())?;
        detected = report.known_discrepancy.detected;
    }
    let elapsed_ns = started.elapsed().as_nanos();
    println!(
        "{{\"iterations\":{iterations},\"rust_mcap_check_ns_total\":{elapsed_ns},\"rust_mcap_check_ns_per_call\":{},\"known_discrepancy_detected\":{detected}}}",
        elapsed_ns / u128::from(iterations)
    );
    Ok(())
}

fn write_pack(
    out: &str,
    mcap: &[u8],
    requirements: &Requirements,
    manual: &impl serde::Serialize,
) -> Result<(), String> {
    let dir = Path::new(out);
    fs::create_dir_all(dir).map_err(|err| format!("cannot create {out}: {err}"))?;
    fs::write(dir.join("trace.mcap"), mcap).map_err(|err| err.to_string())?;
    fs::write(
        dir.join("requirements.json"),
        write_json_pretty(requirements).map_err(|err| err.to_string())?,
    )
    .map_err(|err| err.to_string())?;
    fs::write(
        dir.join("manual_rows.json"),
        write_json_pretty(manual).map_err(|err| err.to_string())?,
    )
    .map_err(|err| err.to_string())?;
    let report = check_recording(mcap, requirements).map_err(|err| err.to_string())?;
    write_report(out, &report)
}

fn write_report(
    out: &str,
    report: &realityos_verify::shadow_hold::EvidenceReport,
) -> Result<(), String> {
    let dir = Path::new(out);
    fs::create_dir_all(dir).map_err(|err| format!("cannot create {out}: {err}"))?;
    fs::write(
        dir.join("EVIDENCE_REPORT.json"),
        write_json_pretty(report).map_err(|err| err.to_string())?,
    )
    .map_err(|err| err.to_string())?;
    fs::write(dir.join("EVIDENCE_REPORT.md"), render_markdown(report))
        .map_err(|err| err.to_string())?;
    println!(
        "recording_class={} decision={} scalar_accepts={} known_discrepancy={} out={}",
        report.recording_class,
        report.prediction.decision,
        report.scalar_baseline.would_accept,
        report.known_discrepancy.detected,
        dir.display()
    );
    Ok(())
}

fn read_requirements(path: &Path) -> Result<Requirements, String> {
    let bytes = fs::read(path).map_err(|err| format!("cannot read {}: {err}", path.display()))?;
    serde_json::from_slice(&bytes).map_err(|err| format!("requirements json: {err}"))
}

fn flag(args: &[String], name: &str) -> Result<String, String> {
    let index = args
        .iter()
        .position(|arg| arg == name)
        .ok_or_else(|| format!("{name} is required"))?;
    args.get(index + 1)
        .cloned()
        .filter(|value| !value.starts_with("--"))
        .ok_or_else(|| format!("{name} needs a value"))
}
