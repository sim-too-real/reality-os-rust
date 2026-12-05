//! Offline recorded-grasp shadow check. Not a safety controller and not a hardware authority.

use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;
use std::time::Instant;

use realityos_ros2::cdr::{encode_wrench_stamped, WrenchStamped};
use realityos_ros2::cdr_msgs::{encode_joint_state, Header, JointStateMsg};
use realityos_ros2::native::{
    read_bytes, read_path, write_bag, BagCompression, OutgoingMessage, COMPRESSED_IMAGE_SCHEMA,
    JOINT_STATE_SCHEMA,
};
use realityos_verify::lerobot_v3::{
    attach_baseline as attach_lerobot_baseline, check_path as check_lerobot_path,
    exit_status as lerobot_exit_status, load_config as load_lerobot_config,
    render_markdown as render_lerobot,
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
        "version" => {
            println!("realityos-shadow {}", env!("CARGO_PKG_VERSION"));
            Ok(0)
        }
        "batch" => cmd_batch(&args),
        "check-lerobot" => cmd_check_lerobot(&args),
        "export-change-evidence" => cmd_export_change_evidence(&args),
        "adapt-state-rows" => cmd_adapt_state_rows(&args).map(|()| 0),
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
  realityos-shadow version
  realityos-shadow batch DATASET --config FILE [--out DIR] [--strict]
  realityos-shadow check-lerobot DATASET --config FILE [--baseline REPORT.json] [--out DIR] [--strict]
  realityos-shadow export-change-evidence MANIFEST.json [--out DIR]
  realityos-shadow adapt-state-rows ROWS.json --out FILE.mcap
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

fn cmd_check_lerobot(args: &[String]) -> Result<u8, String> {
    let dataset = positional(args, 0, "DATASET")?;
    let config_path = flag(args, "--config")?;
    let config = load_lerobot_config(Path::new(&config_path))?;
    let mut report = check_lerobot_path(Path::new(&dataset), &config)?;
    if let Some(baseline) = optional(args, "--baseline") {
        attach_lerobot_baseline(&mut report, Path::new(&baseline))?;
    }
    let strict = args.iter().any(|arg| arg == "--strict");
    let code = lerobot_exit_status(&report, strict);
    let markdown = render_lerobot(&report);
    write_product(
        optional(args, "--out").as_deref(),
        "LEROBOT_REPORT.json",
        "LEROBOT_REPORT.md",
        &report,
        &markdown,
    )?;
    println!(
        "exit_code={code} dataset_version={} episodes={} selected={} semantic_fingerprint={} wall_ms={}",
        report.dataset_version,
        report.episode_count,
        report.episodes.len(),
        report.semantic_fingerprint,
        report.timing.wall_time_ms
    );
    Ok(code)
}

fn cmd_export_change_evidence(args: &[String]) -> Result<u8, String> {
    let manifest = positional(args, 0, "MANIFEST.json")?;
    let export = realityos_verify::change_evidence::build_change_evidence(Path::new(&manifest))?;
    let markdown = realityos_verify::change_evidence::render_markdown(&export);
    write_product(
        optional(args, "--out").as_deref(),
        "CHANGE_EVIDENCE.json",
        "CHANGE_EVIDENCE.md",
        &export,
        &markdown,
    )?;
    println!(
        "change_evidence_exported limit_status={} missing_evidence={} signature_status={}",
        export.limit_comparison.status,
        export.missing_evidence.len(),
        export.signature_status
    );
    Ok(0)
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

fn cmd_batch(args: &[String]) -> Result<u8, String> {
    let dataset = positional(args, 0, "DATASET")?;
    let config_path = flag(args, "--config")?;
    let strict = args.iter().any(|arg| arg == "--strict");
    let out = optional(args, "--out");
    let dir = Path::new(&dataset);
    if !dir.is_dir() {
        return Err(format!("{dataset} is not a directory of recordings"));
    }
    let mut recordings = Vec::new();
    for entry in fs::read_dir(dir).map_err(|err| err.to_string())? {
        let entry = entry.map_err(|err| err.to_string())?;
        let path = entry.path();
        if path
            .extension()
            .and_then(|ext| ext.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case("mcap"))
        {
            recordings.push(path);
        }
    }
    recordings.sort();
    if recordings.is_empty() {
        return Err(format!("no .mcap files in {dataset}"));
    }
    let exe =
        std::env::current_exe().map_err(|err| format!("cannot find this executable: {err}"))?;
    let started = Instant::now();
    let mut rows = Vec::new();
    let mut exit_code = 0u8;
    for recording in &recordings {
        let name = recording
            .file_stem()
            .and_then(|stem| stem.to_str())
            .unwrap_or("recording");
        let child_dir = out.as_ref().map(|dir| Path::new(dir).join(name));
        let mut command = std::process::Command::new(&exe);
        command
            .arg("check")
            .arg(recording)
            .arg("--config")
            .arg(&config_path);
        if strict {
            command.arg("--strict");
        }
        if let Some(dir) = &child_dir {
            command.arg("--out").arg(dir);
        }
        let child = command
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .map_err(|err| format!("cannot check {}: {err}", recording.display()))?;
        let pid = child.id();
        let (stop_tx, stop_rx) = std::sync::mpsc::channel();
        let sampler = std::thread::spawn(move || {
            let mut peak_working = None;
            let mut peak_private = None;
            let mut memory_samples = 0u32;
            let mut memory_error = None;
            loop {
                if stop_rx.try_recv().is_ok() {
                    break;
                }
                match sample_process_memory(pid) {
                    Ok((working, private)) => {
                        memory_samples += 1;
                        peak_working = Some(peak_working.unwrap_or(0).max(working));
                        peak_private = Some(peak_private.unwrap_or(0).max(private));
                    }
                    Err(err) => memory_error = Some(err),
                }
                if stop_rx
                    .recv_timeout(std::time::Duration::from_millis(50))
                    .is_ok()
                {
                    break;
                }
            }
            (peak_working, peak_private, memory_samples, memory_error)
        });
        let output = child
            .wait_with_output()
            .map_err(|err| format!("cannot collect {name}: {err}"))?;
        let _ = stop_tx.send(());
        let (peak_working, peak_private, memory_samples, memory_error) = sampler
            .join()
            .map_err(|_| format!("memory sampler failed for {name}"))?;
        let stdout = String::from_utf8_lossy(&output.stdout);
        let stderr = String::from_utf8_lossy(&output.stderr);
        let code = output.status.code().unwrap_or(4);
        let child_code = u8::try_from(code).unwrap_or(4);
        exit_code = worse_exit(exit_code, child_code);
        let file_bytes = fs::metadata(recording).map(|meta| meta.len()).unwrap_or(0);
        let report_path = child_dir
            .as_ref()
            .map(|dir| dir.join("REGRESSION_REPORT.json"));
        let report: Option<serde_json::Value> = report_path.as_ref().and_then(|path| {
            fs::read(path)
                .ok()
                .and_then(|bytes| serde_json::from_slice(&bytes).ok())
        });
        let unsupported = report
            .as_ref()
            .and_then(|value| value.get("inspection"))
            .and_then(|value| value.get("channels"))
            .and_then(|value| value.as_array())
            .map(|channels| {
                channels
                    .iter()
                    .filter(|channel| {
                        channel
                            .get("support")
                            .and_then(|support| support.get("status"))
                            .and_then(|status| status.as_str())
                            != Some("decodable")
                    })
                    .filter_map(|channel| channel.get("topic").and_then(|topic| topic.as_str()))
                    .map(str::to_string)
                    .collect::<Vec<_>>()
            })
            .unwrap_or_default();
        rows.push(serde_json::json!({
            "path": recording.display().to_string(),
            "file_bytes": file_bytes,
            "exit_code": child_code,
            "stdout": stdout.trim(),
            "stderr": stderr.trim(),
            "recording_sha256": report.as_ref().and_then(|value| value.get("recording_sha256")),
            "evidence_sha256": report.as_ref().and_then(|value| value.get("evidence_sha256")),
            "exit_class": report.as_ref().and_then(|value| value.get("exit_class")),
            "messages_decoded": report.as_ref().and_then(|value| value.pointer("/timing/messages_decoded")),
            "bytes_read": report.as_ref().and_then(|value| value.pointer("/timing/bytes_read")),
            "max_read_chunk_uncompressed_bytes": report.as_ref().and_then(|value| value.pointer("/timing/max_read_chunk_uncompressed_bytes")),
            "wall_ms": report.as_ref().and_then(|value| value.pointer("/timing/wall_time_ms")),
            "suitability": report.as_ref().and_then(suitability_of),
            "unsupported_or_skipped_topics": unsupported,
            "peak_working_set_bytes": peak_working,
            "peak_private_bytes": peak_private,
            "memory_samples": memory_samples,
            "memory_error": memory_error,
        }));
    }
    let walls: Vec<u128> = rows
        .iter()
        .filter_map(|row| row.get("wall_ms").and_then(|value| value.as_u64()))
        .map(u128::from)
        .collect();
    let (total_wall, median_wall, max_wall) = timing_summary(&walls);
    let total_bytes: u64 = rows
        .iter()
        .filter_map(|row| row.get("file_bytes").and_then(|value| value.as_u64()))
        .sum();
    let body = serde_json::json!({
        "schema": "realityos.regression_batch/v1",
        "classification": "OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT",
        "config": config_path,
        "strict": strict,
        "recordings": rows,
        "total_file_bytes": total_bytes,
        "recording_count": recordings.len(),
        "total_child_wall_ms": total_wall,
        "median_child_wall_ms": median_wall,
        "max_child_wall_ms": max_wall,
        "parent_elapsed_ms": started.elapsed().as_millis(),
        "exit_code": exit_code,
        "memory_note": "peak_working_set_bytes and peak_private_bytes are samples of the child process during the check. They are not an allocator peak. max_read_chunk_uncompressed_bytes is the largest decompressed chunk selected for reading, not the retained observation memory. These times are this run. They are not a guaranteed episodes-per-minute rate.",
        "reproduction": format!(
            "realityos-shadow batch {dataset} --config {config_path}{}",
            if strict { " --strict" } else { "" }
        ),
    });
    let markdown = render_batch_markdown(&body);
    write_product(
        out.as_deref(),
        "BATCH_SUMMARY.json",
        "BATCH_SUMMARY.md",
        &body,
        &markdown,
    )?;
    println!(
        "exit_code={exit_code} recordings={} median_child_wall_ms={median_wall} max_child_wall_ms={max_wall} total_child_wall_ms={total_wall}",
        recordings.len()
    );
    Ok(exit_code)
}

fn suitability_of(report: &serde_json::Value) -> Option<serde_json::Value> {
    report
        .get("checks")?
        .as_array()?
        .iter()
        .find(|check| check.get("id").and_then(|id| id.as_str()) == Some("dataset_use"))
        .and_then(|check| check.get("observations"))
        .and_then(|observations| observations.as_array())
        .and_then(|observations| {
            observations
                .iter()
                .find(|item| item.get("name").and_then(|name| name.as_str()) == Some("suitability"))
                .and_then(|item| item.get("value").cloned())
        })
}

fn worse_exit(current: u8, next: u8) -> u8 {
    let rank = |code: u8| match code {
        4 => 4,
        3 => 3,
        5 => 2,
        0 => 0,
        _ => 4,
    };
    if rank(next) > rank(current) {
        next
    } else {
        current
    }
}

fn timing_summary(walls: &[u128]) -> (u128, u128, u128) {
    if walls.is_empty() {
        return (0, 0, 0);
    }
    let total = walls.iter().sum();
    let max = walls.iter().copied().max().unwrap_or(0);
    let mut ordered = walls.to_vec();
    ordered.sort_unstable();
    let mid = ordered.len() / 2;
    let median = if ordered.len() % 2 == 1 {
        ordered[mid]
    } else {
        (ordered[mid - 1] + ordered[mid]) / 2
    };
    (total, median, max)
}

fn render_batch_markdown(body: &serde_json::Value) -> String {
    let mut text = format!(
        "# Batch check\n\n**Classification:** `{}`\n\nRecordings: {}. Exit code: `{}`.\n\nChild wall time total {} ms, median {} ms, maximum {} ms. Parent elapsed {} ms. Total file bytes: {}.\n\n{}\n\n",
        body.get("classification").and_then(|value| value.as_str()).unwrap_or(""),
        body.get("recording_count").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("exit_code").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("total_child_wall_ms").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("median_child_wall_ms").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("max_child_wall_ms").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("parent_elapsed_ms").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("total_file_bytes").and_then(|value| value.as_u64()).unwrap_or(0),
        body.get("memory_note").and_then(|value| value.as_str()).unwrap_or(""),
    );
    text.push_str("| File bytes | Exit | Class | Decoded | Wall ms | Working set | Suitability |\n|---|---|---|---|---|---|---|\n");
    if let Some(rows) = body.get("recordings").and_then(|value| value.as_array()) {
        for row in rows {
            let path = row
                .get("path")
                .and_then(|value| value.as_str())
                .unwrap_or("");
            let verdict = row
                .get("suitability")
                .and_then(|value| value.get("verdict"))
                .and_then(|value| value.as_str())
                .unwrap_or("-");
            text.push_str(&format!(
                "| `{}` {} | {} | {} | {} | {} | {} | {} |\n",
                path,
                row.get("file_bytes")
                    .and_then(|value| value.as_u64())
                    .unwrap_or(0),
                row.get("exit_code")
                    .and_then(|value| value.as_u64())
                    .unwrap_or(0),
                row.get("exit_class")
                    .and_then(|value| value.as_str())
                    .unwrap_or("-"),
                row.get("messages_decoded")
                    .and_then(|value| value.as_u64())
                    .unwrap_or(0),
                row.get("wall_ms")
                    .and_then(|value| value.as_u64())
                    .unwrap_or(0),
                row.get("peak_working_set_bytes")
                    .and_then(|value| value.as_u64())
                    .map(|value| value.to_string())
                    .unwrap_or_else(|| "-".into()),
                verdict,
            ));
        }
    }
    text.push_str(&format!(
        "\nReproduction: `{}`\n",
        body.get("reproduction")
            .and_then(|value| value.as_str())
            .unwrap_or("")
    ));
    text
}

fn sample_process_memory(pid: u32) -> Result<(u64, u64), String> {
    let output = std::process::Command::new("powershell")
        .args([
            "-NoProfile",
            "-Command",
            &format!(
                "$p = Get-Process -Id {pid} -ErrorAction Stop; Write-Output $p.WorkingSet64; Write-Output $p.PrivateMemorySize64"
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

fn cmd_adapt_state_rows(args: &[String]) -> Result<(), String> {
    let rows_path = positional(args, 0, "ROWS.json")?;
    let out = flag(args, "--out")?;
    let bytes = fs::read(&rows_path).map_err(|err| format!("cannot read {rows_path}: {err}"))?;
    let value: serde_json::Value =
        serde_json::from_slice(&bytes).map_err(|err| format!("rows json: {err}"))?;
    if value.get("schema").and_then(|item| item.as_str())
        != Some("realityos.resampled_state_rows/v1")
    {
        return Err("rows schema must be realityos.resampled_state_rows/v1".into());
    }
    let names = value
        .get("joint_names")
        .and_then(|item| item.as_array())
        .ok_or("joint_names is required")?;
    let joint_names = names
        .iter()
        .map(|item| {
            item.as_str()
                .map(str::to_string)
                .ok_or_else(|| "joint name must be a string".to_string())
        })
        .collect::<Result<Vec<_>, _>>()?;
    let rows = value
        .get("rows")
        .and_then(|item| item.as_array())
        .ok_or("rows is required")?;
    let frame = "unspecified";
    let mut outgoing = Vec::new();
    for (index, row) in rows.iter().enumerate() {
        let t_ns = row
            .get("t_ns")
            .and_then(|item| item.as_u64())
            .ok_or("row t_ns must be an unsigned integer")?;
        let position = number_array(row, "position", joint_names.len())?;
        let force = number_array(row, "force", 3)?;
        let torque = number_array(row, "torque", 3)?;
        let effort = if row.get("effort").is_some() {
            number_array(row, "effort", joint_names.len())?
        } else {
            Vec::new()
        };
        let sec = (t_ns / 1_000_000_000) as i32;
        let nanosec = (t_ns % 1_000_000_000) as u32;
        let header = Header {
            sec,
            nanosec,
            frame_id: frame.into(),
        };
        let sequence = u32::try_from(index + 1).map_err(|_| "too many rows")?;
        outgoing.push(OutgoingMessage {
            topic: "/joint_states".into(),
            schema_name: "sensor_msgs/msg/JointState".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: JOINT_STATE_SCHEMA.into(),
            log_time_ns: t_ns,
            publish_time_ns: None,
            sequence,
            payload: encode_joint_state(&JointStateMsg {
                header,
                name: joint_names.clone(),
                position,
                velocity: Vec::new(),
                effort,
            })
            .map_err(|err| err.to_string())?,
        });
        outgoing.push(OutgoingMessage {
            topic: "/wrench".into(),
            schema_name: "geometry_msgs/WrenchStamped".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: "std_msgs/msg/Header header\ngeometry_msgs/msg/Wrench wrench\n".into(),
            log_time_ns: t_ns,
            publish_time_ns: None,
            sequence,
            payload: encode_wrench_stamped(&WrenchStamped {
                sec,
                nanosec,
                frame_id: frame.into(),
                force_n: [force[0], force[1], force[2]],
                torque_nm: [torque[0], torque[1], torque[2]],
            })
            .map_err(|err| err.to_string())?,
        });
    }
    let bag = write_bag(&outgoing, BagCompression::Zstd, true, Some(65_536))
        .map_err(|err| err.to_string())?;
    if let Some(parent) = Path::new(&out).parent() {
        fs::create_dir_all(parent).map_err(|err| err.to_string())?;
    }
    fs::write(&out, bag).map_err(|err| err.to_string())?;
    println!(
        "adapted_rows={} messages={} out={out} note=resampled_state_rows_not_original_bag",
        rows.len(),
        outgoing.len()
    );
    Ok(())
}

fn number_array(row: &serde_json::Value, name: &str, len: usize) -> Result<Vec<f64>, String> {
    let values = row
        .get(name)
        .and_then(|item| item.as_array())
        .ok_or_else(|| format!("{name} must be an array"))?;
    if values.len() != len {
        return Err(format!("{name} length is {}, expected {len}", values.len()));
    }
    values
        .iter()
        .map(|item| {
            item.as_f64()
                .filter(|value| value.is_finite())
                .ok_or_else(|| format!("{name} contains a non-finite value"))
        })
        .collect()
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
    let exe =
        std::env::current_exe().map_err(|err| format!("cannot find this executable: {err}"))?;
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
        Ok(serde_json::json!({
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
        }))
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
