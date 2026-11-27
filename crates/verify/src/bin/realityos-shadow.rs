//! Offline recorded-grasp shadow check. Not a safety controller and not a hardware authority.

use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;
use std::time::Instant;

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
        "check" => cmd_check(&args),
        "pack-frozen" => cmd_pack_frozen(&args),
        "pack-synthetic" => cmd_pack_synthetic(&args),
        "bench" => cmd_bench(&args),
        _ => {
            usage();
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("realityos-shadow: {error}");
            ExitCode::from(1)
        }
    }
}

fn usage() {
    eprintln!(
        "\
usage:
  realityos-shadow check --mcap FILE --requirements FILE --out DIR
  realityos-shadow pack-frozen --root DIR --trial ID --out DIR
  realityos-shadow pack-synthetic --kind vertical_hold|horizontal_pinch --out DIR
  realityos-shadow bench --mcap FILE --requirements FILE --iterations N"
    );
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
