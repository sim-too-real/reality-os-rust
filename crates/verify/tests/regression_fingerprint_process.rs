use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn independent_cli_processes_emit_the_same_semantic_fingerprint() {
    let workspace = workspace_root();
    let recording = workspace.join("examples/shadow-hold/sim-21006/trace.mcap");
    assert!(recording.is_file(), "bundled bounded MCAP fixture exists");

    let unique = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system time follows Unix epoch")
        .as_nanos();
    let temp_root = std::env::temp_dir().join(format!(
        "realityos-regression-fingerprint-{}-{unique}",
        std::process::id()
    ));
    fs::create_dir_all(&temp_root).expect("temporary report root is created");
    let config_path = temp_root.join("config.json");
    fs::write(
        &config_path,
        serde_json::to_vec(&json!({
            "schema": "realityos.regression_config/v1",
            "robot_id": "bounded-synthetic-fixture"
        }))
        .expect("minimal config serializes"),
    )
    .expect("minimal config is written");

    let executable = env!("CARGO_BIN_EXE_realityos-shadow");
    let reports = ["process-a", "process-b"].map(|label| {
        let output_dir = temp_root.join(label);
        let output = Command::new(executable)
            .args(["check", recording.to_str().expect("fixture path is UTF-8")])
            .arg("--config")
            .arg(&config_path)
            .arg("--out")
            .arg(&output_dir)
            .output()
            .expect("independent CLI process starts");
        assert!(
            output.status.success(),
            "bounded smoke check returns successfully: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let bytes = fs::read(output_dir.join("REGRESSION_REPORT.json"))
            .expect("CLI writes a regression report");
        serde_json::from_slice::<Value>(&bytes).expect("CLI report parses")
    });

    let [first, second] = &reports;
    assert_eq!(first["schema"], "realityos.regression_report/v2");
    assert_eq!(first["exit_class"], "checks_incomplete");
    assert_eq!(first["inspection"]["channels"].as_array().unwrap().len(), 6);
    assert_eq!(first["recording_sha256"], second["recording_sha256"]);
    assert_eq!(first["evidence_sha256"], second["evidence_sha256"]);

    let _ = fs::remove_dir_all(temp_root);
}
