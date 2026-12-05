use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};
use sha2::{Digest, Sha256};

struct TestDir(PathBuf);

impl TestDir {
    fn new() -> Self {
        let unique = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("system time follows Unix epoch")
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "realityos-change-evidence-cli-{}-{unique}",
            std::process::id()
        ));
        fs::create_dir_all(&path).expect("temporary root is created");
        Self(path)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn copy_tree(source: &Path, target: &Path) {
    fs::create_dir_all(target).expect("target directory is created");
    for entry in fs::read_dir(source).expect("fixture directory is readable") {
        let entry = entry.expect("fixture entry is readable");
        let source_path = entry.path();
        let target_path = target.join(entry.file_name());
        if source_path.is_dir() {
            copy_tree(&source_path, &target_path);
        } else {
            fs::copy(&source_path, &target_path).expect("fixture file is copied");
        }
    }
}

fn requirements(limit: f64) -> Value {
    json!({
        "schema": "realityos.lerobot_check_config/v1",
        "required_features": ["observation.state", "action"],
        "outcome_label_features": ["next.success"],
        "timestamp_feature": "timestamp",
        "timestamp_semantics": "episode_relative_seconds",
        "feature_units": {"observation.state": "rad", "action": "rad"},
        "limits": [{
            "feature": "observation.state",
            "component_index": 0,
            "min": -2.0,
            "max": limit,
            "unit": "rad",
            "requirement_id": "joint-1-position"
        }]
    })
}

fn generate_report(dataset: &Path, config: &Path, out: &Path) -> PathBuf {
    let output = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", dataset.to_str().unwrap()])
        .arg("--config")
        .arg(config)
        .arg("--out")
        .arg(out)
        .output()
        .expect("LeRobot CLI starts");
    assert!(
        output.status.success(),
        "LeRobot source report is generated: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    out.join("LEROBOT_REPORT.json")
}

#[test]
fn export_packages_real_lerobot_reports_from_an_unrelated_working_directory() {
    let temp = TestDir::new();
    let dataset = temp.path().join("dataset");
    copy_tree(
        &workspace_root().join("crates/verify/tests/fixtures/lerobot_v3_tiny"),
        &dataset,
    );
    let evidence_dir = temp.path().join("evidence");
    let source_out = temp.path().join("source-reports");
    let unrelated = temp.path().join("unrelated-cwd");
    let export_out = temp.path().join("export");
    fs::create_dir_all(&evidence_dir).unwrap();
    fs::create_dir_all(&unrelated).unwrap();

    let previous_config = evidence_dir.join("previous-requirements.json");
    let current_config = evidence_dir.join("current-requirements.json");
    fs::write(
        &previous_config,
        serde_json::to_vec_pretty(&requirements(2.0)).unwrap(),
    )
    .unwrap();
    fs::write(
        &current_config,
        serde_json::to_vec_pretty(&requirements(3.0)).unwrap(),
    )
    .unwrap();
    let previous_source_report =
        generate_report(&dataset, &previous_config, &source_out.join("previous"));
    let current_source_report =
        generate_report(&dataset, &current_config, &source_out.join("current"));
    let previous_report = evidence_dir.join("previous-report.json");
    let current_report = evidence_dir.join("current-report.json");
    fs::copy(previous_source_report, &previous_report).unwrap();
    fs::copy(current_source_report, &current_report).unwrap();

    let side = |version: &str, report: &str, requirements: &str| {
        json!({
            "software_id": "test-controller",
            "software_version": version,
            "machine_configuration_id": "fixture-config-1",
            "requirements_file": requirements,
            "report_file": report
        })
    };
    let manifest = evidence_dir.join("manifest.json");
    fs::write(
        &manifest,
        serde_json::to_vec_pretty(&json!({
            "schema": "realityos.change_evidence_input/v1",
            "machine_id": "controlled-fixture",
            "verification_scope": "LeRobot v3 numeric checks over the tiny fixture; no camera alignment, actuation, or safety-function verification.",
            "previous": side("1.0", "previous-report.json", "previous-requirements.json"),
            "current": side("1.1", "current-report.json", "current-requirements.json")
        }))
        .unwrap(),
    )
    .unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .arg("export-change-evidence")
        .arg(&manifest)
        .arg("--out")
        .arg(&export_out)
        .current_dir(&unrelated)
        .output()
        .expect("evidence export CLI starts");
    assert!(
        output.status.success(),
        "export command succeeds from unrelated cwd: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let export: Value = serde_json::from_slice(
        &fs::read(export_out.join("CHANGE_EVIDENCE.json")).expect("JSON export is written"),
    )
    .unwrap();
    let markdown = fs::read_to_string(export_out.join("CHANGE_EVIDENCE.md"))
        .expect("Markdown export is written");
    let previous_bytes = fs::read(&previous_report).unwrap();
    assert_eq!(
        export["previous"]["report"]["artifact_sha256"],
        hex::encode(Sha256::digest(&previous_bytes))
    );
    assert_eq!(
        export["previous"]["requirements"]["normalized_config_sha256"],
        export["previous"]["report"]["config_sha256"]
    );
    assert_eq!(export["previous"]["software_identity"]["version"], "1.0");
    assert_eq!(export["current"]["software_identity"]["version"], "1.1");
    assert_eq!(export["limit_comparison"]["status"], "CHANGED");
    assert!(export["limit_comparison"]["changed_paths"]
        .as_array()
        .unwrap()
        .iter()
        .any(|path| path == "requirements.limits[0].max"));
    assert_eq!(
        export["regulatory_applicability"]["eu_2023_1230_article_18"],
        "UNASSESSED"
    );
    assert_eq!(export["signature_status"], "NOT_PROVIDED");
    assert!(markdown.contains("LeRobot v3 numeric checks"));
    assert!(markdown.contains("not a conformity assessment"));
}

#[test]
fn malformed_manifest_exits_as_tool_error_without_success_artifacts() {
    let temp = TestDir::new();
    let manifest = temp.path().join("bad-manifest.json");
    let out = temp.path().join("out");
    fs::write(
        &manifest,
        br#"{"schema":"future.schema/v9","verification_scope":"test","previous":{"report_file":"previous.json"},"current":{"report_file":"current.json"}}"#,
    )
    .unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .arg("export-change-evidence")
        .arg(&manifest)
        .arg("--out")
        .arg(&out)
        .output()
        .expect("evidence export CLI starts");
    assert_eq!(output.status.code(), Some(4));
    assert!(String::from_utf8_lossy(&output.stderr).contains("manifest schema"));
    assert!(
        !out.exists(),
        "failed export must not create success artifacts"
    );
}
