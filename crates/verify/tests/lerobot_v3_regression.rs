use std::fs::{self, File};
use std::path::PathBuf;
use std::process::Command;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ArrowWriter;
use serde_json::Value;

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn v3_check_reads_episode_rows_from_a_shared_parquet_shard_without_video() {
    let workspace = workspace_root();
    let fixture = workspace.join("crates/verify/tests/fixtures/lerobot_v3_tiny");
    let unique = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system time follows Unix epoch")
        .as_nanos();
    let temp_root = std::env::temp_dir().join(format!(
        "realityos-lerobot-v3-{}-{unique}",
        std::process::id()
    ));
    let dataset = temp_root.join("dataset");
    fs::create_dir_all(&dataset).expect("temporary dataset root is created");
    copy_tree(&fixture, &dataset);
    let info_path = dataset.join("meta/info.json");
    let mut info: Value = serde_json::from_slice(&fs::read(&info_path).unwrap()).unwrap();
    info["features"]["timestamp"]["names"] = Value::Null;
    info["features"]["observation.state"]["info"] = serde_json::json!({"unit": "rad"});
    info["features"]["observation.state"]["names"] = serde_json::json!({
        "motors": ["joint_1", "joint_2"]
    });
    info["features"]["observation.images.front"] = serde_json::json!({
        "dtype": "video",
        "shape": [480, 640, 3],
        "names": null
    });
    info["features"]["next.success"] = serde_json::json!({
        "dtype": "bool",
        "shape": [],
        "names": null
    });
    fs::write(&info_path, serde_json::to_vec_pretty(&info).unwrap()).unwrap();
    let video_path = dataset.join("videos/observation.images.front/chunk-000/file-000.mp4");
    fs::create_dir_all(video_path.parent().unwrap()).unwrap();
    fs::write(&video_path, b"video payload is deliberately not decoded").unwrap();

    let config = temp_root.join("requirements.json");
    fs::write(
        &config,
        br#"{
          "schema": "realityos.lerobot_check_config/v1",
          "required_features": ["observation.state", "action"],
          "outcome_label_features": ["next.success"],
          "timestamp_feature": "timestamp",
          "timestamp_semantics": "episode_relative_seconds",
          "feature_units": {"observation.state": "rad", "action": "rad"},
          "limits": [
            {"feature": "observation.state", "component_index": 0, "min": -2.0, "max": 2.0, "unit": "rad", "requirement_id": "joint-1-position"}
          ]
        }"#,
    )
    .expect("requirements are written");

    let output_dir = temp_root.join("out");
    let output = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&config)
        .arg("--strict")
        .arg("--out")
        .arg(&output_dir)
        .output()
        .expect("CLI starts");
    assert!(
        output.status.success(),
        "bounded LeRobot check succeeds: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let report: Value = serde_json::from_slice(
        &fs::read(output_dir.join("LEROBOT_REPORT.json")).expect("LeRobot report is written"),
    )
    .expect("LeRobot report is JSON");
    let second_output_dir = temp_root.join("out-second-process");
    let second = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&config)
        .arg("--strict")
        .arg("--out")
        .arg(&second_output_dir)
        .output()
        .expect("independent CLI process starts");
    assert!(second.status.success(), "second check returns successfully");
    let second_report: Value =
        serde_json::from_slice(&fs::read(second_output_dir.join("LEROBOT_REPORT.json")).unwrap())
            .unwrap();
    assert_eq!(report["dataset_version"], "v3.0");
    assert_eq!(report["episode_count"], 2);
    assert_eq!(report["episodes"][0]["episode_index"], 0);
    assert_eq!(report["episodes"][1]["episode_index"], 1);
    assert_eq!(report["episodes"][0]["row_count"], 3);
    assert_eq!(report["episodes"][1]["row_count"], 2);
    assert_eq!(
        report["episodes"][0]["outcome_labels"][0]["feature"],
        "next.success"
    );
    assert_eq!(
        report["episodes"][0]["outcome_labels"][0]["value_counts"]["true"],
        2
    );
    assert_eq!(
        report["episodes"][0]["outcome_labels"][0]["value_counts"]["false"],
        1
    );
    assert_eq!(
        report["episodes"][1]["outcome_labels"][0]["value_counts"]["false"],
        2
    );
    assert_eq!(report["camera_alignment"], "not_claimed");
    assert_eq!(report["source_identity"]["video_files_read"], 0);
    assert_eq!(
        report["source_identity"]["video_files_present"],
        Value::Null
    );
    assert!(report["unsupported_modalities"]
        .as_array()
        .unwrap()
        .iter()
        .any(|item| { item["feature"] == "observation.images.front" && item["dtype"] == "video" }));
    assert_eq!(
        report["feature_definitions"]["timestamp"]["names"],
        Value::Null
    );
    assert_eq!(
        report["feature_definitions"]["observation.state"]["names"]["motors"],
        serde_json::json!(["joint_1", "joint_2"])
    );
    let state_signal = report["episodes"][0]["signals"]
        .as_array()
        .unwrap()
        .iter()
        .find(|signal| signal["feature"] == "observation.state")
        .unwrap();
    assert_eq!(state_signal["unit_source"], "dataset_and_requirement");
    assert!(report["checks"]
        .as_array()
        .unwrap()
        .iter()
        .all(|check| check["status"] != "inconclusive"));
    assert!(report["episodes"]
        .as_array()
        .unwrap()
        .iter()
        .all(|episode| {
            episode["checks"]
                .as_array()
                .unwrap()
                .iter()
                .all(|check| check["status"] != "inconclusive")
        }));
    assert!(report["semantic_fingerprint"].as_str().unwrap().len() == 64);
    assert_eq!(
        report["semantic_fingerprint"],
        second_report["semantic_fingerprint"]
    );
    assert_eq!(report["evidence_sha256"], second_report["evidence_sha256"]);

    let changed_fixture = workspace.join("crates/verify/tests/fixtures/lerobot_v3_tiny_changed");
    let changed_dataset = temp_root.join("changed-dataset");
    fs::create_dir_all(&changed_dataset).unwrap();
    copy_tree(&fixture, &changed_dataset);
    copy_tree(&changed_fixture, &changed_dataset);
    let changed_output_dir = temp_root.join("changed-out");
    let changed = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", changed_dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&config)
        .arg("--baseline")
        .arg(output_dir.join("LEROBOT_REPORT.json"))
        .arg("--out")
        .arg(&changed_output_dir)
        .output()
        .expect("baseline comparison CLI starts");
    assert_eq!(
        changed.status.code(),
        Some(3),
        "changed numeric trace requests CI review"
    );
    let changed_report: Value =
        serde_json::from_slice(&fs::read(changed_output_dir.join("LEROBOT_REPORT.json")).unwrap())
            .unwrap();
    assert_eq!(changed_report["baseline_comparison"]["status"], "changed");
    assert_eq!(
        changed_report["baseline_comparison"]["changed_episode_indices"],
        serde_json::json!([0])
    );

    let mut missing_unit_config: Value =
        serde_json::from_slice(&fs::read(&config).unwrap()).unwrap();
    missing_unit_config["feature_units"]
        .as_object_mut()
        .unwrap()
        .remove("observation.state");
    let missing_unit_path = temp_root.join("missing-unit.json");
    fs::write(
        &missing_unit_path,
        serde_json::to_vec(&missing_unit_config).unwrap(),
    )
    .unwrap();
    let unqualified_dataset = temp_root.join("unqualified-dataset");
    fs::create_dir_all(&unqualified_dataset).unwrap();
    copy_tree(&fixture, &unqualified_dataset);
    let missing_unit_out = temp_root.join("missing-unit-out");
    let missing_unit = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", unqualified_dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&missing_unit_path)
        .arg("--strict")
        .arg("--out")
        .arg(&missing_unit_out)
        .output()
        .unwrap();
    assert_eq!(
        missing_unit.status.code(),
        Some(5),
        "unqualified limit units withhold strict completion"
    );
    let missing_unit_report: Value =
        serde_json::from_slice(&fs::read(missing_unit_out.join("LEROBOT_REPORT.json")).unwrap())
            .unwrap();
    assert!(missing_unit_report["episodes"]
        .as_array()
        .unwrap()
        .iter()
        .any(|episode| {
            episode["checks"].as_array().unwrap().iter().any(|check| {
                check["name"] == "configured_limit:observation.state:0"
                    && check["status"] == "inconclusive"
            })
        }));

    let mut violation_config: Value = serde_json::from_slice(&fs::read(&config).unwrap()).unwrap();
    violation_config["limits"][0]["max"] = serde_json::json!(0.5);
    let violation_path = temp_root.join("violation.json");
    fs::write(
        &violation_path,
        serde_json::to_vec(&violation_config).unwrap(),
    )
    .unwrap();
    let violation_out = temp_root.join("violation-out");
    let violation = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&violation_path)
        .arg("--strict")
        .arg("--out")
        .arg(&violation_out)
        .output()
        .unwrap();
    assert_eq!(
        violation.status.code(),
        Some(3),
        "configured joint limit violation requests CI rejection"
    );
    assert!(report["episodes"]
        .as_array()
        .unwrap()
        .iter()
        .all(|episode| {
            episode["checks"]
                .as_array()
                .unwrap()
                .iter()
                .any(|check| check["name"] == "timestamp_order" && check["status"] == "pass")
        }));

    let _ = fs::remove_dir_all(temp_root);
}

fn copy_tree(from: &std::path::Path, to: &std::path::Path) {
    for entry in fs::read_dir(from).expect("fixture directory exists") {
        let entry = entry.expect("fixture entry is readable");
        let source = entry.path();
        let destination = to.join(entry.file_name());
        if source.is_dir() {
            fs::create_dir_all(&destination).expect("fixture subdirectory is copied");
            copy_tree(&source, &destination);
        } else {
            fs::copy(source, destination).expect("fixture file is copied");
        }
    }
}

#[test]
fn missing_data_columns_are_reported_once_per_dataset_shard() {
    let fixture = workspace_root().join("crates/verify/tests/fixtures/lerobot_v3_tiny");
    let unique = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system time follows Unix epoch")
        .as_nanos();
    let temp_root = std::env::temp_dir().join(format!(
        "realityos-lerobot-missing-column-{}-{unique}",
        std::process::id()
    ));
    let dataset = temp_root.join("dataset");
    fs::create_dir_all(&dataset).expect("temporary dataset root is created");
    copy_tree(&fixture, &dataset);
    let numeric_shard = dataset.join("data/chunk-000/file-000.parquet");
    remove_parquet_column(&numeric_shard, "action");
    remove_parquet_column(&numeric_shard, "timestamp");
    remove_parquet_column(&numeric_shard, "next.success");
    let info_path = dataset.join("meta/info.json");
    let mut info: Value = serde_json::from_slice(&fs::read(&info_path).unwrap()).unwrap();
    info["features"]
        .as_object_mut()
        .unwrap()
        .remove("observation.state");
    fs::write(&info_path, serde_json::to_vec_pretty(&info).unwrap()).unwrap();

    let config = temp_root.join("requirements.json");
    fs::write(
        &config,
        br#"{
          "schema": "realityos.lerobot_check_config/v1",
          "required_features": ["action"],
          "outcome_label_features": ["next.success"],
          "timestamp_semantics": "episode_relative_seconds",
          "feature_units": {"observation.state": "px"},
          "limits": [
            {"feature": "observation.state", "component_index": 0, "min": 0.0, "unit": "px", "requirement_id": "state-min"}
          ]
        }"#,
    )
    .expect("minimal requirement is written");
    let output_dir = temp_root.join("out");
    let output = Command::new(env!("CARGO_BIN_EXE_realityos-shadow"))
        .args(["check-lerobot", dataset.to_str().unwrap()])
        .arg("--config")
        .arg(&config)
        .arg("--strict")
        .arg("--out")
        .arg(&output_dir)
        .output()
        .expect("LeRobot CLI starts");
    assert_eq!(
        output.status.code(),
        Some(3),
        "a required feature absent from a numeric shard is a regression violation"
    );
    let report: Value = serde_json::from_slice(
        &fs::read(output_dir.join("LEROBOT_REPORT.json")).expect("report is written"),
    )
    .expect("report is JSON");
    let checks = report["checks"].as_array().expect("dataset checks exist");
    let required = checks
        .iter()
        .find(|check| check["name"] == "required_feature:action")
        .expect("required action check is present");
    assert_eq!(required["status"], "fail");
    assert_eq!(required["affected"], 1);
    assert!(required["detail"]
        .as_str()
        .unwrap()
        .contains("data/chunk-000/file-000.parquet"));
    let timestamp = checks
        .iter()
        .find(|check| check["name"] == "configured_numeric_feature:timestamp")
        .expect("missing configured timestamp is present in dataset checks");
    assert_eq!(timestamp["status"], "fail");
    assert_eq!(timestamp["affected"], 1);
    let outcome = checks
        .iter()
        .find(|check| check["name"] == "outcome_label_feature:next.success")
        .expect("missing configured outcome label is present in dataset checks");
    assert_eq!(outcome["status"], "fail");
    assert_eq!(outcome["affected"], 1);
    let state = checks
        .iter()
        .find(|check| check["name"] == "configured_numeric_feature:observation.state")
        .expect("configured signal missing from metadata is present in dataset checks");
    assert_eq!(state["status"], "fail");
    assert_eq!(state["affected"], 1);
    assert!(report["episodes"]
        .as_array()
        .unwrap()
        .iter()
        .all(|episode| {
            episode["checks"].as_array().unwrap().iter().all(|check| {
                check["name"] != "numeric_validity:action"
                    && check["name"] != "timestamp_order"
                    && check["name"] != "outcome_label_integrity:next.success"
            })
        }));
    assert!(report["episodes"]
        .as_array()
        .unwrap()
        .iter()
        .all(|episode| episode["outcome_labels"].as_array().unwrap().is_empty()));
    let _ = fs::remove_dir_all(temp_root);
}

fn remove_parquet_column(path: &std::path::Path, column_name: &str) {
    let builder = ParquetRecordBatchReaderBuilder::try_new(File::open(path).unwrap()).unwrap();
    let input_schema = builder.schema().clone();
    let column_index = input_schema.index_of(column_name).unwrap();
    let retained_columns = (0..input_schema.fields().len())
        .filter(|index| *index != column_index)
        .collect::<Vec<_>>();
    let output_schema = Arc::new(arrow_schema::Schema::new(
        retained_columns
            .iter()
            .map(|index| input_schema.field(*index).clone())
            .collect::<Vec<_>>(),
    ));
    let mut reader = builder.build().unwrap();
    let output_path = path.with_extension("parquet.tmp");
    let mut writer =
        ArrowWriter::try_new(File::create(&output_path).unwrap(), output_schema, None).unwrap();
    while let Some(batch) = reader.next() {
        writer
            .write(&batch.unwrap().project(&retained_columns).unwrap())
            .unwrap();
    }
    writer.close().unwrap();
    fs::remove_file(path).unwrap();
    fs::rename(output_path, path).unwrap();
}
