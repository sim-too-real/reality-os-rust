use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

use realityos_ros2::cdr_msgs::encode_leading_header;
use realityos_ros2::native::{write_bag, BagCompression, OutgoingMessage, COMPRESSED_IMAGE_SCHEMA};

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

#[test]
fn reconstructed_mcap_bytes_and_semantic_report_fingerprints_have_separate_scopes() {
    let unique = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system time follows Unix epoch")
        .as_nanos();
    let temp_root = std::env::temp_dir().join(format!(
        "realityos-mcap-fingerprint-scope-{}-{unique}",
        std::process::id()
    ));
    fs::create_dir_all(&temp_root).expect("temporary fixture root is created");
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

    let fixture_process = std::env::current_exe().expect("current integration test executable");
    let write_fixture = |name: &str, camera_header_ns: u32| {
        let path = temp_root.join(name);
        let output = Command::new(&fixture_process)
            .args(["--exact", "write_mcap_fixture_process", "--nocapture"])
            .env("REALITYOS_MCAP_FIXTURE_OUTPUT", &path)
            .env(
                "REALITYOS_MCAP_CAMERA_HEADER_NS",
                camera_header_ns.to_string(),
            )
            .output()
            .expect("independent fixture process starts");
        assert!(
            output.status.success(),
            "fixture process succeeds: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        path
    };

    let first_recording = write_fixture("first.mcap", 1_000_000);
    let second_recording = write_fixture("second.mcap", 1_000_000);
    let changed_header_recording = write_fixture("changed-header.mcap", 2_000_000);
    let first_bytes = fs::read(&first_recording).expect("first reconstructed bag exists");
    let second_bytes = fs::read(&second_recording).expect("second reconstructed bag exists");
    assert_eq!(first_bytes.len(), second_bytes.len());
    assert_ne!(
        first_bytes, second_bytes,
        "independent mcap::Writer processes expose summary serialization order"
    );
    let footer_start = first_bytes
        .len()
        .checked_sub(8 + 29)
        .expect("MCAP footer and trailing magic fit in the file");
    assert_eq!(first_bytes[footer_start], 0x02, "MCAP footer opcode");
    assert_eq!(
        u64::from_le_bytes(
            first_bytes[footer_start + 1..footer_start + 9]
                .try_into()
                .expect("MCAP footer length is eight bytes")
        ),
        20,
        "MCAP footer payload length"
    );
    let summary_start = usize::try_from(u64::from_le_bytes(
        first_bytes[footer_start + 9..footer_start + 17]
            .try_into()
            .expect("MCAP summary offset is eight bytes"),
    ))
    .expect("MCAP summary offset fits in memory");
    assert!(summary_start <= footer_start);
    assert_eq!(
        &first_bytes[..summary_start],
        &second_bytes[..summary_start],
        "data section is byte-identical before the summary"
    );
    assert_ne!(
        &first_bytes[summary_start..],
        &second_bytes[summary_start..],
        "summary serialization accounts for the reconstructed byte difference"
    );

    let executable = env!("CARGO_BIN_EXE_realityos-shadow");
    let inspect_report = |recording: &Path, label: &str| {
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
            "bounded MCAP check returns successfully: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let bytes = fs::read(output_dir.join("REGRESSION_REPORT.json"))
            .expect("CLI writes a regression report");
        serde_json::from_slice::<Value>(&bytes).expect("CLI report parses")
    };

    let first = inspect_report(&first_recording, "first-report");
    let second = inspect_report(&second_recording, "second-report");
    let changed_header = inspect_report(&changed_header_recording, "changed-header-report");
    assert_ne!(first["recording_sha256"], second["recording_sha256"]);
    assert_eq!(first["evidence_sha256"], second["evidence_sha256"]);
    assert_eq!(
        first["inspection"]["header_clocks"][0]["median_header_minus_log_ns"],
        1_000_000
    );
    assert_ne!(
        first["evidence_sha256"], changed_header["evidence_sha256"],
        "a changed camera-header observation changes the semantic report fingerprint"
    );
    assert_eq!(
        changed_header["inspection"]["header_clocks"][0]["median_header_minus_log_ns"],
        2_000_000
    );
    let scope = first["fingerprint_scope"]
        .as_array()
        .expect("machine-readable fingerprint scope is present");
    assert!(scope
        .iter()
        .any(|field| field == "inspection.header_clocks"));
    assert!(scope.iter().any(|field| field == "checks"));
    assert!(scope.iter().any(|field| field == "config_sha256"));

    let _ = fs::remove_dir_all(temp_root);
}

#[test]
fn write_mcap_fixture_process() {
    let Ok(output_path) = std::env::var("REALITYOS_MCAP_FIXTURE_OUTPUT") else {
        return;
    };
    let camera_header_ns: u32 = std::env::var("REALITYOS_MCAP_CAMERA_HEADER_NS")
        .expect("camera timestamp is supplied")
        .parse()
        .expect("camera timestamp is an integer");
    let mut messages = Vec::new();
    messages.push(OutgoingMessage {
        topic: "/camera/image/compressed".into(),
        schema_name: "sensor_msgs/msg/CompressedImage".into(),
        schema_encoding: "ros2msg".into(),
        schema_text: COMPRESSED_IMAGE_SCHEMA.into(),
        log_time_ns: 0,
        publish_time_ns: None,
        sequence: 0,
        payload: encode_leading_header(0, camera_header_ns, "camera_frame")
            .expect("camera header encodes"),
    });
    for index in 0..32_u32 {
        messages.push(OutgoingMessage {
            topic: format!("/signals/{index:02}"),
            schema_name: "example/Signal".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: "uint8 value\n".into(),
            log_time_ns: u64::from(index + 1),
            publish_time_ns: None,
            sequence: index,
            payload: vec![index as u8],
        });
    }
    let bytes = write_bag(&messages, BagCompression::None, false, None)
        .expect("bounded multi-channel MCAP writes");
    fs::write(output_path, bytes).expect("fixture bag is written");
}
