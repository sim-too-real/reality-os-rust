use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};
use sha2::{Digest, Sha256};

fn context_path(value: &Value) -> PathBuf {
    context_path_raw(&serde_json::to_vec(value).unwrap())
}

fn context_path_raw(bytes: &[u8]) -> PathBuf {
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let path = std::env::temp_dir().join(format!("ros-industrial-context-{nonce}.json"));
    fs::write(&path, bytes).unwrap();
    path
}

fn valid_context() -> Value {
    json!({
        "schema": "satell.industrial-claim-context.v1",
        "context_mode": "context_only",
        "source_system": "satell",
        "project_id": "nlc-tps-ii-second-expansion",
        "claims": [{
            "candidate_id": "87cbc6455e93cb5a14a492b12ba680b1ae9a19f0e4ec0ba847c17197cd575e38",
            "project_resolution_status": "exact_local_alias",
            "verification_state": "unreviewed_candidate",
            "predicate_candidate": "power_capacity",
            "physical_dimension": "power",
            "quantity": 1000.0,
            "unit": "MW",
            "scope_candidate": "additional",
            "status_candidate": "proposed",
            "publication_time": "2025-07-16",
            "source": {
                "source_id": "nlc-tps-ii-ec-amendment-eac-minutes-2025",
                "source_url": "https://parivesh.nic.in/utildoc/132212386_1752674368616.pdf",
                "source_sha256": "bd309fe5ccebf6b605cdb6b8aaea56760953069ad1bc2a9cfbd12535a75eb6be",
                "rights": "Public access; commercial redistribution rights not established",
                "format": "pdf",
                "page_number": 2,
                "text_start_byte": 2455,
                "text_end_byte": 2463,
                "excerpt": "NLCIL has proposed for amendment in environmental clearance for Thermal Power Station II Second Expansion Project (2x500 MW Sub-Critical Lignite Based) vide proposal no. IA/TN/THE/505638/2024."
            }
        }]
    })
}

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_ros-governor"))
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn decide_accepts_unreviewed_context_as_not_evidence_without_dispatch() {
    let path = context_path(&valid_context());
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(output.status.success(), "{stderr}");
    assert!(
        stdout.contains("industrial_context_role: context-only"),
        "{stdout}"
    );
    assert!(stdout.contains("evidence_tier: NOT_EVIDENCE"), "{stdout}");
    assert!(
        stdout.contains("context_used_for_physical_decision: false"),
        "{stdout}"
    );
    assert!(stdout.contains("physical_dispatch: false"), "{stdout}");

    let _ = fs::remove_file(path);
}

#[test]
fn industrial_context_cannot_be_combined_with_action() {
    let path = context_path(&valid_context());
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
        "--action",
        "1.0",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("context-only"));

    let _ = fs::remove_file(path);
}

#[test]
fn industrial_context_cannot_be_combined_with_free_text_source() {
    let path = context_path(&valid_context());
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
        "--source",
        "operator text",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("replaces the free-text --source"));
    let _ = fs::remove_file(path);
}

#[test]
fn industrial_context_cannot_be_used_with_non_hold_verb() {
    let path = context_path(&valid_context());
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "move",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("hold"));

    let _ = fs::remove_file(path);
}

#[test]
fn reviewed_or_admitted_claims_are_rejected_by_context_adapter() {
    let mut context = valid_context();
    context["claims"][0]["verification_state"] = json!("reviewed");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("unreviewed_candidate"));

    let _ = fs::remove_file(path);
}

#[test]
fn invalid_source_hash_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"]["source_sha256"] = json!("not-a-hash");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("source_sha256"));

    let _ = fs::remove_file(path);
}

#[test]
fn duplicate_candidate_ids_are_rejected() {
    let mut context = valid_context();
    let duplicate = context["claims"][0].clone();
    context["claims"].as_array_mut().unwrap().push(duplicate);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("duplicate candidate_id"));

    let _ = fs::remove_file(path);
}

#[test]
fn reversed_source_locator_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"]["text_start_byte"] = json!(12);
    context["claims"][0]["source"]["text_end_byte"] = json!(11);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("byte range is reversed"));

    let _ = fs::remove_file(path);
}

#[test]
fn project_id_with_newline_is_rejected_before_receipt_output() {
    let mut context = valid_context();
    context["project_id"] = json!("nlc-tps-ii\nclaim_admitted: true");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("project_id"));
    let _ = fs::remove_file(path);
}

#[test]
fn project_id_with_trailing_newline_is_rejected() {
    let mut context = valid_context();
    context["project_id"] = json!("nlc-tps-ii-second-expansion\n");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("project_id"));
    let _ = fs::remove_file(path);
}

#[test]
fn missing_nullable_publication_time_key_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]
        .as_object_mut()
        .unwrap()
        .remove("publication_time");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("publication_time"));
    let _ = fs::remove_file(path);
}

#[test]
fn missing_nullable_html_page_number_key_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"]["format"] = json!("html");
    context["claims"][0]["source"]
        .as_object_mut()
        .unwrap()
        .remove("page_number");
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("page_number"));
    let _ = fs::remove_file(path);
}

#[test]
fn zero_html_page_number_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"]["format"] = json!("html");
    context["claims"][0]["source"]["page_number"] = json!(0);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("page_number"));
    let _ = fs::remove_file(path);
}

#[test]
fn case_variant_duplicate_candidate_ids_are_rejected() {
    let mut context = valid_context();
    let mut duplicate = context["claims"][0].clone();
    duplicate["candidate_id"] = json!(duplicate["candidate_id"]
        .as_str()
        .unwrap()
        .to_ascii_uppercase());
    context["claims"].as_array_mut().unwrap().push(duplicate);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("duplicate candidate_id"));
    let _ = fs::remove_file(path);
}

#[test]
fn positional_top_level_array_is_rejected() {
    let context = valid_context();
    let source = context["claims"][0]["source"].clone();
    let claim = json!([
        "87cbc6455e93cb5a14a492b12ba680b1ae9a19f0e4ec0ba847c17197cd575e38",
        "exact_local_alias",
        "unreviewed_candidate",
        "power_capacity",
        "power",
        1000.0,
        "MW",
        "additional",
        "proposed",
        "2025-07-16",
        source
    ]);
    let positional = json!([
        "satell.industrial-claim-context.v1",
        "context_only",
        "satell",
        "nlc-tps-ii-second-expansion",
        [claim]
    ]);
    let path = context_path(&positional);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    let _ = fs::remove_file(path);
}

#[test]
fn positional_claim_array_is_rejected() {
    let mut context = valid_context();
    let source = context["claims"][0]["source"].clone();
    context["claims"][0] = json!([
        "87cbc6455e93cb5a14a492b12ba680b1ae9a19f0e4ec0ba847c17197cd575e38",
        "exact_local_alias",
        "unreviewed_candidate",
        "power_capacity",
        "power",
        1000.0,
        "MW",
        "additional",
        "proposed",
        "2025-07-16",
        source
    ]);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    let _ = fs::remove_file(path);
}

#[test]
fn positional_source_array_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"] = json!([
        "nlc-tps-ii-ec-amendment-eac-minutes-2025",
        "https://parivesh.nic.in/utildoc/132212386_1752674368616.pdf",
        "bd309fe5ccebf6b605cdb6b8aaea56760953069ad1bc2a9cfbd12535a75eb6be",
        "Public access; commercial redistribution rights not established",
        "pdf",
        2,
        2455,
        2463,
        "NLCIL has proposed a 2x500 MW amendment."
    ]);
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    let _ = fs::remove_file(path);
}

#[test]
fn invalid_arguments_are_rejected_before_opening_context_file() {
    let path = context_path(&valid_context());
    fs::remove_file(&path).unwrap();
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
        "--action",
        "1.0",
    ]);
    let stderr = String::from_utf8_lossy(&output.stderr);

    assert!(!output.status.success());
    assert!(stderr.contains("context-only"), "{stderr}");
    assert!(!stderr.contains("read industrial context"), "{stderr}");
}

#[test]
fn duplicate_json_object_keys_remain_rejected() {
    let serialized = serde_json::to_string(&valid_context()).unwrap();
    let duplicate = serialized.replacen(
        "\"project_id\":\"nlc-tps-ii-second-expansion\"",
        "\"project_id\":\"nlc-tps-ii-second-expansion\",\"project_id\":\"nlc-tps-ii-second-expansion\"",
        1,
    );
    let path = context_path_raw(duplicate.as_bytes());
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("duplicate field"));
    let _ = fs::remove_file(path);
}

#[test]
fn context_digest_covers_exact_input_whitespace() {
    let mut raw = serde_json::to_vec(&valid_context()).unwrap();
    raw.extend_from_slice(b"\n \t");
    let expected = hex::encode(Sha256::digest(&raw));
    let path = context_path_raw(&raw);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        String::from_utf8_lossy(&output.stdout)
            .contains(&format!("industrial_context_sha256: {expected}")),
        "{}",
        String::from_utf8_lossy(&output.stdout)
    );
    let _ = fs::remove_file(path);
}

#[test]
fn context_does_not_change_generic_hold_decision_fields() {
    let plain = run(&["decide", "--verb", "hold"]);
    let path = context_path(&valid_context());
    let contextual = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);
    let fields = |output: &Output| {
        String::from_utf8_lossy(&output.stdout)
            .lines()
            .filter(|line| {
                line.starts_with("status:")
                    || line.starts_with("allowed:")
                    || line.starts_with("reason:")
                    || line.starts_with("command:")
                    || line.starts_with("metal:")
            })
            .map(str::to_owned)
            .collect::<Vec<_>>()
            .join("\n")
    };

    assert!(plain.status.success());
    assert!(contextual.status.success());
    assert_eq!(fields(&plain), fields(&contextual));
    let _ = fs::remove_file(path);
}

#[test]
fn oversized_context_is_rejected() {
    let mut context = valid_context();
    context["claims"][0]["source"]["excerpt"] = json!("x".repeat(270 * 1024));
    let path = context_path(&context);
    let output = run(&[
        "decide",
        "--industrial-context",
        path.to_str().unwrap(),
        "--verb",
        "hold",
    ]);

    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("exceeds 262144 bytes"));
    let _ = fs::remove_file(path);
}
