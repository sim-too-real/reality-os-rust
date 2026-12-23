//! Bounded offline packaging of existing regression evidence.
//!
//! This module records engineering evidence and gaps. It does not decide
//! regulatory applicability, safety, conformity, authenticity, or physical truth.

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};
use sha2::{Digest, Sha256};

const INPUT_SCHEMA: &str = "realityos.change_evidence_input/v1";
const EXPORT_SCHEMA: &str = "realityos.change_evidence_export/v1";

#[derive(Debug, Deserialize)]
struct InputManifest {
    schema: String,
    #[serde(default)]
    machine_id: Option<String>,
    verification_scope: String,
    previous: InputSide,
    current: InputSide,
}

#[derive(Debug, Deserialize)]
struct InputSide {
    #[serde(default)]
    software_id: Option<String>,
    #[serde(default)]
    software_version: Option<String>,
    #[serde(default)]
    software_artifact: Option<String>,
    #[serde(default)]
    machine_configuration_id: Option<String>,
    #[serde(default)]
    machine_configuration_file: Option<String>,
    #[serde(default)]
    requirements_file: Option<String>,
    report_file: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct ChangeEvidenceExport {
    pub schema: String,
    pub machine_id: Option<String>,
    pub verification_scope: String,
    pub previous: SideEvidence,
    pub current: SideEvidence,
    pub limit_comparison: LimitComparison,
    pub missing_evidence: Vec<String>,
    pub regulatory_applicability: RegulatoryApplicability,
    pub signature_status: String,
    pub limitations: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct SideEvidence {
    pub software_identity: SoftwareIdentityEvidence,
    pub machine_configuration: MachineConfigurationEvidence,
    pub requirements: Option<RequirementEvidence>,
    pub report: ReportEvidence,
}

#[derive(Debug, Clone, Serialize)]
pub struct SoftwareIdentityEvidence {
    pub id: Option<String>,
    pub version: Option<String>,
    pub artifact: Option<ArtifactDigest>,
}

#[derive(Debug, Clone, Serialize)]
pub struct MachineConfigurationEvidence {
    pub id: Option<String>,
    pub artifact: Option<ArtifactDigest>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ArtifactDigest {
    pub file_name: String,
    pub sha256: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct RequirementEvidence {
    pub file_name: String,
    pub artifact_sha256: String,
    pub normalized_config_sha256: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct ReportEvidence {
    pub file_name: String,
    pub artifact_sha256: String,
    pub schema: String,
    pub classification: Option<String>,
    pub source_identity: Option<String>,
    pub config_sha256: String,
    pub evidence_sha256: Option<String>,
    pub semantic_fingerprint: Option<String>,
    pub fingerprints: Option<Value>,
    pub fingerprint_scope: Vec<String>,
    pub checks: Vec<CheckSummary>,
    pub baseline_comparison_status: Option<String>,
    pub exit_class: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CheckSummary {
    pub name: String,
    pub status: Option<String>,
    pub findings_count: Option<usize>,
    pub affected: Option<u64>,
    pub applicability: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct LimitComparison {
    pub status: String,
    pub compared_sources: Vec<String>,
    pub unassessed_sources: Vec<String>,
    pub changed_paths: Vec<String>,
    pub previous: Value,
    pub current: Value,
}

#[derive(Debug, Clone, Serialize)]
pub struct RegulatoryApplicability {
    pub eu_2023_1230_article_18: String,
    pub eu_2023_1230_annex_iii: String,
    pub eu_2023_1230_annex_iv: String,
}

#[derive(Debug)]
struct LoadedSide {
    evidence: SideEvidence,
    limit_snapshot: Value,
}

pub fn build_change_evidence(manifest_path: &Path) -> Result<ChangeEvidenceExport, String> {
    let manifest_bytes =
        fs::read(manifest_path).map_err(|error| format!("cannot read manifest: {error}"))?;
    let manifest: InputManifest = serde_json::from_slice(&manifest_bytes)
        .map_err(|error| format!("manifest JSON: {error}"))?;
    if manifest.schema != INPUT_SCHEMA {
        return Err(format!("manifest schema must be {INPUT_SCHEMA}"));
    }
    if manifest.verification_scope.trim().is_empty() {
        return Err("verification_scope must be explicit and non-empty".into());
    }

    let base = manifest_path
        .parent()
        .filter(|path| !path.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut missing_evidence = Vec::new();
    if manifest
        .machine_id
        .as_deref()
        .map(str::is_empty)
        .unwrap_or(true)
    {
        missing_evidence.push("machine_id is not supplied".into());
    }
    let previous = load_side("previous", &manifest.previous, base, &mut missing_evidence)?;
    let current = load_side("current", &manifest.current, base, &mut missing_evidence)?;

    let (status, compared_sources, unassessed_sources, changed_paths) =
        compare_limit_snapshots(&previous.limit_snapshot, &current.limit_snapshot);

    Ok(ChangeEvidenceExport {
        schema: EXPORT_SCHEMA.into(),
        machine_id: manifest.machine_id,
        verification_scope: manifest.verification_scope,
        previous: previous.evidence,
        current: current.evidence,
        limit_comparison: LimitComparison {
            status,
            compared_sources,
            unassessed_sources,
            changed_paths,
            previous: previous.limit_snapshot,
            current: current.limit_snapshot,
        },
        missing_evidence,
        regulatory_applicability: RegulatoryApplicability {
            eu_2023_1230_article_18: "UNASSESSED".into(),
            eu_2023_1230_annex_iii: "UNASSESSED".into(),
            eu_2023_1230_annex_iv: "UNASSESSED".into(),
        },
        signature_status: "NOT_PROVIDED".into(),
        limitations: vec![
            "SHA-256 values identify bytes presented to the exporter; they do not establish origin, authenticity, physical truth, safety, or conformity.".into(),
            "This unsigned export packages existing reports and does not independently rerun their checks.".into(),
            "Regulatory applicability is unassessed; this export is not a conformity assessment, legal opinion, safety-rated control system, or certification.".into(),
        ],
    })
}

fn load_side(
    label: &str,
    input: &InputSide,
    base: &Path,
    missing_evidence: &mut Vec<String>,
) -> Result<LoadedSide, String> {
    let report_path = resolve_path(base, &input.report_file);
    let report_bytes = fs::read(&report_path).map_err(|error| {
        format!(
            "{label} report '{}' cannot be read: {error}",
            display_name(&input.report_file)
        )
    })?;
    let report: Value = serde_json::from_slice(&report_bytes)
        .map_err(|error| format!("{label} report JSON: {error}"))?;
    let report_object = report
        .as_object()
        .ok_or_else(|| format!("{label} report must be a JSON object"))?;
    let report_schema = required_string(report_object, "schema", "report")?;
    if report_schema != crate::regression::REPORT_SCHEMA
        && report_schema != crate::lerobot_v3::REPORT_SCHEMA
    {
        return Err(format!("unsupported report schema '{report_schema}'"));
    }
    let embedded_config_hash = required_string(report_object, "config_sha256", "report")?;
    let report_evidence_hash = required_string(report_object, "evidence_sha256", "report")?;
    if !is_sha256(embedded_config_hash) || !is_sha256(report_evidence_hash) {
        return Err(format!("{label} report has a malformed SHA-256 field"));
    }
    validate_report_structure(report_object, report_schema)?;
    if string_array(report_object.get("fingerprint_scope")).is_empty() {
        return Err(format!("{label} report is missing fingerprint_scope"));
    }
    if report_schema == crate::lerobot_v3::REPORT_SCHEMA {
        let semantic_fingerprint =
            required_string(report_object, "semantic_fingerprint", "report")?;
        if !is_sha256(semantic_fingerprint) {
            return Err(format!(
                "{label} LeRobot report has a malformed semantic_fingerprint"
            ));
        }
    }
    verify_report_fingerprint(&report, report_schema)?;

    let requirements = match input.requirements_file.as_deref() {
        Some(name) => {
            let path = resolve_path(base, name);
            match fs::read(&path) {
                Ok(bytes) => {
                    let value: Value = serde_json::from_slice(&bytes)
                        .map_err(|error| format!("{label} requirements JSON: {error}"))?;
                    let (normalized_hash, limit_snapshot) =
                        normalize_requirements(report_schema, &value)?;
                    if normalized_hash != embedded_config_hash {
                        return Err(format!("{label} report/config hash mismatch: report has {embedded_config_hash}, requirements normalize to {normalized_hash}"));
                    }
                    Some((
                        RequirementEvidence {
                            file_name: display_name(name),
                            artifact_sha256: sha256_hex(&bytes),
                            normalized_config_sha256: normalized_hash,
                        },
                        limit_snapshot,
                    ))
                }
                Err(_) => {
                    missing_evidence.push(format!(
                        "{label}.requirements_file is missing: {}",
                        display_name(name)
                    ));
                    None
                }
            }
        }
        None => {
            missing_evidence.push(format!("{label}.requirements_file is not supplied"));
            None
        }
    };

    let machine_configuration = match input.machine_configuration_file.as_deref() {
        Some(name) => {
            let path = resolve_path(base, name);
            match fs::read(&path) {
                Ok(bytes) => {
                    let digest = ArtifactDigest {
                        file_name: display_name(name),
                        sha256: sha256_hex(&bytes),
                    };
                    let snapshot = match serde_json::from_slice::<Value>(&bytes) {
                        Ok(value) => {
                            let snapshot = select_machine_limits(&value);
                            if snapshot.is_null() {
                                missing_evidence.push(format!(
                                    "{label}.machine_configuration_file has no recognized limit-bearing fields"
                                ));
                                None
                            } else {
                                Some(snapshot)
                            }
                        }
                        Err(_) => {
                            missing_evidence.push(format!(
                                "{label}.machine_configuration_file is not JSON; its bytes are hashed but limit fields cannot be compared"
                            ));
                            None
                        }
                    };
                    (Some(digest), snapshot)
                }
                Err(_) => {
                    missing_evidence.push(format!(
                        "{label}.machine_configuration_file is missing: {}",
                        display_name(name)
                    ));
                    (None, None)
                }
            }
        }
        None => {
            missing_evidence.push(format!(
                "{label}.machine_configuration_file is not supplied"
            ));
            (None, None)
        }
    };

    let software_artifact = load_optional_artifact(
        label,
        "software_artifact",
        input.software_artifact.as_deref(),
        base,
        missing_evidence,
    );
    if input
        .software_id
        .as_deref()
        .map(str::is_empty)
        .unwrap_or(true)
    {
        missing_evidence.push(format!("{label}.software_id is not supplied"));
    }
    if input
        .software_version
        .as_deref()
        .map(str::is_empty)
        .unwrap_or(true)
    {
        missing_evidence.push(format!("{label}.software_version is not supplied"));
    }
    if input
        .machine_configuration_id
        .as_deref()
        .map(str::is_empty)
        .unwrap_or(true)
    {
        missing_evidence.push(format!("{label}.machine_configuration_id is not supplied"));
    }

    let checks = summarize_checks(report_object);
    let report_evidence = ReportEvidence {
        file_name: display_name(&input.report_file),
        artifact_sha256: sha256_hex(&report_bytes),
        schema: report_schema.into(),
        classification: optional_string(report_object, "classification"),
        source_identity: first_string(
            report_object,
            &[
                "source_dataset_id",
                "original_recording_identity",
                "robot_id",
            ],
        ),
        config_sha256: embedded_config_hash.into(),
        evidence_sha256: Some(report_evidence_hash.into()),
        semantic_fingerprint: optional_string(report_object, "semantic_fingerprint"),
        fingerprints: report_object.get("fingerprints").cloned(),
        fingerprint_scope: string_array(report_object.get("fingerprint_scope")),
        checks,
        baseline_comparison_status: report_object
            .get("baseline_comparison")
            .and_then(Value::as_object)
            .and_then(|value| optional_string(value, "status")),
        exit_class: optional_string(report_object, "exit_class"),
    };

    let requirement_limits = requirements
        .as_ref()
        .and_then(|(_, snapshot)| (!snapshot.is_null()).then(|| snapshot.clone()));
    let limit_snapshot = combine_limit_snapshots(requirement_limits, machine_configuration.1);
    Ok(LoadedSide {
        evidence: SideEvidence {
            software_identity: SoftwareIdentityEvidence {
                id: input.software_id.clone(),
                version: input.software_version.clone(),
                artifact: software_artifact,
            },
            machine_configuration: MachineConfigurationEvidence {
                id: input.machine_configuration_id.clone(),
                artifact: machine_configuration.0,
            },
            requirements: requirements.map(|(evidence, _)| evidence),
            report: report_evidence,
        },
        limit_snapshot,
    })
}

fn normalize_requirements(report_schema: &str, value: &Value) -> Result<(String, Value), String> {
    if report_schema == crate::lerobot_v3::REPORT_SCHEMA {
        let config: crate::lerobot_v3::Config = serde_json::from_value(value.clone())
            .map_err(|error| format!("LeRobot requirements config: {error}"))?;
        if config.schema != crate::lerobot_v3::CONFIG_SCHEMA {
            return Err(format!(
                "LeRobot requirements schema must be {}",
                crate::lerobot_v3::CONFIG_SCHEMA
            ));
        }
        let normalized = serde_json::to_vec(&config).map_err(|error| error.to_string())?;
        let value = serde_json::to_value(config).map_err(|error| error.to_string())?;
        let snapshot = select_requirement_limits(&value);
        Ok((sha256_hex(&normalized), snapshot))
    } else if report_schema == crate::regression::REPORT_SCHEMA {
        let config: crate::regression::Config = serde_json::from_value(value.clone())
            .map_err(|error| format!("MCAP regression requirements config: {error}"))?;
        crate::regression::validate_config(&config)
            .map_err(|error| format!("MCAP regression requirements config: {error}"))?;
        let normalized = serde_json::to_vec(&config).map_err(|error| error.to_string())?;
        let value = serde_json::to_value(config).map_err(|error| error.to_string())?;
        let snapshot = select_requirement_limits(&value);
        Ok((sha256_hex(&normalized), snapshot))
    } else {
        Err(format!("unsupported report schema '{report_schema}'"))
    }
}

fn validate_report_structure(report: &Map<String, Value>, schema: &str) -> Result<(), String> {
    let checks = report
        .get("checks")
        .and_then(Value::as_array)
        .ok_or_else(|| "report is missing an array of checks".to_owned())?;
    for (index, check) in checks.iter().enumerate() {
        let check = check
            .as_object()
            .ok_or_else(|| format!("report check {index} must be an object"))?;
        if schema == crate::lerobot_v3::REPORT_SCHEMA {
            if optional_string(check, "name").is_none()
                || optional_string(check, "status").is_none()
            {
                return Err(format!(
                    "LeRobot report check {index} must include name and status"
                ));
            }
        } else if optional_string(check, "id").is_none()
            || check.get("findings").and_then(Value::as_array).is_none()
        {
            return Err(format!(
                "MCAP regression report check {index} must include id and findings"
            ));
        }
    }
    Ok(())
}

fn verify_report_fingerprint(report: &Value, schema: &str) -> Result<(), String> {
    if schema == crate::lerobot_v3::REPORT_SCHEMA {
        let report: crate::lerobot_v3::Report = serde_json::from_value(report.clone())
            .map_err(|error| format!("malformed LeRobot report: {error}"))?;
        crate::lerobot_v3::verify_evidence_fingerprint(&report)
    } else if schema == crate::regression::REPORT_SCHEMA {
        let report: crate::regression::Report = serde_json::from_value(report.clone())
            .map_err(|error| format!("malformed MCAP regression report: {error}"))?;
        crate::regression::verify_evidence_fingerprint(&report)
    } else {
        Err(format!("unsupported report schema '{schema}'"))
    }
}

fn select_requirement_limits(config: &Value) -> Value {
    let mut selected = Map::new();
    if let Some(limits) = config.get("limits").filter(|value| nonempty(value)) {
        selected.insert("limits".into(), limits.clone());
    }
    let has_numeric_derivative_bound = config
        .get("numeric")
        .and_then(Value::as_object)
        .is_some_and(|numeric| {
            ["accel_abs_max", "jerk_abs_max"]
                .iter()
                .any(|key| numeric.get(*key).is_some_and(nonempty))
        });
    let has_tracking_position_bound = config
        .get("tracking")
        .and_then(|tracking| tracking.get("position_residual_max"))
        .is_some_and(nonempty);
    let has_joint_position_comparison_bound = config
        .get("compare")
        .and_then(|compare| compare.get("max_position_delta"))
        .is_some_and(nonempty)
        && config
            .get("topics")
            .and_then(|topics| topics.get("joint_state"))
            .and_then(Value::as_array)
            .is_some_and(|topics| !topics.is_empty());
    let needs_joint_position_units = has_numeric_derivative_bound
        || has_tracking_position_bound
        || has_joint_position_comparison_bound;
    for key in ["joints", "twists", "poses", "wrenches"] {
        if let Some(items) = config.get(key).and_then(Value::as_array) {
            let relevant: Vec<Value> = if key == "joints" {
                items
                    .iter()
                    .filter_map(|item| {
                        if has_joint_limit(item) {
                            return Some(item.clone());
                        }
                        if !needs_joint_position_units {
                            return None;
                        }
                        let mut joint = Map::new();
                        if let Some(name) = item.get("name") {
                            joint.insert("name".into(), name.clone());
                        }
                        joint.insert(
                            "position_unit".into(),
                            item.get("position_unit").cloned().unwrap_or(Value::Null),
                        );
                        if let Some(requirement_id) = item.get("requirement_id") {
                            joint.insert("requirement_id".into(), requirement_id.clone());
                        }
                        Some(Value::Object(joint))
                    })
                    .collect()
            } else if key == "wrenches" {
                items
                    .iter()
                    .filter(|item| {
                        item.get("force_abs_max")
                            .is_some_and(|value| !value.is_null())
                            || item
                                .get("torque_abs_max")
                                .is_some_and(|value| !value.is_null())
                    })
                    .cloned()
                    .collect()
            } else {
                items.clone()
            };
            if !relevant.is_empty() {
                selected.insert(key.into(), Value::Array(relevant));
            }
        }
    }
    for (section, threshold_keys) in [
        ("integrity", &["max_gap_ns", "stale_ns"][..]),
        ("tracking", &["position_residual_max"][..]),
        ("numeric", &["accel_abs_max", "jerk_abs_max"][..]),
        ("compare", &["max_position_delta"][..]),
    ] {
        if let Some(value) = config.get(section).and_then(Value::as_object) {
            let thresholds: Map<String, Value> = threshold_keys
                .iter()
                .filter_map(|key| {
                    value
                        .get(*key)
                        .filter(|threshold| nonempty(threshold))
                        .map(|threshold| ((*key).to_string(), threshold.clone()))
                })
                .collect();
            if !thresholds.is_empty() {
                selected.insert(section.into(), Value::Object(thresholds));
            }
        }
    }
    let has_wrench_force_bound = config
        .get("wrenches")
        .and_then(Value::as_array)
        .is_some_and(|items| {
            items.iter().any(|item| {
                item.get("force_abs_max")
                    .is_some_and(|value| !value.is_null())
            })
        });
    let has_wrench_torque_bound = config
        .get("wrenches")
        .and_then(Value::as_array)
        .is_some_and(|items| {
            items.iter().any(|item| {
                item.get("torque_abs_max")
                    .is_some_and(|value| !value.is_null())
            })
        });
    let has_linear_twist_bound =
        config
            .get("twists")
            .and_then(Value::as_array)
            .is_some_and(|items| {
                items
                    .iter()
                    .any(|item| item.get("component").and_then(Value::as_str) == Some("linear"))
            });
    let has_angular_twist_bound =
        config
            .get("twists")
            .and_then(Value::as_array)
            .is_some_and(|items| {
                items
                    .iter()
                    .any(|item| item.get("component").and_then(Value::as_str) == Some("angular"))
            });
    let has_direct_pose_position_bound =
        config
            .get("poses")
            .and_then(Value::as_array)
            .is_some_and(|items| {
                items.iter().any(|item| {
                    matches!(
                        item.get("component").and_then(Value::as_str),
                        Some("x" | "y" | "z" | "position_norm")
                    )
                })
            });
    let has_pose_comparison_bound = config
        .get("compare")
        .and_then(|value| value.get("max_position_delta"))
        .is_some_and(nonempty)
        && config
            .get("topics")
            .and_then(|value| value.get("pose_array"))
            .and_then(Value::as_array)
            .is_some_and(|topics| !topics.is_empty());
    let has_pose_position_bound = has_direct_pose_position_bound || has_pose_comparison_bound;
    let units = config.get("units").and_then(Value::as_object);
    let dependent_unit_fields = [
        ("wrench_force", has_wrench_force_bound),
        ("wrench_torque", has_wrench_torque_bound),
        ("twist_linear", has_linear_twist_bound),
        ("twist_angular", has_angular_twist_bound),
        ("pose_position", has_pose_position_bound),
    ];
    let applicable_units: Map<String, Value> = dependent_unit_fields
        .iter()
        .filter(|(_, has_bound)| *has_bound)
        .map(|(unit, _)| {
            (
                (*unit).to_string(),
                units
                    .and_then(|units| units.get(*unit))
                    .cloned()
                    .unwrap_or(Value::Null),
            )
        })
        .collect();
    if !applicable_units.is_empty() {
        selected.insert("units".into(), Value::Object(applicable_units));
    }
    if let Some(shadow_hold) = config.get("shadow_hold").filter(|value| !value.is_null()) {
        selected.insert("shadow_hold".into(), shadow_hold.clone());
    }
    if selected.is_empty() {
        Value::Null
    } else {
        Value::Object(selected)
    }
}

fn has_joint_limit(item: &Value) -> bool {
    [
        "position_min",
        "position_max",
        "velocity_abs_max",
        "effort_abs_max",
        "effort_claim",
    ]
    .iter()
    .any(|key| item.get(key).is_some_and(|value| !value.is_null()))
}

fn select_machine_limits(config: &Value) -> Value {
    let mut selected = Map::new();
    collect_machine_limits(config, "", &mut selected);
    if selected.is_empty() {
        Value::Null
    } else {
        Value::Object(selected)
    }
}

fn collect_machine_limits(value: &Value, prefix: &str, selected: &mut Map<String, Value>) {
    let Some(object) = value.as_object() else {
        return;
    };
    for (key, child) in object {
        let path = if prefix.is_empty() {
            key.clone()
        } else {
            format!("{prefix}.{key}")
        };
        let recognized = matches!(
            key.as_str(),
            "limits"
                | "joint_limits"
                | "actuator_limits"
                | "position_limits"
                | "velocity_limits"
                | "effort_limits"
                | "torque_limits"
                | "force_limits"
        );
        if recognized && nonempty(child) {
            selected.insert(path.clone(), child.clone());
        } else {
            collect_machine_limits(child, &path, selected);
        }
    }
}

fn combine_limit_snapshots(requirements: Option<Value>, machine: Option<Value>) -> Value {
    let mut combined = Map::new();
    if let Some(value) = requirements.filter(|value| !value.is_null()) {
        combined.insert("requirements".into(), value);
    }
    if let Some(value) = machine.filter(|value| !value.is_null()) {
        combined.insert("machine_configuration".into(), value);
    }
    if combined.is_empty() {
        Value::Null
    } else {
        Value::Object(combined)
    }
}

fn compare_limit_snapshots(
    previous: &Value,
    current: &Value,
) -> (String, Vec<String>, Vec<String>, Vec<String>) {
    let previous = previous.as_object();
    let current = current.as_object();
    let mut compared_sources = Vec::new();
    let mut unassessed_sources = Vec::new();
    let mut changed_paths = Vec::new();
    for source in ["requirements", "machine_configuration"] {
        match (
            previous.and_then(|value| value.get(source)),
            current.and_then(|value| value.get(source)),
        ) {
            (Some(old), Some(new)) => {
                compared_sources.push(source.to_owned());
                collect_changed_paths(source, old, new, &mut changed_paths);
            }
            _ => unassessed_sources.push(source.to_owned()),
        }
    }
    let status = if compared_sources.is_empty() {
        "NOT_ASSESSED"
    } else if !changed_paths.is_empty() {
        "CHANGED"
    } else if !unassessed_sources.is_empty() {
        "PARTIALLY_ASSESSED"
    } else {
        "UNCHANGED"
    };
    (
        status.to_owned(),
        compared_sources,
        unassessed_sources,
        changed_paths,
    )
}

fn collect_changed_paths(prefix: &str, previous: &Value, current: &Value, paths: &mut Vec<String>) {
    if previous == current {
        return;
    }
    match (previous, current) {
        (Value::Object(old), Value::Object(new)) => {
            let keys: std::collections::BTreeSet<_> = old.keys().chain(new.keys()).collect();
            for key in keys {
                let path = if prefix.is_empty() {
                    key.clone()
                } else {
                    format!("{prefix}.{key}")
                };
                match (old.get(key), new.get(key)) {
                    (Some(old), Some(new)) => collect_changed_paths(&path, old, new, paths),
                    _ => paths.push(path),
                }
            }
        }
        (Value::Array(old), Value::Array(new)) if old.len() == new.len() => {
            for (index, (old, new)) in old.iter().zip(new).enumerate() {
                collect_changed_paths(&format!("{prefix}[{index}]"), old, new, paths);
            }
        }
        _ => paths.push(prefix.into()),
    }
}

fn summarize_checks(report: &Map<String, Value>) -> Vec<CheckSummary> {
    report
        .get("checks")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|check| {
            let check = check.as_object()?;
            let name = first_string(check, &["name", "id"])?;
            let findings_count = check
                .get("findings")
                .and_then(Value::as_array)
                .map(Vec::len);
            Some(CheckSummary {
                name,
                status: optional_string(check, "status"),
                findings_count,
                affected: check.get("affected").and_then(Value::as_u64),
                applicability: optional_string(check, "applicability"),
            })
        })
        .collect()
}

fn load_optional_artifact(
    label: &str,
    kind: &str,
    name: Option<&str>,
    base: &Path,
    missing_evidence: &mut Vec<String>,
) -> Option<ArtifactDigest> {
    let Some(name) = name else {
        missing_evidence.push(format!("{label}.{kind} is not supplied"));
        return None;
    };
    match fs::read(resolve_path(base, name)) {
        Ok(bytes) => Some(ArtifactDigest {
            file_name: display_name(name),
            sha256: sha256_hex(&bytes),
        }),
        Err(_) => {
            missing_evidence.push(format!("{label}.{kind} is missing: {}", display_name(name)));
            None
        }
    }
}

fn resolve_path(base: &Path, input: &str) -> PathBuf {
    let path = Path::new(input);
    if path.is_absolute() {
        path.to_path_buf()
    } else {
        base.join(path)
    }
}

fn display_name(input: &str) -> String {
    Path::new(input)
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("artifact")
        .to_owned()
}

fn sha256_hex(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes))
}

fn is_sha256(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn required_string<'a>(
    object: &'a Map<String, Value>,
    key: &str,
    owner: &str,
) -> Result<&'a str, String> {
    object
        .get(key)
        .and_then(Value::as_str)
        .filter(|value| !value.is_empty())
        .ok_or_else(|| format!("{owner} is missing non-empty '{key}'"))
}

fn optional_string(object: &Map<String, Value>, key: &str) -> Option<String> {
    object.get(key).and_then(Value::as_str).map(str::to_owned)
}

fn first_string(object: &Map<String, Value>, keys: &[&str]) -> Option<String> {
    keys.iter().find_map(|key| optional_string(object, key))
}

fn string_array(value: Option<&Value>) -> Vec<String> {
    value
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .map(str::to_owned)
        .collect()
}

fn nonempty(value: &Value) -> bool {
    match value {
        Value::Null => false,
        Value::Array(values) => !values.is_empty(),
        Value::Object(values) => !values.is_empty(),
        _ => true,
    }
}

pub fn render_markdown(export: &ChangeEvidenceExport) -> String {
    let mut out = String::new();
    out.push_str("# Software Change Evidence\n\n");
    out.push_str(&format!("- Export schema: `{}`\n", export.schema));
    out.push_str(&format!(
        "- Machine: `{}`\n",
        export.machine_id.as_deref().unwrap_or("NOT PROVIDED")
    ));
    out.push_str(&format!("- Signature: `{}`\n\n", export.signature_status));
    out.push_str("## Verification scope\n\n");
    out.push_str(&format!("{}\n\n", export.verification_scope));
    for (name, side) in [("Previous", &export.previous), ("Current", &export.current)] {
        out.push_str(&format!("## {name} state\n\n"));
        out.push_str(&format!(
            "- Software: `{}` version `{}`\n",
            side.software_identity
                .id
                .as_deref()
                .unwrap_or("NOT PROVIDED"),
            side.software_identity
                .version
                .as_deref()
                .unwrap_or("NOT PROVIDED")
        ));
        out.push_str(&format!(
            "- Software artifact SHA-256: `{}`\n",
            side.software_identity
                .artifact
                .as_ref()
                .map(|value| value.sha256.as_str())
                .unwrap_or("NOT PROVIDED")
        ));
        out.push_str(&format!(
            "- Machine configuration: `{}`\n",
            side.machine_configuration
                .id
                .as_deref()
                .unwrap_or("NOT PROVIDED")
        ));
        out.push_str(&format!(
            "- Regression report: `{}` SHA-256 `{}`\n",
            side.report.file_name, side.report.artifact_sha256
        ));
        out.push_str(&format!(
            "- Report schema: `{}`; report config SHA-256 `{}`\n",
            side.report.schema, side.report.config_sha256
        ));
        out.push_str(&format!(
            "- Report evidence SHA-256: `{}`; semantic fingerprint: `{}`\n",
            side.report
                .evidence_sha256
                .as_deref()
                .unwrap_or("NOT PROVIDED"),
            side.report
                .semantic_fingerprint
                .as_deref()
                .unwrap_or("NOT PROVIDED")
        ));
        if !side.report.fingerprint_scope.is_empty() {
            out.push_str(&format!(
                "- Fingerprint scope: {}\n",
                side.report
                    .fingerprint_scope
                    .iter()
                    .map(|value| format!("`{value}`"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        out.push_str("- Executed report checks:\n");
        if side.report.checks.is_empty() {
            out.push_str("  - No check summaries were present in the report.\n");
        } else {
            for check in &side.report.checks {
                out.push_str(&format!(
                    "  - `{}` status `{}` findings {} affected {}\n",
                    check.name,
                    check.status.as_deref().unwrap_or("NOT REPORTED"),
                    check
                        .findings_count
                        .map_or_else(|| "NOT REPORTED".into(), |value| value.to_string()),
                    check
                        .affected
                        .map_or_else(|| "NOT REPORTED".into(), |value| value.to_string())
                ));
            }
        }
        out.push('\n');
    }
    out.push_str("## Declared limit comparison\n\n");
    out.push_str(&format!("Status: `{}`\n\n", export.limit_comparison.status));
    if !export.limit_comparison.compared_sources.is_empty() {
        out.push_str(&format!(
            "Compared sources: {}\n",
            export
                .limit_comparison
                .compared_sources
                .iter()
                .map(|value| format!("`{value}`"))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    if !export.limit_comparison.unassessed_sources.is_empty() {
        out.push_str(&format!(
            "Unassessed sources: {}\n",
            export
                .limit_comparison
                .unassessed_sources
                .iter()
                .map(|value| format!("`{value}`"))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    out.push('\n');
    if export.limit_comparison.changed_paths.is_empty() {
        out.push_str("No comparable declared limit fields were identified as changed. `NOT_ASSESSED` means evidence was unavailable.\n\n");
    } else {
        for path in &export.limit_comparison.changed_paths {
            out.push_str(&format!("- `{path}`\n"));
        }
        out.push('\n');
    }
    out.push_str("## Regulatory applicability\n\n");
    out.push_str(&format!("- EU 2023/1230 Article 18: `{}`\n- EU 2023/1230 Annex III: `{}`\n- EU 2023/1230 Annex IV: `{}`\n\n", export.regulatory_applicability.eu_2023_1230_article_18, export.regulatory_applicability.eu_2023_1230_annex_iii, export.regulatory_applicability.eu_2023_1230_annex_iv));
    out.push_str("## Missing evidence\n\n");
    if export.missing_evidence.is_empty() {
        out.push_str("- None recorded by this input manifest.\n\n");
    } else {
        for gap in &export.missing_evidence {
            out.push_str(&format!("- {gap}\n"));
        }
        out.push('\n');
    }
    out.push_str("## Limitations\n\n");
    for limitation in &export.limitations {
        out.push_str(&format!("- {limitation}\n"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lerobot_v3;
    use realityos_ros2::cdr_msgs::{encode_joint_state, Header, JointStateMsg};
    use realityos_ros2::native::{write_bag, BagCompression, OutgoingMessage, JOINT_STATE_SCHEMA};
    use serde_json::{json, Value};
    use sha2::{Digest, Sha256};
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);

    struct TestDir(PathBuf);

    impl TestDir {
        fn new() -> Self {
            let id = NEXT_TEMP.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!(
                "realityos-change-evidence-{}-{id}",
                std::process::id()
            ));
            fs::create_dir_all(&path).unwrap();
            Self(path)
        }

        fn write_json(&self, name: &str, value: &Value) -> PathBuf {
            let path = self.0.join(name);
            fs::write(&path, serde_json::to_vec_pretty(value).unwrap()).unwrap();
            path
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

    fn typed_config(limits: Vec<Value>) -> Value {
        json!({
            "schema": lerobot_v3::CONFIG_SCHEMA,
            "required_features": ["observation.state", "action"],
            "timestamp_semantics": "episode_relative_seconds",
            "feature_units": {"observation.state": "rad", "action": "rad"},
            "limits": limits
        })
    }

    fn normalized_hash(config: &Value) -> String {
        let typed: lerobot_v3::Config = serde_json::from_value(config.clone()).unwrap();
        let bytes = serde_json::to_vec(&typed).unwrap();
        hex::encode(Sha256::digest(bytes))
    }

    fn mcap_config() -> Value {
        json!({
            "schema": crate::regression::SCHEMA,
            "robot_id": "robot-a",
            "topics": {"joint_state": ["/joint_states"]},
            "joints": [{
                "name": "joint_1",
                "position_unit": "rad",
                "position_min": -1.0,
                "position_max": 1.0
            }]
        })
    }

    fn effort_claim(value: f64) -> Value {
        json!({
            "schema": "engineering-data.effort-claim/v1",
            "project_id": "fixture-project",
            "decision_subject": "joint_1 effort screen",
            "component_identity": "motor-variant-a",
            "quantity": "continuous_effort",
            "unit": "N m",
            "value": value,
            "uncertainty_note": "controlled fixture claim",
            "rights_permitted_use": "internal engineering",
            "source_id": "fixture-source",
            "source_revision": "rev-1",
            "evidence_sha256": "55".repeat(32),
            "original_evidence_sha256": "66".repeat(32),
            "applicable": true,
            "reason": "used for bounded regression"
        })
    }

    fn mcap_effort_claim_config(value: f64) -> Value {
        let mut config = mcap_config();
        let joint = config["joints"][0].as_object_mut().unwrap();
        joint.remove("position_min");
        joint.remove("position_max");
        joint.insert("effort_claim".into(), effort_claim(value));
        config
    }

    fn mcap_numeric_limit_config(value: f64) -> Value {
        let mut config = mcap_config();
        let joint = config["joints"][0].as_object_mut().unwrap();
        joint.remove("position_min");
        joint.remove("position_max");
        config["numeric"] = json!({"accel_abs_max": value});
        config
    }

    fn mcap_numeric_unit_config(position_unit: &str) -> Value {
        let mut config = mcap_numeric_limit_config(4.0);
        config["joints"][0]["position_unit"] = json!(position_unit);
        config
    }

    fn mcap_tracking_unit_config(position_unit: &str) -> Value {
        let mut config = mcap_numeric_unit_config("unspecified");
        config.as_object_mut().unwrap().remove("numeric");
        config["joints"][0]["position_unit"] = json!(position_unit);
        config["tracking"] = json!({
            "position_residual_max": 0.1,
            "align_window_ns": 1_000_000,
            "require_match": true,
            "requirement_id": "tracking-position"
        });
        config["command_observation"] = json!({
            "command_topic": "/commands",
            "observation_topic": "/joint_states",
            "relationship": "same_joint_names_position",
            "source": "recorded command"
        });
        config
    }

    fn mcap_joint_compare_unit_config(position_unit: &str) -> Value {
        let mut config = mcap_numeric_unit_config("unspecified");
        config.as_object_mut().unwrap().remove("numeric");
        config["joints"][0]["position_unit"] = json!(position_unit);
        config["task_id"] = json!("task");
        config["condition_id"] = json!("nominal");
        config["compare"] = json!({
            "align_window_ns": 1_000_000,
            "max_position_delta": 0.1,
            "requirement_id": "joint-position-regression"
        });
        config
    }

    fn mcap_unit_limit_config(
        wrench_force_unit: &str,
        wrench_torque_unit: &str,
        twist_linear_unit: &str,
        twist_angular_unit: &str,
        pose_position_unit: &str,
    ) -> Value {
        let mut config = mcap_config();
        config["units"] = json!({
            "wrench_force": wrench_force_unit,
            "wrench_torque": wrench_torque_unit,
            "twist_linear": twist_linear_unit,
            "twist_angular": twist_angular_unit,
            "pose_position": pose_position_unit
        });
        config["wrenches"] = json!([{
            "topic": "/wrench",
            "force_abs_max": 10.0,
            "torque_abs_max": 5.0
        }]);
        config["twists"] = json!([{
            "topic": "/twist",
            "component": "linear",
            "unit": "m/s",
            "abs_max": 1.0
        }, {
            "topic": "/twist",
            "component": "angular",
            "unit": "rad/s",
            "abs_max": 2.0
        }]);
        config["poses"] = json!([{
            "topic": "/pose",
            "component": "x",
            "unit": "m",
            "abs_max": 1.0
        }]);
        config
    }

    fn mcap_pose_compare_unit_config(pose_position_unit: &str) -> Value {
        let mut config = mcap_config();
        config["topics"]["pose_array"] = json!(["/pose"]);
        config["units"]["pose_position"] = json!(pose_position_unit);
        config["compare"] = json!({
            "align_window_ns": 1_000_000,
            "max_position_delta": 0.1,
            "requirement_id": "pose-regression"
        });
        config
    }

    fn mcap_report(dir: &TestDir, name: &str, config: &Value) -> Value {
        let payload = encode_joint_state(&JointStateMsg {
            header: Header {
                sec: 0,
                nanosec: 0,
                frame_id: "base".into(),
            },
            name: vec!["joint_1".into()],
            position: vec![0.0],
            velocity: vec![0.0],
            effort: vec![0.0],
        })
        .unwrap();
        let bytes = write_bag(
            &[OutgoingMessage {
                topic: "/joint_states".into(),
                schema_name: "sensor_msgs/msg/JointState".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: JOINT_STATE_SCHEMA.into(),
                log_time_ns: 1,
                publish_time_ns: None,
                sequence: 0,
                payload,
            }],
            BagCompression::None,
            false,
            None,
        )
        .unwrap();
        let recording = dir.path().join(format!("{name}.mcap"));
        fs::write(&recording, bytes).unwrap();
        let config: crate::regression::Config = serde_json::from_value(config.clone()).unwrap();
        let report = crate::regression::check_path(&recording, &config).unwrap();
        serde_json::to_value(report).unwrap()
    }

    fn refresh_lerobot_evidence_fingerprint(report: &mut Value) {
        let typed: crate::lerobot_v3::Report = serde_json::from_value(report.clone()).unwrap();
        report["evidence_sha256"] = json!(crate::lerobot_v3::evidence_fingerprint(&typed).unwrap());
    }

    fn report(config: &Value, schema: &str) -> Value {
        let mut report = json!({
            "schema": schema,
            "classification": "DATASET_REGRESSION",
            "dataset_version": "v3.0",
            "source_dataset_id": "public-small-dataset",
            "robot_type": null,
            "config_sha256": normalized_hash(config),
            "episode_count": 0,
            "selected_episode_indices": [],
            "source_identity": {
                "info_json_sha256": "33".repeat(32),
                "episode_metadata": [],
                "numeric_data_shards": [],
                "video_files_read": 0,
                "video_files_present": null
            },
            "source_representation": "source_dataset",
            "checker_generated_transform": false,
            "original_recording_identity": null,
            "original_recording_identity_note": "not supplied",
            "camera_alignment": "not_claimed",
            "timestamp_semantics": "episode_relative_seconds",
            "feature_definitions": {},
            "unsupported_modalities": [],
            "semantic_fingerprint": "22".repeat(32),
            "evidence_sha256": "",
            "fingerprint_scope": ["source identity", "checks"],
            "checks": [
                {"name": "required_feature:action", "status": "PASS", "affected": 0, "detail": "present"},
                {"name": "numeric_validity:action", "status": "FAIL", "affected": 2, "detail": "two invalid values"}
            ],
            "baseline_comparison": {
                "status": "REGRESSION",
                "baseline_report_sha256": "44".repeat(32),
                "baseline_evidence_sha256": "55".repeat(32),
                "baseline_semantic_fingerprint": "66".repeat(32),
                "changed_episode_indices": [],
                "detail": "fixture baseline differs"
            },
            "episodes": [],
            "timing": {
                "wall_time_ms": 0,
                "metadata_files": 0,
                "numeric_shards": 0,
                "source_file_bytes": 0,
                "parquet_row_groups_total": 0,
                "parquet_row_groups_selected": 0,
                "episode_row_group_pushdown_used": false
            }
        });
        if schema == crate::lerobot_v3::REPORT_SCHEMA {
            refresh_lerobot_evidence_fingerprint(&mut report);
        }
        report
    }

    fn side(report_name: &str, config_name: &str) -> Value {
        json!({
            "software_id": "controller-fw",
            "software_version": if report_name == "previous-report.json" { "1.0" } else { "1.1" },
            "software_artifact": "missing-firmware.bin",
            "machine_configuration_id": "cell-config-v7",
            "machine_configuration_file": "missing-machine-config.json",
            "requirements_file": config_name,
            "report_file": report_name
        })
    }

    fn manifest(dir: &TestDir, previous: &Value, current: &Value) -> PathBuf {
        dir.write_json(
            "manifest.json",
            &json!({
                "schema": "realityos.change_evidence_input/v1",
                "machine_id": "cell-A",
                "verification_scope": "Dataset numeric signal regression only; no machine actuation or safety-function verification.",
                "previous": previous,
                "current": current
            }),
        )
    }

    fn valid_pair(dir: &TestDir, old_config: Value, new_config: Value) -> PathBuf {
        dir.write_json("previous-requirements.json", &old_config);
        dir.write_json("current-requirements.json", &new_config);
        dir.write_json(
            "previous-report.json",
            &report(&old_config, lerobot_v3::REPORT_SCHEMA),
        );
        dir.write_json(
            "current-report.json",
            &report(&new_config, lerobot_v3::REPORT_SCHEMA),
        );
        manifest(
            dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        )
    }

    fn joint_limit(max: f64) -> Value {
        json!({
            "feature": "observation.state",
            "component_index": 0,
            "min": -2.0,
            "max": max,
            "unit": "rad",
            "requirement_id": "joint-1-position"
        })
    }

    #[test]
    fn valid_lerobot_pair_verifies_normalized_hash_and_summarizes_checks() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let path = valid_pair(&dir, config.clone(), config);

        let export = build_change_evidence(&path).expect("valid report/config pair exports");
        let value = serde_json::to_value(export).unwrap();
        assert_eq!(value["schema"], "realityos.change_evidence_export/v1");
        assert_eq!(
            value["previous"]["report"]["schema"],
            lerobot_v3::REPORT_SCHEMA
        );
        assert_eq!(
            value["previous"]["requirements"]["normalized_config_sha256"],
            normalized_hash(&typed_config(vec![joint_limit(2.0)]))
        );
        assert_eq!(value["previous"]["report"]["checks"][1]["status"], "FAIL");
        assert_eq!(
            value["previous"]["report"]["checks"][1]["findings_count"],
            Value::Null
        );
        assert_eq!(
            value["previous"]["report"]["baseline_comparison_status"],
            "REGRESSION"
        );
        assert!(!serde_json::to_string(&value)
            .unwrap()
            .contains(dir.path().to_str().unwrap()));
    }

    #[test]
    fn normalized_config_hash_mismatch_is_rejected() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let manifest_path = valid_pair(&dir, config.clone(), config.clone());
        let mut bad_report = report(&config, lerobot_v3::REPORT_SCHEMA);
        bad_report["config_sha256"] = json!("ff".repeat(32));
        refresh_lerobot_evidence_fingerprint(&mut bad_report);
        dir.write_json("current-report.json", &bad_report);

        let error = build_change_evidence(&manifest_path).unwrap_err();
        assert!(error.contains("config hash mismatch"), "{error}");
    }

    #[test]
    fn stale_embedded_report_fingerprint_is_rejected() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let manifest_path = valid_pair(&dir, config.clone(), config.clone());
        let mut tampered = report(&config, lerobot_v3::REPORT_SCHEMA);
        tampered["checks"][0]["status"] = json!("FAIL");
        dir.write_json("current-report.json", &tampered);

        let error = build_change_evidence(&manifest_path).unwrap_err();
        assert!(error.contains("evidence_sha256 mismatch"), "{error}");
    }

    #[test]
    fn unsupported_report_schema_is_rejected() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        dir.write_json("requirements.json", &config);
        dir.write_json("report.json", &report(&config, "unrecognized/report-v9"));
        let side = json!({
            "requirements_file": "requirements.json",
            "report_file": "report.json"
        });
        let path = manifest(&dir, &side, &side);

        let error = build_change_evidence(&path).unwrap_err();
        assert!(error.contains("unsupported report schema"), "{error}");
    }

    #[test]
    fn malformed_supported_report_is_rejected() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let path = valid_pair(&dir, config.clone(), config.clone());
        let mut malformed = report(&config, crate::lerobot_v3::REPORT_SCHEMA);
        malformed.as_object_mut().unwrap().remove("checks");
        dir.write_json("current-report.json", &malformed);

        let error = build_change_evidence(&path).unwrap_err();
        assert!(error.contains("array of checks"), "{error}");
    }

    #[test]
    fn exact_limit_changes_are_reported_between_configs() {
        let dir = TestDir::new();
        let old = typed_config(vec![joint_limit(2.0)]);
        let new = typed_config(vec![joint_limit(1.75)]);
        let path = valid_pair(&dir, old, new);

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.limits[0].max"])
        );
        assert_eq!(
            value["limit_comparison"]["previous"]["requirements"]["limits"][0]["max"],
            2.0
        );
        assert_eq!(
            value["limit_comparison"]["current"]["requirements"]["limits"][0]["max"],
            1.75
        );
    }

    #[test]
    fn missing_optional_binary_and_machine_config_are_explicit_gaps() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let path = valid_pair(&dir, config.clone(), config);

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        let gaps = value["missing_evidence"].as_array().unwrap();
        let text = serde_json::to_string(gaps).unwrap();
        assert!(text.contains("software_artifact"));
        assert!(text.contains("machine_configuration_file"));
        assert!(text.contains("missing-firmware.bin"));
    }

    #[test]
    fn absent_limit_fields_are_not_assessed() {
        let dir = TestDir::new();
        let old = typed_config(vec![]);
        let new = typed_config(vec![]);
        let path = valid_pair(&dir, old, new);

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "NOT_ASSESSED");
    }

    #[test]
    fn machine_limits_missing_on_one_side_are_not_reported_as_a_change() {
        let dir = TestDir::new();
        let config = typed_config(vec![joint_limit(2.0)]);
        let path = valid_pair(&dir, config.clone(), config);
        dir.write_json(
            "previous-machine.json",
            &json!({"joint_limits": {"joint_1": {"min": -1.0, "max": 1.0}}}),
        );
        let mut input: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
        input["previous"]["machine_configuration_file"] = json!("previous-machine.json");
        fs::write(&path, serde_json::to_vec_pretty(&input).unwrap()).unwrap();

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "PARTIALLY_ASSESSED");
        assert_eq!(
            value["limit_comparison"]["compared_sources"],
            json!(["requirements"])
        );
        assert_eq!(
            value["limit_comparison"]["unassessed_sources"],
            json!(["machine_configuration"])
        );
        assert!(value["limit_comparison"]["changed_paths"]
            .as_array()
            .unwrap()
            .is_empty());
    }

    #[test]
    fn mcap_regression_v2_pair_uses_typed_config_and_fingerprint_scope() {
        let dir = TestDir::new();
        let config = mcap_config();
        dir.write_json("requirements.json", &config);
        dir.write_json("report.json", &mcap_report(&dir, "recording", &config));
        let side = json!({
            "requirements_file": "requirements.json",
            "report_file": "report.json"
        });
        let path = manifest(&dir, &side, &side);

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(
            value["previous"]["report"]["schema"],
            crate::regression::REPORT_SCHEMA
        );
        assert_eq!(value["previous"]["report"]["source_identity"], "robot-a");
        assert!(!value["previous"]["report"]["fingerprint_scope"]
            .as_array()
            .unwrap()
            .is_empty());
        assert!(!value["previous"]["report"]["checks"]
            .as_array()
            .unwrap()
            .is_empty());
        assert_eq!(value["limit_comparison"]["status"], "PARTIALLY_ASSESSED");
    }

    #[test]
    fn mcap_effort_claim_only_changes_appear_in_declared_limit_diff() {
        let dir = TestDir::new();
        let previous = mcap_effort_claim_config(1.2);
        let current = mcap_effort_claim_config(1.0);
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.joints[0].effort_claim.value"])
        );
    }

    #[test]
    fn mcap_auxiliary_numeric_threshold_changes_are_compared() {
        let dir = TestDir::new();
        let previous = mcap_numeric_limit_config(4.0);
        let current = mcap_numeric_limit_config(3.5);
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.numeric.accel_abs_max"])
        );
    }

    #[test]
    fn mcap_derivative_thresholds_compare_their_joint_position_units() {
        let dir = TestDir::new();
        let previous = mcap_numeric_unit_config("rad");
        let current = mcap_numeric_unit_config("deg");
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.joints[0].position_unit"])
        );
    }

    #[test]
    fn mcap_tracking_threshold_compares_joint_position_units() {
        let dir = TestDir::new();
        let previous = mcap_tracking_unit_config("rad");
        let current = mcap_tracking_unit_config("deg");
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.joints[0].position_unit"])
        );
    }

    #[test]
    fn mcap_joint_comparison_threshold_compares_joint_position_units() {
        let dir = TestDir::new();
        let previous = mcap_joint_compare_unit_config("rad");
        let current = mcap_joint_compare_unit_config("deg");
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.joints[0].position_unit"])
        );
    }

    #[test]
    fn mcap_units_that_gate_physical_limits_are_compared() {
        let dir = TestDir::new();
        let previous = mcap_unit_limit_config("n", "nm", "m/s", "rad/s", "m");
        let current = mcap_unit_limit_config("unspecified", "unspecified", "m/s2", "rad", "mm");
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!([
                "requirements.units.pose_position",
                "requirements.units.twist_angular",
                "requirements.units.twist_linear",
                "requirements.units.wrench_force",
                "requirements.units.wrench_torque"
            ])
        );
    }

    #[test]
    fn mcap_pose_array_comparison_unit_is_compared_without_direct_pose_limit() {
        let dir = TestDir::new();
        let previous = mcap_pose_compare_unit_config("m");
        let current = mcap_pose_compare_unit_config("mm");
        dir.write_json("previous-requirements.json", &previous);
        dir.write_json("current-requirements.json", &current);
        dir.write_json(
            "previous-report.json",
            &mcap_report(&dir, "previous-recording", &previous),
        );
        dir.write_json(
            "current-report.json",
            &mcap_report(&dir, "current-recording", &current),
        );
        let path = manifest(
            &dir,
            &side("previous-report.json", "previous-requirements.json"),
            &side("current-report.json", "current-requirements.json"),
        );

        let value = serde_json::to_value(build_change_evidence(&path).unwrap()).unwrap();
        assert_eq!(value["limit_comparison"]["status"], "CHANGED");
        assert_eq!(
            value["limit_comparison"]["changed_paths"],
            json!(["requirements.units.pose_position"])
        );
    }
}
