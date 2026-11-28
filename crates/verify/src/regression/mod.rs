//! Recorded-data regression checks. Not a safety controller and not an admission.

mod checks;

use std::fs::File;
use std::io::Read;
use std::path::Path;
use std::time::Instant;

use realityos_ros2::native::{read_path, Inspection, ReadStats};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

pub use checks::{joint_position_fingerprint, pose_array_fingerprint, run_checks};

pub const SCHEMA: &str = "realityos.regression_config/v1";
pub const REPORT_SCHEMA: &str = "realityos.regression_report/v1";
pub const COMPARE_SCHEMA: &str = "realityos.regression_compare/v1";

#[derive(Debug)]
pub struct RegError(pub String);

impl std::fmt::Display for RegError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for RegError {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Config {
    pub schema: String,
    pub robot_id: String,
    #[serde(default)]
    pub component_ids: Vec<String>,
    #[serde(default)]
    pub task_id: String,
    #[serde(default)]
    pub condition_id: String,
    #[serde(default)]
    pub recording_class: String,
    #[serde(default)]
    pub semantics_source: String,
    #[serde(default)]
    pub clock: ClockConfig,
    #[serde(default)]
    pub units: UnitConfig,
    #[serde(default)]
    pub gravity: Option<GravityConfig>,
    #[serde(default)]
    pub topics: TopicConfig,
    #[serde(default)]
    pub joints: Vec<JointConfig>,
    #[serde(default)]
    pub wrenches: Vec<WrenchConfig>,
    #[serde(default)]
    pub twists: Vec<TwistLimit>,
    #[serde(default)]
    pub poses: Vec<PoseLimit>,
    #[serde(default)]
    pub command_observation: Option<CommandLink>,
    #[serde(default)]
    pub command_ids: Option<CommandIdConfig>,
    #[serde(default)]
    pub integrity: IntegrityConfig,
    #[serde(default)]
    pub tracking: TrackingConfig,
    #[serde(default)]
    pub numeric: NumericConfig,
    #[serde(default)]
    pub compare: CompareConfig,
    #[serde(default)]
    pub shadow_hold: Option<crate::shadow_hold::Requirements>,
    /// Suitability for one named use. Empty `intended_use` leaves the check off.
    #[serde(default)]
    pub dataset_use: DatasetUseConfig,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ClockConfig {
    #[serde(default)]
    pub domain: String,
    #[serde(default)]
    pub compare_header_and_log: bool,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct UnitConfig {
    #[serde(default)]
    pub joint_position: String,
    #[serde(default)]
    pub joint_velocity: String,
    #[serde(default)]
    pub joint_effort: String,
    #[serde(default)]
    pub wrench_force: String,
    #[serde(default)]
    pub wrench_torque: String,
    #[serde(default)]
    pub twist_linear: String,
    #[serde(default)]
    pub twist_angular: String,
    #[serde(default)]
    pub pose_position: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GravityConfig {
    pub frame_id: String,
    pub direction: [f64; 3],
    #[serde(default)]
    pub source: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct TopicConfig {
    #[serde(default)]
    pub joint_state: Vec<String>,
    #[serde(default)]
    pub wrench_stamped: Vec<String>,
    #[serde(default)]
    pub twist: Vec<String>,
    #[serde(default)]
    pub twist_stamped: Vec<String>,
    #[serde(default)]
    pub joint_trajectory: Vec<String>,
    #[serde(default)]
    pub transform: Vec<String>,
    #[serde(default)]
    pub pose_array: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointConfig {
    pub name: String,
    #[serde(default)]
    pub identity: String,
    #[serde(default)]
    pub joint_type: String,
    #[serde(default)]
    pub position_unit: String,
    #[serde(default)]
    pub position_min: Option<f64>,
    #[serde(default)]
    pub position_max: Option<f64>,
    #[serde(default)]
    pub velocity_unit: String,
    #[serde(default)]
    pub velocity_abs_max: Option<f64>,
    #[serde(default)]
    pub effort_abs_max: Option<f64>,
    #[serde(default = "effort_unavailable")]
    pub effort_semantics: String,
    #[serde(default)]
    pub requirement_id: String,
    /// Topics on which this joint is required. Empty means the name is
    /// checked wherever it appears, and a finding is raised only when it
    /// appears on none of the configured joint-state topics.
    #[serde(default)]
    pub topics: Vec<String>,
    /// Permitted engineering-data limit. When present, it is the effort
    /// bound. A claim that is not applicable withholds any operator
    /// `effort_abs_max` as well.
    #[serde(default)]
    pub effort_claim: Option<EffortClaim>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EffortClaim {
    pub schema: String,
    pub project_id: String,
    pub decision_subject: String,
    pub component_identity: String,
    pub quantity: String,
    pub unit: String,
    pub value: f64,
    pub uncertainty_note: String,
    pub rights_permitted_use: String,
    pub source_id: String,
    pub source_revision: String,
    pub evidence_sha256: String,
    pub original_evidence_sha256: String,
    pub applicable: bool,
    #[serde(default)]
    pub conflicts: Vec<String>,
    pub reason: String,
    /// Operating-condition note from the import. Required for the judgment hash.
    #[serde(default)]
    pub applicability_note: String,
    /// Local file whose bytes must hash to `original_evidence_sha256`.
    /// Empty means that file was not re-read.
    #[serde(default)]
    pub original_evidence_path: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default, PartialEq)]
pub struct DatasetUseConfig {
    #[serde(default)]
    pub intended_use: String,
    #[serde(default)]
    pub required_topics: Vec<String>,
    /// `joint_position`, `joint_velocity`, `joint_effort`, `wrench`,
    /// `camera_capture_timestamp`, `outcome_label`, or `header_log_relationship`.
    #[serde(default)]
    pub required_evidence: Vec<String>,
    #[serde(default)]
    pub notes: String,
}

fn effort_unavailable() -> String {
    "unavailable".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoseLimit {
    pub topic: String,
    /// Index into the pose array. Absent applies to every pose in the message.
    #[serde(default)]
    pub index: Option<u32>,
    /// `x`, `y`, `z`, `position_norm`, or `quaternion_norm_error`.
    pub component: String,
    pub unit: String,
    pub abs_max: f64,
    #[serde(default)]
    pub requirement_id: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TwistLimit {
    pub topic: String,
    /// `linear` or `angular`.
    pub component: String,
    pub unit: String,
    pub abs_max: f64,
    #[serde(default)]
    pub requirement_id: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WrenchConfig {
    pub topic: String,
    #[serde(default)]
    pub frame_id: String,
    #[serde(default)]
    pub measurement: String,
    #[serde(default)]
    pub qualified_contact_model: bool,
    #[serde(default)]
    pub force_abs_max: Option<f64>,
    #[serde(default)]
    pub torque_abs_max: Option<f64>,
    #[serde(default)]
    pub requirement_id: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandLink {
    pub command_topic: String,
    pub observation_topic: String,
    #[serde(default = "position_relationship")]
    pub relationship: String,
    #[serde(default)]
    pub source: String,
}

fn position_relationship() -> String {
    "same_joint_names_position".into()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CommandIdConfig {
    pub topic: String,
    #[serde(default)]
    pub duplicate_is_requirement: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct IntegrityConfig {
    #[serde(default)]
    pub expected_topics: Vec<String>,
    #[serde(default)]
    pub max_gap_ns: Option<u64>,
    #[serde(default)]
    pub stale_ns: Option<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct TrackingConfig {
    #[serde(default)]
    pub position_residual_max: Option<f64>,
    #[serde(default)]
    pub align_window_ns: Option<u64>,
    #[serde(default)]
    pub require_match: bool,
    #[serde(default)]
    pub requirement_id: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NumericConfig {
    #[serde(default = "four")]
    pub min_samples_for_derivative: usize,
    #[serde(default)]
    pub accel_abs_max: Option<f64>,
    #[serde(default)]
    pub jerk_abs_max: Option<f64>,
}

impl Default for NumericConfig {
    fn default() -> Self {
        Self {
            min_samples_for_derivative: 4,
            accel_abs_max: None,
            jerk_abs_max: None,
        }
    }
}

fn four() -> usize {
    4
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompareConfig {
    #[serde(default = "normalized_time")]
    pub alignment: String,
    #[serde(default)]
    pub max_position_delta: Option<f64>,
    #[serde(default)]
    pub align_window_ns: Option<u64>,
    /// Requirement identity for a position-delta violation. Empty leaves the
    /// finding without a requirement id.
    #[serde(default)]
    pub requirement_id: String,
}

impl Default for CompareConfig {
    fn default() -> Self {
        Self {
            alignment: normalized_time(),
            max_position_delta: None,
            align_window_ns: None,
            requirement_id: String::new(),
        }
    }
}

fn normalized_time() -> String {
    "normalized_time".into()
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Finding {
    pub kind: String,
    pub severity: String,
    pub timestamp_ns: Option<i64>,
    pub subject: String,
    pub requirement_id: String,
    pub summary: String,
    pub evidence: Value,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Observation {
    pub subject: String,
    pub name: String,
    pub value: Value,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CheckReport {
    pub id: String,
    pub inputs: Vec<String>,
    pub assumptions: Vec<String>,
    pub applicability: String,
    pub applicability_reason: String,
    pub threshold_source: String,
    pub findings: Vec<Finding>,
    pub observations: Vec<Observation>,
    pub limitations: Vec<String>,
    pub reproduction: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Timing {
    pub wall_time_ms: u128,
    pub bytes_read: u64,
    pub max_chunk_request_bytes: usize,
    pub max_read_chunk_uncompressed_bytes: u64,
    pub chunks_read: u64,
    pub chunks_skipped: u64,
    pub chunk_filter_used: bool,
    pub messages_decoded: u64,
    pub file_bytes: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Report {
    pub schema: String,
    pub classification: String,
    pub tool_confirmed_physical_measurement: bool,
    pub robot_id: String,
    pub task_id: String,
    pub condition_id: String,
    pub recording_class: String,
    pub recording_sha256: String,
    pub config_sha256: String,
    pub evidence_sha256: String,
    pub exit_class: String,
    pub inspection: Inspection,
    pub fingerprints: serde_json::Map<String, Value>,
    pub checks: Vec<CheckReport>,
    pub timing: Timing,
    pub limits: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompareReport {
    pub schema: String,
    pub classification: String,
    pub tool_confirmed_physical_measurement: bool,
    pub task_id: String,
    pub condition_id: String,
    pub alignment: String,
    pub baseline_sha256: String,
    pub candidate_sha256: String,
    pub config_sha256: String,
    pub evidence_sha256: String,
    pub exit_class: String,
    pub findings: Vec<Finding>,
    pub observations: Vec<Observation>,
    pub limitations: Vec<String>,
    pub baseline: Report,
    pub candidate: Report,
}

pub fn load_config(path: &Path) -> Result<Config, RegError> {
    let bytes =
        std::fs::read(path).map_err(|err| RegError(format!("cannot read config: {err}")))?;
    let config: Config =
        serde_json::from_slice(&bytes).map_err(|err| RegError(format!("config json: {err}")))?;
    validate_config(&config)?;
    Ok(config)
}

pub fn validate_config(config: &Config) -> Result<(), RegError> {
    if config.schema != SCHEMA {
        return Err(RegError(format!(
            "unsupported config schema {}",
            config.schema
        )));
    }
    if config.robot_id.trim().is_empty() {
        return Err(RegError("robot_id is required".into()));
    }
    if !config.clock.domain.is_empty()
        && !matches!(
            config.clock.domain.as_str(),
            "log_time" | "publish_time" | "header_stamp"
        )
    {
        return Err(RegError(format!(
            "clock.domain {} is not log_time, publish_time, or header_stamp",
            config.clock.domain
        )));
    }
    if let Some(gravity) = &config.gravity {
        let norm = gravity
            .direction
            .iter()
            .map(|component| component * component)
            .sum::<f64>()
            .sqrt();
        if !norm.is_finite() || norm == 0.0 {
            return Err(RegError(
                "gravity.direction must be a finite non-zero vector".into(),
            ));
        }
    }
    let mut names = std::collections::BTreeSet::new();
    for joint in &config.joints {
        if joint.name.is_empty() || !names.insert(joint.name.clone()) {
            return Err(RegError(format!(
                "joint name {:?} is empty or duplicated",
                joint.name
            )));
        }
    }
    let use_requested = !config.dataset_use.intended_use.trim().is_empty();
    if !use_requested
        && (!config.dataset_use.required_topics.is_empty()
            || !config.dataset_use.required_evidence.is_empty())
    {
        return Err(RegError(
            "dataset_use.intended_use is required when topics or evidence are listed".into(),
        ));
    }
    if use_requested {
        for token in &config.dataset_use.required_evidence {
            if !matches!(
                token.as_str(),
                "joint_position"
                    | "joint_velocity"
                    | "joint_effort"
                    | "wrench"
                    | "camera_capture_timestamp"
                    | "outcome_label"
                    | "header_log_relationship"
            ) {
                return Err(RegError(format!(
                    "dataset_use.required_evidence token {token} is not recognized"
                )));
            }
        }
    }
    Ok(())
}

/// SHA-256 of the engineering-data import document, using that crate's field order.
/// The embedded `applicable` flag is not part of this hash and is not trusted.
pub fn local_limit_import_sha256(claim: &EffortClaim) -> Result<String, RegError> {
    #[derive(Serialize)]
    struct ImportView<'a> {
        schema: &'a str,
        project_id: &'a str,
        source_id: &'a str,
        source_revision: &'a str,
        rights_permitted_use: &'a str,
        component_identity: &'a str,
        quantity: &'a str,
        unit: &'a str,
        value: f64,
        uncertainty_note: &'a str,
        applicability_note: &'a str,
        conflicts: &'a [String],
        original_evidence_sha256: &'a str,
    }
    let view = ImportView {
        schema: "ed.local-limit-import/v1",
        project_id: &claim.project_id,
        source_id: &claim.source_id,
        source_revision: &claim.source_revision,
        rights_permitted_use: &claim.rights_permitted_use,
        component_identity: &claim.component_identity,
        quantity: &claim.quantity,
        unit: &claim.unit,
        value: claim.value,
        uncertainty_note: &claim.uncertainty_note,
        applicability_note: &claim.applicability_note,
        conflicts: &claim.conflicts,
        original_evidence_sha256: &claim.original_evidence_sha256,
    };
    sha256_bytes(&serde_json::to_vec(&view).map_err(|err| RegError(err.to_string()))?)
}

pub fn check_path(path: &Path, config: &Config) -> Result<Report, RegError> {
    validate_config(config)?;
    let started = Instant::now();
    let file_bytes = std::fs::metadata(path)
        .map_err(|err| RegError(format!("cannot stat {}: {err}", path.display())))?
        .len();
    let recording_sha256 = sha256_file(path)?;
    let config_sha256 =
        sha256_bytes(&serde_json::to_vec(config).map_err(|err| RegError(err.to_string()))?)?;
    let topics = checks::requested_topics(config);
    let read = read_path(path, &topics).map_err(|err| RegError(err.to_string()))?;
    let mut checks = run_checks(config, &read.inspection, &read.decoded, path);
    for check in &mut checks {
        sort_check(check);
    }
    let fingerprints = fingerprint_map(&read.decoded);
    let mut report = Report {
        schema: REPORT_SCHEMA.into(),
        classification: classification(),
        tool_confirmed_physical_measurement: false,
        robot_id: config.robot_id.clone(),
        task_id: config.task_id.clone(),
        condition_id: config.condition_id.clone(),
        recording_class: config.recording_class.clone(),
        recording_sha256,
        config_sha256,
        evidence_sha256: String::new(),
        exit_class: String::new(),
        inspection: read.inspection,
        fingerprints,
        checks,
        timing: timing_from(started.elapsed().as_millis(), file_bytes, &read.stats),
        limits: standard_limits(),
    };
    report.exit_class = exit_class(&report.checks, false);
    report.evidence_sha256 = evidence_hash(&report)?;
    Ok(report)
}

pub fn compare_paths(
    baseline: &Path,
    candidate: &Path,
    config: &Config,
) -> Result<CompareReport, RegError> {
    validate_config(config)?;
    let topics = checks::requested_topics(config);
    let baseline_read = read_path(baseline, &topics).map_err(|err| RegError(err.to_string()))?;
    let candidate_read = read_path(candidate, &topics).map_err(|err| RegError(err.to_string()))?;
    let baseline_report = check_path(baseline, config)?;
    let candidate_report = check_path(candidate, config)?;
    let (mut findings, mut observations, mut limitations) =
        checks::compare_reports(config, &baseline_report, &candidate_report);
    checks::attach_position_deltas(
        config,
        &baseline_read.decoded,
        &candidate_read.decoded,
        &mut findings,
        &mut observations,
        &mut limitations,
    );
    findings.sort_by(|left, right| {
        (&left.subject, left.timestamp_ns, &left.summary).cmp(&(
            &right.subject,
            right.timestamp_ns,
            &right.summary,
        ))
    });
    let mut report = CompareReport {
        schema: COMPARE_SCHEMA.into(),
        classification: classification(),
        tool_confirmed_physical_measurement: false,
        task_id: config.task_id.clone(),
        condition_id: config.condition_id.clone(),
        alignment: config.compare.alignment.clone(),
        baseline_sha256: baseline_report.recording_sha256.clone(),
        candidate_sha256: candidate_report.recording_sha256.clone(),
        config_sha256: baseline_report.config_sha256.clone(),
        evidence_sha256: String::new(),
        exit_class: compare_exit_class(&findings, &observations),
        findings,
        observations,
        limitations,
        baseline: baseline_report,
        candidate: candidate_report,
    };
    report.evidence_sha256 = sha256_bytes(
        &serde_json::to_vec(&json!({
            "baseline_sha256": report.baseline_sha256,
            "candidate_sha256": report.candidate_sha256,
            "config_sha256": report.config_sha256,
            "findings": report.findings,
            "observations": report.observations,
        }))
        .map_err(|err| RegError(err.to_string()))?,
    )?;
    Ok(report)
}

pub fn exit_status(checks: &[CheckReport], strict: bool) -> u8 {
    if checks.iter().any(|check| {
        check.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                || finding.kind == "independently_confirmed_failure"
        })
    }) {
        return 3;
    }
    if strict
        && checks.iter().any(|check| {
            check.applicability == "unavailable" || check.applicability == "inconclusive"
        })
    {
        return 5;
    }
    0
}

/// Align the serialized check report with the exit policy requested by the CLI.
/// `check_path` stores the ordinary classification; a strict invocation must not
/// persist that classification when an unavailable or inconclusive check made
/// the command exit with status 5.
pub fn finalize_cli_report(report: &mut Report, strict: bool) -> u8 {
    let code = exit_status(&report.checks, strict);
    report.exit_class = exit_class(&report.checks, strict);
    code
}

pub fn compare_exit_status(report: &CompareReport, strict: bool) -> u8 {
    if report.findings.iter().any(|finding| {
        finding.kind == "requirement_violation" || finding.kind == "independently_confirmed_failure"
    }) {
        return 3;
    }
    if strict
        && (report
            .limitations
            .iter()
            .any(|item| item.contains("inconclusive"))
            || report.observations.iter().any(|item| {
                item.name == "comparison_withheld"
                    && (item
                        .value
                        .get("baseline_applicability")
                        .and_then(|value| value.as_str())
                        == Some("unavailable")
                        || item
                            .value
                            .get("candidate_applicability")
                            .and_then(|value| value.as_str())
                            == Some("unavailable"))
            }))
    {
        return 5;
    }
    0
}

fn exit_class(checks: &[CheckReport], strict: bool) -> String {
    match exit_status(checks, strict) {
        3 => "requirement_violation".into(),
        5 => "strict_inconclusive".into(),
        _ if checks
            .iter()
            .any(|check| check.applicability == "inconclusive") =>
        {
            "checks_incomplete".into()
        }
        _ => "completed_no_requirement_violation".into(),
    }
}

fn comparison_was_inconclusive(observations: &[Observation]) -> bool {
    observations.iter().any(|item| {
        item.name == "comparison_withheld"
            && (item
                .value
                .get("baseline_applicability")
                .and_then(|value| value.as_str())
                == Some("inconclusive")
                || item
                    .value
                    .get("candidate_applicability")
                    .and_then(|value| value.as_str())
                    == Some("inconclusive"))
    })
}

fn compare_exit_class(findings: &[Finding], observations: &[Observation]) -> String {
    if findings.iter().any(|finding| {
        finding.kind == "requirement_violation" || finding.kind == "independently_confirmed_failure"
    }) {
        "requirement_violation".into()
    } else if comparison_was_inconclusive(observations) {
        "comparison_incomplete".into()
    } else {
        "completed_no_requirement_violation".into()
    }
}

fn classification() -> String {
    "OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED; NOT_A_PHYSICAL_MEASUREMENT"
        .into()
}

fn standard_limits() -> Vec<String> {
    vec![
        "Offline check of a recording. It does not command the robot.".into(),
        "Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.".into(),
        "This tool did not witness the robot. recording_class is a declaration, not a measurement.".into(),
        "Force direction, actuator effort semantics, and physical applicability come from the config. A topic name is not that evidence.".into(),
        "Image, point-cloud, laser, and camera-info payloads are not decoded and are not retained.".into(),
        "A time gap is not a proven dropped sensor message. These message types do not carry a sensor sequence.".into(),
        "Repeated joint targets without a command id are not replay attacks.".into(),
    ]
}

fn timing_from(wall_time_ms: u128, file_bytes: u64, stats: &ReadStats) -> Timing {
    Timing {
        wall_time_ms,
        bytes_read: stats.bytes_read,
        max_chunk_request_bytes: stats.max_chunk_request_bytes,
        max_read_chunk_uncompressed_bytes: stats.max_read_chunk_uncompressed_bytes,
        chunks_read: stats.chunks_read,
        chunks_skipped: stats.chunks_skipped,
        chunk_filter_used: stats.chunk_filter_used,
        messages_decoded: stats.messages_decoded,
        file_bytes,
    }
}

fn fingerprint_map(
    decoded: &realityos_ros2::native::DecodedRecording,
) -> serde_json::Map<String, Value> {
    let mut topics = std::collections::BTreeSet::new();
    for sample in &decoded.joints {
        topics.insert(sample.topic.clone());
    }
    let mut pose_topics = std::collections::BTreeSet::new();
    for sample in &decoded.poses {
        pose_topics.insert(sample.topic.clone());
    }
    let mut map = serde_json::Map::new();
    for topic in topics {
        let samples: Vec<_> = decoded
            .joints
            .iter()
            .filter(|sample| sample.topic == topic)
            .cloned()
            .collect();
        map.insert(topic, json!(joint_position_fingerprint(&samples)));
    }
    for topic in pose_topics {
        let samples: Vec<_> = decoded
            .poses
            .iter()
            .filter(|sample| sample.topic == topic)
            .cloned()
            .collect();
        map.insert(topic, json!(pose_array_fingerprint(&samples)));
    }
    map
}

fn sort_check(check: &mut CheckReport) {
    check.findings.sort_by(|left, right| {
        (&left.subject, left.timestamp_ns, &left.kind, &left.summary).cmp(&(
            &right.subject,
            right.timestamp_ns,
            &right.kind,
            &right.summary,
        ))
    });
    check
        .observations
        .sort_by(|left, right| (&left.subject, &left.name).cmp(&(&right.subject, &right.name)));
}

fn evidence_hash(report: &Report) -> Result<String, RegError> {
    let body = json!({
        "recording_sha256": report.recording_sha256,
        "config_sha256": report.config_sha256,
        "checks": report.checks,
        "fingerprints": report.fingerprints,
    });
    sha256_bytes(&serde_json::to_vec(&body).map_err(|err| RegError(err.to_string()))?)
}

pub fn sha256_file(path: &Path) -> Result<String, RegError> {
    let mut file = File::open(path)
        .map_err(|err| RegError(format!("cannot hash {}: {err}", path.display())))?;
    let mut hasher = Sha256::new();
    let mut buffer = vec![0u8; 64 * 1024];
    loop {
        let n = file
            .read(&mut buffer)
            .map_err(|err| RegError(format!("cannot hash {}: {err}", path.display())))?;
        if n == 0 {
            break;
        }
        hasher.update(&buffer[..n]);
    }
    Ok(hex::encode(hasher.finalize()))
}

fn sha256_bytes(bytes: &[u8]) -> Result<String, RegError> {
    Ok(hex::encode(Sha256::digest(bytes)))
}

pub fn render_markdown(report: &Report) -> String {
    let mut text = format!(
        "# Regression check\n\n**Classification:** `{classification}`\n\nRobot `{robot}`, task `{task}`, condition `{condition}`, declared class `{class}`.\n\nThis tool confirmed a physical measurement: `false`.\n\nExit class: `{exit}`.\n\n",
        classification = report.classification,
        robot = report.robot_id,
        task = if report.task_id.is_empty() { "unset" } else { &report.task_id },
        condition = if report.condition_id.is_empty() { "unset" } else { &report.condition_id },
        class = if report.recording_class.is_empty() { "unset" } else { &report.recording_class },
        exit = report.exit_class,
    );
    if report.exit_class == "checks_incomplete" {
        text.push_str(
            "At least one check is inconclusive. This exit class is not a completed check and not a requirement violation.\n\n",
        );
    } else if report.exit_class == "strict_inconclusive" {
        text.push_str(
            "Strict mode withheld completion because at least one check is unavailable or inconclusive. This is not a completed check and not a requirement violation.\n\n",
        );
    }
    text.push_str("## Recording\n\n");
    text.push_str(&format!(
        "- SHA-256: `{}`\n- Config SHA-256: `{}`\n- Evidence SHA-256: `{}`\n- Profile `{}`, library `{}`\n- Duration ns: `{}`\n- Chunks: {}, compression `{}`, chunk filter used: {}\n- Bytes read from chunks or linear scan: {}, file bytes: {}\n- Max chunk request: {} bytes, max uncompressed chunk selected for read: {} bytes\n- Wall time: {} ms, messages decoded: {}\n\n",
        report.recording_sha256,
        report.config_sha256,
        report.evidence_sha256,
        report.inspection.profile,
        report.inspection.library,
        report.inspection.duration_ns.map(|value| value.to_string()).unwrap_or_else(|| "unavailable".into()),
        report.inspection.chunk_count,
        report.inspection.compression.join(","),
        report.timing.chunk_filter_used,
        report.timing.bytes_read,
        report.timing.file_bytes,
        report.timing.max_chunk_request_bytes,
        report.timing.max_read_chunk_uncompressed_bytes,
        report.timing.wall_time_ms,
        report.timing.messages_decoded,
    ));
    text.push_str("## Channels\n\n| Topic | Schema | Messages | Support |\n|---|---|---|---|\n");
    for channel in &report.inspection.channels {
        text.push_str(&format!(
            "| `{}` | `{}` | {} | {} |\n",
            channel.topic,
            channel.schema_name,
            channel
                .message_count
                .map(|count| count.to_string())
                .unwrap_or_else(|| "unknown".into()),
            channel.support.status
        ));
        if !channel.support.unsupported_fields.is_empty() {
            text.push_str(&format!(
                "\nUnsupported fields on `{}`: {}.\n\n",
                channel.topic,
                channel.support.unsupported_fields.join(", ")
            ));
        }
    }
    text.push('\n');
    for check in &report.checks {
        text.push_str(&format!("## {}\n\n", check.id));
        text.push_str("Inputs:\n\n");
        for input in &check.inputs {
            text.push_str(&format!("- {input}\n"));
        }
        text.push_str("\nAssumptions:\n\n");
        for assumption in &check.assumptions {
            text.push_str(&format!("- {assumption}\n"));
        }
        text.push_str(&format!(
            "\nApplicability: `{}`. {}\n\nThreshold source: {}.\n\n",
            check.applicability, check.applicability_reason, check.threshold_source
        ));
        if check.findings.is_empty() {
            text.push_str("No findings.\n\n");
        } else {
            text.push_str(
                "| Kind | Requirement | Severity | Subject | Time | Summary |\n|---|---|---|---|---|---|\n",
            );
            for finding in &check.findings {
                text.push_str(&format!(
                    "| `{}` | `{}` | {} | `{}` | {} | {} |\n",
                    finding.kind,
                    finding.requirement_id,
                    finding.severity,
                    finding.subject,
                    finding
                        .timestamp_ns
                        .map(|time| time.to_string())
                        .unwrap_or_else(|| "-".into()),
                    finding.summary.replace('|', "/")
                ));
            }
            text.push('\n');
        }
        if !check.observations.is_empty() {
            text.push_str("Observations:\n\n");
            for observation in &check.observations {
                text.push_str(&format!(
                    "- `{}` `{}`: {}\n",
                    observation.subject, observation.name, observation.value
                ));
            }
            text.push('\n');
        }
        text.push_str("Limitations:\n\n");
        for limitation in &check.limitations {
            text.push_str(&format!("- {limitation}\n"));
        }
        text.push_str(&format!(
            "\nReproduction: `{reproduction}`\n\n",
            reproduction = check.reproduction
        ));
    }
    text.push_str("## Limits\n\n");
    for limit in &report.limits {
        text.push_str(&format!("- {limit}\n"));
    }
    text.push_str("\nExit code 0 means no requirement violation or confirmed failure was found. Exit class `checks_incomplete` means at least one check is inconclusive, so that code is not a completed check. Exit 3 means a requirement violation or confirmed failure is present. Exit 4 is a tool error. Exit 5 with `--strict` means a requested check was unavailable or inconclusive. An anomaly does not by itself change the exit class.\n");
    text
}

pub fn render_compare_markdown(report: &CompareReport) -> String {
    let mut text = format!(
        "# Regression comparison\n\n**Classification:** `{classification}`\n\nTask `{task}`, condition `{condition}`, alignment `{alignment}`.\n\nExit class: `{exit}`.\n\nBaseline SHA-256 `{baseline}`. Candidate SHA-256 `{candidate}`. Evidence SHA-256 `{evidence}`.\n\nThis comparison uses one config for both recordings. It does not prove the recordings are the same task; that identity is the config's task and condition.\n\n",
        classification = report.classification,
        task = report.task_id,
        condition = report.condition_id,
        alignment = report.alignment,
        exit = report.exit_class,
        baseline = report.baseline_sha256,
        candidate = report.candidate_sha256,
        evidence = report.evidence_sha256,
    );
    if report.findings.is_empty() {
        if comparison_was_inconclusive(&report.observations) {
            text.push_str(
                "No comparison findings. A check listed below was not a completed regression, so this is not a pass.\n\n",
            );
        } else {
            text.push_str("No comparison findings.\n\n");
        }
    } else {
        text.push_str("| Kind | Requirement | Subject | Time | Summary |\n|---|---|---|---|---|\n");
        for finding in &report.findings {
            text.push_str(&format!(
                "| `{}` | `{}` | `{}` | {} | {} |\n",
                finding.kind,
                finding.requirement_id,
                finding.subject,
                finding
                    .timestamp_ns
                    .map(|time| time.to_string())
                    .unwrap_or_else(|| "-".into()),
                finding.summary.replace('|', "/")
            ));
        }
        text.push('\n');
    }
    for observation in &report.observations {
        text.push_str(&format!(
            "- `{}` `{}`: {}\n",
            observation.subject, observation.name, observation.value
        ));
    }
    text.push_str("\n## Limitations\n\n");
    for limitation in &report.limitations {
        text.push_str(&format!("- {limitation}\n"));
    }
    text
}

#[cfg(test)]
mod exit_tests {
    use super::*;

    fn finding(kind: &str) -> Finding {
        Finding {
            kind: kind.into(),
            severity: "fail".into(),
            timestamp_ns: Some(10),
            subject: "joint".into(),
            requirement_id: "req".into(),
            summary: kind.into(),
            evidence: json!({}),
        }
    }

    fn check(applicability: &str, findings: Vec<Finding>) -> CheckReport {
        CheckReport {
            id: "actuator_motion".into(),
            inputs: Vec::new(),
            assumptions: Vec::new(),
            applicability: applicability.into(),
            applicability_reason: "test".into(),
            threshold_source: "test".into(),
            findings,
            observations: Vec::new(),
            limitations: Vec::new(),
            reproduction: "test".into(),
        }
    }

    fn compare(findings: Vec<Finding>, limitations: Vec<&str>) -> CompareReport {
        let empty = Report {
            schema: String::new(),
            classification: String::new(),
            tool_confirmed_physical_measurement: false,
            robot_id: String::new(),
            task_id: String::new(),
            condition_id: String::new(),
            recording_class: String::new(),
            recording_sha256: String::new(),
            config_sha256: String::new(),
            evidence_sha256: String::new(),
            exit_class: String::new(),
            inspection: realityos_ros2::native::Inspection {
                profile: String::new(),
                library: String::new(),
                summary_present: false,
                start_time_ns: None,
                end_time_ns: None,
                duration_ns: None,
                message_count: None,
                chunk_count: 0,
                compression: Vec::new(),
                max_uncompressed_chunk_bytes: 0,
                max_compressed_chunk_bytes: 0,
                channels: Vec::new(),
                notes: Vec::new(),
                header_clocks: Vec::new(),
            },
            fingerprints: serde_json::Map::new(),
            checks: Vec::new(),
            timing: Timing {
                wall_time_ms: 0,
                bytes_read: 0,
                max_chunk_request_bytes: 0,
                max_read_chunk_uncompressed_bytes: 0,
                chunks_read: 0,
                chunks_skipped: 0,
                chunk_filter_used: false,
                messages_decoded: 0,
                file_bytes: 0,
            },
            limits: Vec::new(),
        };
        CompareReport {
            schema: String::new(),
            classification: String::new(),
            tool_confirmed_physical_measurement: false,
            task_id: String::new(),
            condition_id: String::new(),
            alignment: String::new(),
            baseline_sha256: String::new(),
            candidate_sha256: String::new(),
            config_sha256: String::new(),
            evidence_sha256: String::new(),
            exit_class: String::new(),
            findings,
            observations: Vec::new(),
            limitations: limitations.into_iter().map(str::to_string).collect(),
            baseline: empty.clone(),
            candidate: empty,
        }
    }

    #[test]
    fn exit_classes_separate_violations_anomalies_and_unsupported_checks() {
        let anomaly = check("applicable", vec![finding("anomaly")]);
        assert_eq!(exit_status(&[anomaly], true), 0);
        let suspected = check("applicable", vec![finding("suspected_cause")]);
        assert_eq!(exit_status(&[suspected], false), 0);
        let violation = check("unavailable", vec![finding("requirement_violation")]);
        assert_eq!(exit_status(&[violation], false), 3);
        let confirmed = check(
            "applicable",
            vec![finding("independently_confirmed_failure")],
        );
        assert_eq!(exit_status(&[confirmed], false), 3);
        let unsupported = check("unavailable", Vec::new());
        assert_eq!(exit_status(std::slice::from_ref(&unsupported), false), 0);
        assert_eq!(exit_status(&[unsupported], true), 5);
        assert_eq!(
            compare_exit_status(
                &compare(
                    vec![finding("requirement_violation")],
                    vec!["numeric position comparison is inconclusive"]
                ),
                true
            ),
            3
        );
        assert_eq!(
            compare_exit_status(
                &compare(
                    Vec::new(),
                    vec!["numeric position comparison is inconclusive"]
                ),
                true
            ),
            5
        );
        assert_eq!(
            compare_exit_status(
                &compare(
                    Vec::new(),
                    vec!["numeric position comparison is inconclusive"]
                ),
                false
            ),
            0
        );
    }

    #[test]
    fn strict_report_class_matches_the_withheld_exit_status() {
        let mut report = compare(Vec::new(), Vec::new()).baseline;
        report.checks = vec![check("unavailable", Vec::new())];
        report.exit_class = exit_class(&report.checks, false);

        assert_eq!(report.exit_class, "completed_no_requirement_violation");
        assert_eq!(finalize_cli_report(&mut report, true), 5);
        assert_eq!(report.exit_class, "strict_inconclusive");
        assert!(render_markdown(&report).contains("Strict mode withheld completion"));
    }

    #[test]
    fn an_empty_comparison_with_a_withheld_check_is_not_called_a_pass() {
        let mut report = compare(Vec::new(), Vec::new());
        report.observations.push(Observation {
            subject: "actuator_motion".into(),
            name: "comparison_withheld".into(),
            value: json!({
                "baseline_applicability": "applicable",
                "candidate_applicability": "inconclusive",
            }),
        });
        let text = render_compare_markdown(&report);
        assert!(text.contains("not a pass"));
        assert!(text.contains("comparison_withheld"));
        let clean = render_compare_markdown(&compare(Vec::new(), Vec::new()));
        assert!(clean.contains("No comparison findings."));
        assert!(!clean.contains("not a pass"));
    }

    #[test]
    fn a_withheld_comparison_is_not_stored_as_completed() {
        let findings = Vec::new();
        let withheld = vec![Observation {
            subject: "actuator_motion".into(),
            name: "comparison_withheld".into(),
            value: json!({
                "baseline_applicability": "applicable",
                "candidate_applicability": "inconclusive",
            }),
        }];
        assert_eq!(
            compare_exit_class(&findings, &withheld),
            "comparison_incomplete"
        );
        let unconfigured = vec![Observation {
            subject: "contact_grasp".into(),
            name: "comparison_withheld".into(),
            value: json!({
                "baseline_applicability": "unavailable",
                "candidate_applicability": "unavailable",
            }),
        }];
        assert_eq!(
            compare_exit_class(&findings, &unconfigured),
            "completed_no_requirement_violation"
        );
        let violation = vec![finding("requirement_violation")];
        assert_eq!(
            compare_exit_class(&violation, &withheld),
            "requirement_violation"
        );
        assert_eq!(
            compare_exit_class(&findings, &[]),
            "completed_no_requirement_violation"
        );
        let mut report = compare(
            Vec::new(),
            vec!["A check that was not configured was not compared."],
        );
        report.observations = unconfigured;
        assert_eq!(compare_exit_status(&report, false), 0);
        assert_eq!(compare_exit_status(&report, true), 5);
        assert!(report
            .limitations
            .iter()
            .all(|item| !item.contains("inconclusive")));
    }

    #[test]
    fn the_human_report_names_the_requirement_and_the_check_inputs() {
        let mut report = compare(Vec::new(), Vec::new()).baseline;
        let mut motion = check("applicable", vec![finding("requirement_violation")]);
        motion.inputs = vec!["joint position".into()];
        motion.assumptions = vec!["the configured unit is rad".into()];
        report.checks = vec![motion];
        let text = render_markdown(&report);
        assert!(text.contains("## actuator_motion"));
        assert!(text.contains("- joint position"));
        assert!(text.contains("- the configured unit is rad"));
        assert!(text.contains("| `requirement_violation` | `req` |"));
    }

    #[test]
    fn an_inconclusive_check_is_not_stored_as_completed() {
        let checks = vec![
            check("inconclusive", Vec::new()),
            check("applicable", Vec::new()),
        ];
        assert_eq!(exit_class(&checks, false), "checks_incomplete");
        assert_eq!(exit_status(&checks, false), 0);
        assert_eq!(exit_status(&checks, true), 5);
        let violation = vec![check(
            "inconclusive",
            vec![finding("requirement_violation")],
        )];
        assert_eq!(exit_class(&violation, false), "requirement_violation");
        let done = vec![check("applicable", Vec::new())];
        assert_eq!(
            exit_class(&done, false),
            "completed_no_requirement_violation"
        );
        let unconfigured = vec![
            check("unavailable", Vec::new()),
            check("applicable", Vec::new()),
        ];
        assert_eq!(
            exit_class(&unconfigured, false),
            "completed_no_requirement_violation"
        );
        assert_eq!(exit_status(&unconfigured, true), 5);
        let mut report = compare(Vec::new(), Vec::new()).baseline;
        report.exit_class = exit_class(&checks, false);
        report.checks = checks;
        let text = render_markdown(&report);
        assert!(text.contains("checks_incomplete"));
        assert!(text.contains("not a completed check"));
        assert!(!text.contains("the check finished"));
    }
}
