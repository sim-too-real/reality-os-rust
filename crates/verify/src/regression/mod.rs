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
pub const REPORT_SCHEMA: &str = "realityos.regression_report/v2";
pub const COMPARE_SCHEMA: &str = "realityos.regression_compare/v2";
const REPORT_FINGERPRINT_SCOPE: &[&str] = &[
    "schema",
    "classification",
    "tool_confirmed_physical_measurement",
    "robot_id",
    "task_id",
    "condition_id",
    "recording_class",
    "config_sha256",
    "exit_class",
    "inspection.profile",
    "inspection.library",
    "inspection.summary_present",
    "inspection.start_time_ns",
    "inspection.end_time_ns",
    "inspection.duration_ns",
    "inspection.message_count",
    "inspection.chunk_count",
    "inspection.max_uncompressed_chunk_bytes",
    "inspection.max_compressed_chunk_bytes",
    "inspection.channels",
    "inspection.header_clocks",
    "inspection.compression",
    "inspection.notes",
    "fingerprints",
    "checks",
    "limits",
    "fingerprint_scope",
];
const COMPARE_FINGERPRINT_SCOPE: &[&str] = &[
    "schema",
    "classification",
    "tool_confirmed_physical_measurement",
    "task_id",
    "condition_id",
    "alignment",
    "config_sha256",
    "exit_class",
    "baseline.evidence_sha256",
    "candidate.evidence_sha256",
    "findings",
    "observations",
    "limitations",
    "fingerprint_scope",
];

fn report_fingerprint_scope() -> Vec<String> {
    REPORT_FINGERPRINT_SCOPE
        .iter()
        .map(|field| (*field).to_string())
        .collect()
}

fn compare_fingerprint_scope() -> Vec<String> {
    COMPARE_FINGERPRINT_SCOPE
        .iter()
        .map(|field| (*field).to_string())
        .collect()
}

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
    /// Fields covered by `evidence_sha256`. Raw source bytes and run timing are separate.
    #[serde(default = "report_fingerprint_scope")]
    pub fingerprint_scope: Vec<String>,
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
    /// Fields covered by the comparison `evidence_sha256`.
    #[serde(default = "compare_fingerprint_scope")]
    pub fingerprint_scope: Vec<String>,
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
        fingerprint_scope: report_fingerprint_scope(),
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
        fingerprint_scope: compare_fingerprint_scope(),
        exit_class: compare_exit_class(&findings, &observations),
        findings,
        observations,
        limitations,
        baseline: baseline_report,
        candidate: candidate_report,
    };
    report.evidence_sha256 = compare_evidence_hash(&report)?;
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
    sort_findings(&mut check.findings);
    check.observations.sort_by(|left, right| {
        (
            &left.subject,
            &left.name,
            canonical_json_string(&left.value),
        )
            .cmp(&(
                &right.subject,
                &right.name,
                canonical_json_string(&right.value),
            ))
    });
}

fn sort_findings(findings: &mut [Finding]) {
    findings.sort_by(|left, right| {
        (
            &left.subject,
            left.timestamp_ns,
            &left.kind,
            &left.requirement_id,
            &left.summary,
            &left.severity,
        )
            .cmp(&(
                &right.subject,
                right.timestamp_ns,
                &right.kind,
                &right.requirement_id,
                &right.summary,
                &right.severity,
            ))
            .then_with(|| {
                canonical_json_string(&left.evidence).cmp(&canonical_json_string(&right.evidence))
            })
    });
}

fn evidence_hash(report: &Report) -> Result<String, RegError> {
    let mut inspection = report.inspection.clone();
    inspection.channels.sort_by(|left, right| {
        (
            &left.topic,
            &left.schema_name,
            &left.schema_encoding,
            &left.message_encoding,
            left.id,
        )
            .cmp(&(
                &right.topic,
                &right.schema_name,
                &right.schema_encoding,
                &right.message_encoding,
                right.id,
            ))
    });
    for channel in &mut inspection.channels {
        channel.support.unsupported_fields.sort();
        channel.support.notes.sort();
    }
    inspection.header_clocks.sort_by(|left, right| {
        (
            &left.topic,
            &left.schema_name,
            left.header_reads,
            left.header_unreadable,
            &left.frame_id,
            left.min_header_minus_log_ns,
            left.median_header_minus_log_ns,
            left.max_header_minus_log_ns,
            &left.note,
        )
            .cmp(&(
                &right.topic,
                &right.schema_name,
                right.header_reads,
                right.header_unreadable,
                &right.frame_id,
                right.min_header_minus_log_ns,
                right.median_header_minus_log_ns,
                right.max_header_minus_log_ns,
                &right.note,
            ))
    });
    inspection.compression.sort();
    inspection.notes.sort();

    let mut checks = report.checks.clone();
    for check in &mut checks {
        sort_check(check);
        check.inputs.sort();
        check.assumptions.sort();
        check.limitations.sort();
    }
    checks.sort_by_key(|check| canonical_json_string(&json!(check)));
    let mut limits = report.limits.clone();
    limits.sort();

    // `recording_sha256` identifies the exact source bytes and `timing` records
    // this invocation. Neither belongs in the semantic fingerprint: two
    // equivalent MCAP reconstructions can differ in summary bytes and runtime.
    let body = json!({
        "schema": report.schema,
        "classification": report.classification,
        "tool_confirmed_physical_measurement": report.tool_confirmed_physical_measurement,
        "robot_id": report.robot_id,
        "task_id": report.task_id,
        "condition_id": report.condition_id,
        "recording_class": report.recording_class,
        "config_sha256": report.config_sha256,
        "exit_class": report.exit_class,
        "inspection": inspection,
        "fingerprints": report.fingerprints,
        "checks": checks,
        "limits": limits,
        "fingerprint_scope": report.fingerprint_scope,
    });
    canonical_json_sha256(body)
}

pub(crate) fn verify_evidence_fingerprint(report: &Report) -> Result<(), String> {
    let expected = evidence_hash(report).map_err(|error| error.to_string())?;
    if expected != report.evidence_sha256 {
        return Err(format!(
            "MCAP regression report evidence_sha256 mismatch: expected {expected}, found {}",
            report.evidence_sha256
        ));
    }
    Ok(())
}

fn compare_evidence_hash(report: &CompareReport) -> Result<String, RegError> {
    let baseline_evidence_sha256 = evidence_hash(&report.baseline)?;
    let candidate_evidence_sha256 = evidence_hash(&report.candidate)?;
    let mut findings = report.findings.clone();
    sort_findings(&mut findings);
    let mut observations = report.observations.clone();
    observations.sort_by(|left, right| {
        (
            &left.subject,
            &left.name,
            canonical_json_string(&left.value),
        )
            .cmp(&(
                &right.subject,
                &right.name,
                canonical_json_string(&right.value),
            ))
    });
    let mut limitations = report.limitations.clone();
    limitations.sort();

    // Exact baseline and candidate file identities remain in their dedicated
    // SHA-256 fields. This digest binds the comparison to each semantic report.
    let body = json!({
        "schema": report.schema,
        "classification": report.classification,
        "tool_confirmed_physical_measurement": report.tool_confirmed_physical_measurement,
        "task_id": report.task_id,
        "condition_id": report.condition_id,
        "alignment": report.alignment,
        "config_sha256": report.config_sha256,
        "exit_class": report.exit_class,
        "baseline_evidence_sha256": baseline_evidence_sha256,
        "candidate_evidence_sha256": candidate_evidence_sha256,
        "findings": findings,
        "observations": observations,
        "limitations": limitations,
        "fingerprint_scope": report.fingerprint_scope,
    });
    canonical_json_sha256(body)
}

fn canonical_json_value(value: Value) -> Value {
    match value {
        Value::Array(values) => {
            Value::Array(values.into_iter().map(canonical_json_value).collect())
        }
        Value::Object(object) => {
            let mut entries = object.into_iter().collect::<Vec<_>>();
            entries.sort_by(|left, right| left.0.cmp(&right.0));
            let mut sorted = serde_json::Map::new();
            for (key, value) in entries {
                sorted.insert(key, canonical_json_value(value));
            }
            Value::Object(sorted)
        }
        value => value,
    }
}

fn canonical_json_string(value: &Value) -> String {
    serde_json::to_string(&canonical_json_value(value.clone()))
        .expect("serde_json::Value always serializes")
}

fn canonical_json_sha256(value: Value) -> Result<String, RegError> {
    let canonical = canonical_json_value(value);
    sha256_bytes(&serde_json::to_vec(&canonical).map_err(|err| RegError(err.to_string()))?)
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
        "- Recording SHA-256 (source bytes): `{}`\n- Config SHA-256: `{}`\n- Evidence SHA-256 (canonical semantic report fingerprint): `{}`\n- Fingerprint scope: the JSON `fingerprint_scope` field\n- Profile `{}`, library `{}`\n- Duration ns: `{}`\n- Chunks: {}, compression `{}`, chunk filter used: {}\n- Bytes read from chunks or linear scan: {}, file bytes: {}\n- Max chunk request: {} bytes, max uncompressed chunk selected for read: {} bytes\n- Wall time: {} ms, messages decoded: {}\n\n",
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
    text.push_str(
        "`evidence_sha256` excludes the raw recording hash and invocation timing. It fingerprints declared report fields; it does not prove source authenticity or physical truth.\n\n",
    );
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
        "# Regression comparison\n\n**Classification:** `{classification}`\n\nTask `{task}`, condition `{condition}`, alignment `{alignment}`.\n\nExit class: `{exit}`.\n\nBaseline recording SHA-256 `{baseline}`. Candidate recording SHA-256 `{candidate}`. Evidence SHA-256 (canonical semantic comparison fingerprint) `{evidence}`. Scope is listed in JSON `fingerprint_scope`.\n\nThis comparison uses one config for both recordings. It does not prove the recordings are the same task; that identity is the config's task and condition. A fingerprint checks declared report consistency; it does not establish source authenticity or physical truth.\n\n",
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

    pub(super) fn compare(findings: Vec<Finding>, limitations: Vec<&str>) -> CompareReport {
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
            fingerprint_scope: report_fingerprint_scope(),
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
            fingerprint_scope: compare_fingerprint_scope(),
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

#[cfg(test)]
mod evidence_fingerprint_tests {
    use super::*;
    use realityos_ros2::native::{ChannelInspection, ChannelSupport, HeaderClockSummary};

    fn channel(id: u16, topic: &str) -> ChannelInspection {
        ChannelInspection {
            id,
            topic: topic.into(),
            schema_name: "example/Signal".into(),
            schema_encoding: "ros2msg".into(),
            message_encoding: "cdr".into(),
            message_count: Some(1),
            schema_text_bytes: 12,
            support: ChannelSupport {
                status: "decoded".into(),
                kind: Some("signal".into()),
                unsupported_fields: Vec::new(),
                notes: Vec::new(),
            },
        }
    }

    fn header_clock(topic: &str, median_ns: i64) -> HeaderClockSummary {
        HeaderClockSummary {
            topic: topic.into(),
            schema_name: "example/Signal".into(),
            header_reads: 1,
            header_unreadable: 0,
            frame_id: "sensor_frame".into(),
            min_header_minus_log_ns: Some(median_ns),
            median_header_minus_log_ns: Some(median_ns),
            max_header_minus_log_ns: Some(median_ns),
            note: "header is not verified capture time".into(),
        }
    }

    fn report() -> Report {
        let mut report = super::exit_tests::compare(Vec::new(), Vec::new()).baseline;
        report.schema = REPORT_SCHEMA.into();
        report.classification = "offline_recorded_data_check".into();
        report.robot_id = "robot-a".into();
        report.task_id = "task-a".into();
        report.condition_id = "condition-a".into();
        report.recording_class = "recorded".into();
        report.recording_sha256 = "11".repeat(32);
        report.config_sha256 = "22".repeat(32);
        report.exit_class = "checks_incomplete".into();
        report.inspection.channels = vec![channel(1, "/joint_states"), channel(2, "/camera")];
        report.inspection.compression = vec!["zstd".into(), "lz4".into()];
        report.inspection.notes = vec!["summary note b".into(), "summary note a".into()];
        report.inspection.header_clocks = vec![
            header_clock("/joint_states", -10),
            header_clock("/camera", -20),
        ];
        report.fingerprints = json!({"/joint_states": {"sample_count": 1}})
            .as_object()
            .expect("fingerprint map")
            .clone();
        report.limits = vec!["not physical validation".into()];
        report
    }

    fn compare_report() -> CompareReport {
        let mut baseline = report();
        baseline.evidence_sha256 = evidence_hash(&baseline).expect("baseline fingerprint");
        let mut candidate = report();
        candidate.condition_id = "candidate".into();
        candidate.evidence_sha256 = evidence_hash(&candidate).expect("candidate fingerprint");
        let mut comparison = super::exit_tests::compare(Vec::new(), Vec::new());
        comparison.schema = COMPARE_SCHEMA.into();
        comparison.classification = "offline_recorded_data_comparison".into();
        comparison.task_id = "task-a".into();
        comparison.condition_id = "condition-a".into();
        comparison.alignment = "same_task_condition".into();
        comparison.baseline_sha256 = baseline.recording_sha256.clone();
        comparison.candidate_sha256 = candidate.recording_sha256.clone();
        comparison.config_sha256 = baseline.config_sha256.clone();
        comparison.exit_class = "checks_incomplete".into();
        comparison.limitations = vec!["not physical validation".into()];
        comparison.baseline = baseline;
        comparison.candidate = candidate;
        comparison
    }

    fn check_report(summary: &str) -> CheckReport {
        CheckReport {
            id: "joint_position_limit".into(),
            inputs: vec!["/joint_states".into()],
            assumptions: vec!["configured units are correct".into()],
            applicability: "applicable".into(),
            applicability_reason: "the configured joint was present".into(),
            threshold_source: "operator configuration".into(),
            findings: vec![Finding {
                kind: "requirement_violation".into(),
                severity: "fail".into(),
                timestamp_ns: Some(10),
                subject: "joint-1".into(),
                requirement_id: "joint-1-upper-limit".into(),
                summary: summary.into(),
                evidence: json!({"position_rad": 1.2}),
            }],
            observations: Vec::new(),
            limitations: Vec::new(),
            reproduction: "realityos-shadow check RECORDING --config CONFIG".into(),
        }
    }

    #[test]
    fn semantic_fingerprint_covers_header_clock_observations() {
        let original = report();
        let mut changed = report();
        changed.inspection.header_clocks[1].median_header_minus_log_ns = Some(-21);

        assert_ne!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&changed).expect("changed fingerprint")
        );
    }

    #[test]
    fn semantic_fingerprint_is_distinct_from_recording_bytes_and_run_timing() {
        let original = report();
        let mut reconstructed = report();
        reconstructed.recording_sha256 = "33".repeat(32);
        reconstructed.timing.wall_time_ms = 92;
        reconstructed.timing.bytes_read = 8192;
        reconstructed.timing.file_bytes = 2048;

        assert_ne!(original.recording_sha256, reconstructed.recording_sha256);
        assert_eq!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&reconstructed).expect("reconstructed fingerprint")
        );
    }

    #[test]
    fn semantic_fingerprint_ignores_summary_collection_order() {
        let original = report();
        let mut reordered = report();
        reordered.inspection.channels.reverse();
        reordered.inspection.header_clocks.reverse();
        reordered.inspection.compression.reverse();
        reordered.inspection.notes.reverse();

        assert_eq!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&reordered).expect("reordered fingerprint")
        );
    }

    #[test]
    fn semantic_fingerprint_covers_its_declared_scope() {
        let original = report();
        let mut changed_scope = report();
        changed_scope
            .fingerprint_scope
            .push("uncovered_field".into());

        assert_ne!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&changed_scope).expect("changed scope fingerprint")
        );
        assert!(original
            .fingerprint_scope
            .iter()
            .any(|field| field == "inspection.header_clocks"));
    }

    #[test]
    fn semantic_fingerprint_covers_declared_config_and_report_identity() {
        let original = report();
        let mut changed = report();
        changed.config_sha256 = "44".repeat(32);
        assert_ne!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&changed).expect("config fingerprint")
        );

        changed = report();
        changed.robot_id = "robot-b".into();
        assert_ne!(
            evidence_hash(&original).expect("original fingerprint"),
            evidence_hash(&changed).expect("identity fingerprint")
        );
    }

    #[test]
    fn semantic_fingerprint_covers_check_results() {
        let mut original = report();
        original.checks = vec![check_report("joint exceeded configured upper limit")];
        let mut changed = report();
        changed.checks = vec![check_report("joint exceeded a different configured limit")];

        assert_ne!(
            evidence_hash(&original).expect("original check fingerprint"),
            evidence_hash(&changed).expect("changed check fingerprint")
        );
    }

    #[test]
    fn comparison_fingerprint_separates_source_bytes_from_semantic_reports() {
        let original = compare_report();
        let mut reconstructed = compare_report();
        reconstructed.baseline_sha256 = "55".repeat(32);
        reconstructed.candidate_sha256 = "66".repeat(32);
        reconstructed.baseline.recording_sha256 = reconstructed.baseline_sha256.clone();
        reconstructed.candidate.recording_sha256 = reconstructed.candidate_sha256.clone();

        assert_eq!(
            compare_evidence_hash(&original).expect("original comparison fingerprint"),
            compare_evidence_hash(&reconstructed).expect("reconstructed comparison fingerprint")
        );
    }

    #[test]
    fn comparison_fingerprint_binds_nested_header_observations_and_findings() {
        let original = compare_report();
        assert!(original
            .fingerprint_scope
            .iter()
            .any(|field| field == "baseline.evidence_sha256"));
        let mut changed_header = compare_report();
        changed_header.baseline.inspection.header_clocks[0].median_header_minus_log_ns = Some(-11);
        assert_ne!(
            compare_evidence_hash(&original).expect("original comparison fingerprint"),
            compare_evidence_hash(&changed_header).expect("header comparison fingerprint")
        );

        let mut changed_finding = compare_report();
        changed_finding.findings.push(Finding {
            kind: "position_delta".into(),
            severity: "observation".into(),
            timestamp_ns: Some(3),
            subject: "joint-a".into(),
            requirement_id: "position-limit".into(),
            summary: "baseline and candidate differ".into(),
            evidence: json!({"delta": 0.1}),
        });
        assert_ne!(
            compare_evidence_hash(&original).expect("original comparison fingerprint"),
            compare_evidence_hash(&changed_finding).expect("finding comparison fingerprint")
        );
    }
}
