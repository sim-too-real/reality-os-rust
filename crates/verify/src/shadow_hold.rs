//! Offline post-close hold check for a recorded grasp.
//!
//! The rule is the frozen moment-aware predictor: refuse when the scalar
//! friction proxy is below object weight, or when a saturated actuator pinch
//! has negligible vertical force share. It does not authorize hardware.

use std::fs;
use std::path::{Component, Path, PathBuf};
use std::time::Instant;

use realityos_ros2::bag::{
    read_grasp_recording, write_grasp_recording, ContactSample, FingerSample, GraspRecording,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};

pub const ACTUATOR_CAP_N: f64 = 1.95;
pub const VERTICAL_FRACTION_MIN: f64 = 0.15;
pub const ACTUATOR_UTIL_REFUSE: f64 = 0.98;
pub const SCHEMA_REQUIREMENTS: &str = "realityos.shadow_hold_requirements/v1";
pub const SCHEMA_REPORT: &str = "realityos.shadow_hold_evidence_report/v1";
pub const SCHEMA_PROVENANCE: &str = "realityos.shadow_hold_provenance/v1";
pub const SCHEMA_MANUAL: &str = "realityos.shadow_hold_manual_rows/v1";

const KNOWN_TRIAL_SUFFIX: &str = ":21006:21";

#[derive(Debug)]
pub struct ShadowError(pub String);

impl std::fmt::Display for ShadowError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ShadowError {}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Authority {
    pub admission_status: String,
    pub authorizes_hardware: bool,
    pub metal: bool,
    pub shop_release: bool,
    pub viewport_admits: bool,
}

impl Authority {
    pub fn closed() -> Self {
        Self {
            admission_status: "NOT_ADMITTED".into(),
            authorizes_hardware: false,
            metal: false,
            shop_release: false,
            viewport_admits: false,
        }
    }

    fn enforce(&self) -> Result<(), ShadowError> {
        if self.admission_status != "NOT_ADMITTED"
            || self.authorizes_hardware
            || self.metal
            || self.shop_release
            || self.viewport_admits
        {
            return Err(ShadowError(
                "requirements tried to authorize hardware or admission; this check stays non-authoritative"
                    .into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Requirements {
    pub schema: String,
    pub trial_id: String,
    pub object_weight_n: f64,
    pub friction_mu_lower: f64,
    pub actuator_cap_n: f64,
    pub vertical_fraction_min: f64,
    pub actuator_util_refuse: f64,
    pub recording_class: String,
    pub authority: Authority,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Provenance {
    pub schema: String,
    pub recording_class: String,
    pub trial_id: String,
    pub source_kind: String,
    pub source_result_sha256: Option<String>,
    pub source_freeze_sha256: Option<String>,
    pub source_trial_input_sha256: Option<String>,
    pub observed_outcome: Option<String>,
    pub observed_first_lift_vertical_force_n: Option<f64>,
    pub observed_first_lift_supports_weight: Option<bool>,
    pub observation_note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualFinger {
    pub finger: String,
    pub normal_force_n: f64,
    pub actuator_effort_n: Vec<f64>,
    pub contact_force_n: Vec<[f64; 3]>,
    pub contact_torque_nm: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualRows {
    pub schema: String,
    pub recording_class: String,
    pub trial_id: String,
    pub fingers: Vec<ManualFinger>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Prediction {
    pub decision: String,
    pub refuse_reasons: Vec<String>,
    pub scalar_capacity_proxy_n: f64,
    pub scalar_proxy_to_weight_ratio: f64,
    pub post_close_vertical_force_n: f64,
    pub post_close_force_vertical_fraction: f64,
    pub post_close_net_moment_norm_nm: f64,
    pub actuator_peak_n: f64,
    pub actuator_utilization: f64,
    pub contact_wrench_count: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScalarBaseline {
    pub method: String,
    pub decision: String,
    pub scalar_capacity_proxy_n: f64,
    pub would_accept: bool,
    pub disagrees_with_shadow: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KnownDiscrepancy {
    pub id: String,
    pub detected: bool,
    pub basis: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EvidenceReport {
    pub schema: String,
    pub classification: String,
    pub trial_id: String,
    pub recording_class: String,
    pub tool_confirmed_physical_measurement: bool,
    pub prediction: Prediction,
    pub scalar_baseline: ScalarBaseline,
    pub recorded_observation: Option<Provenance>,
    pub known_discrepancy: KnownDiscrepancy,
    pub diagnosis: Vec<String>,
    pub ignored_topics: Vec<String>,
    pub check_duration_ns: u128,
    pub authority: Authority,
    pub limits: Vec<String>,
}

#[derive(Debug)]
pub struct PackedTrial {
    pub mcap: Vec<u8>,
    pub requirements: Requirements,
    pub manual: ManualRows,
    pub provenance: Provenance,
}

pub fn predict_fingers(
    fingers: &[FingerSample],
    weight_n: f64,
    mu_lower: f64,
    actuator_cap_n: f64,
    vertical_fraction_min: f64,
    actuator_util_refuse: f64,
) -> Result<Prediction, ShadowError> {
    if !weight_n.is_finite() || weight_n <= 0.0 {
        return Err(ShadowError(
            "object weight must be a positive finite number".into(),
        ));
    }
    if !mu_lower.is_finite() || mu_lower < 0.0 {
        return Err(ShadowError(
            "friction lower bound must be finite and non-negative".into(),
        ));
    }
    for value in [actuator_cap_n, vertical_fraction_min, actuator_util_refuse] {
        if !value.is_finite() || value <= 0.0 {
            return Err(ShadowError("thresholds must be positive and finite".into()));
        }
    }
    let mut normal_sum = 0.0;
    let mut force_sum = [0.0; 3];
    let mut moment_sum = [0.0; 3];
    let mut force_mag_sum = 0.0;
    let mut actuator_peak = 0.0_f64;
    let mut contact_count = 0u64;
    for finger in fingers {
        normal_sum += finite(finger.normal_force_n, "normal_force_n")?;
        for effort in &finger.actuator_effort_n {
            actuator_peak = actuator_peak.max(finite(*effort, "actuator_effort")?.abs());
        }
        for contact in &finger.contacts {
            contact_count += 1;
            let mut mag_sq = 0.0;
            for axis in 0..3 {
                let force = finite(contact.force_n[axis], "force")?;
                let moment = finite(contact.torque_nm[axis], "moment")?;
                force_sum[axis] += force;
                moment_sum[axis] += moment;
                mag_sq += force * force;
            }
            force_mag_sum += mag_sq.sqrt();
        }
    }
    let scalar_proxy = mu_lower * normal_sum;
    let vertical = force_sum[2];
    let vertical_fraction = vertical.abs() / force_mag_sum.max(1.0e-12);
    let actuator_util = actuator_peak / actuator_cap_n;
    let moment_norm = moment_sum
        .iter()
        .map(|component| component * component)
        .sum::<f64>()
        .sqrt();
    let mut refuse_reasons = Vec::new();
    if scalar_proxy < weight_n {
        refuse_reasons.push("scalar_proxy_below_weight".into());
    }
    if vertical_fraction < vertical_fraction_min && actuator_util >= actuator_util_refuse {
        refuse_reasons.push("saturated_horizontal_pinch_negligible_vertical_share".into());
    }
    if contact_count == 0 {
        refuse_reasons.push("missing_post_close_contact_wrenches".into());
    }
    let decision = if refuse_reasons.is_empty() {
        "conditionally_allow_scalar_and_direction"
    } else {
        "refuse_lift"
    };
    Ok(Prediction {
        decision: decision.into(),
        refuse_reasons,
        scalar_capacity_proxy_n: scalar_proxy,
        scalar_proxy_to_weight_ratio: scalar_proxy / weight_n,
        post_close_vertical_force_n: vertical,
        post_close_force_vertical_fraction: vertical_fraction,
        post_close_net_moment_norm_nm: moment_norm,
        actuator_peak_n: actuator_peak,
        actuator_utilization: actuator_util,
        contact_wrench_count: contact_count,
    })
}

pub fn check_recording(
    mcap: &[u8],
    requirements: &Requirements,
) -> Result<EvidenceReport, ShadowError> {
    let started = Instant::now();
    requirements.authority.enforce()?;
    validate_class(&requirements.recording_class)?;
    if requirements.schema != SCHEMA_REQUIREMENTS {
        return Err(ShadowError(format!(
            "unsupported requirements schema {}",
            requirements.schema
        )));
    }
    let recording = read_grasp_recording(mcap).map_err(|err| ShadowError(err.to_string()))?;
    let provenance: Provenance = serde_json::from_slice(&recording.provenance_json)
        .map_err(|err| ShadowError(format!("provenance schema: {err}")))?;
    if provenance.schema != SCHEMA_PROVENANCE {
        return Err(ShadowError("unsupported provenance schema".into()));
    }
    validate_class(&provenance.recording_class)?;
    if provenance.recording_class != requirements.recording_class {
        return Err(ShadowError(format!(
            "recording class {} does not match requirements {}",
            provenance.recording_class, requirements.recording_class
        )));
    }
    if provenance.trial_id != requirements.trial_id {
        return Err(ShadowError(format!(
            "trial {} does not match requirements {}",
            provenance.trial_id, requirements.trial_id
        )));
    }
    let prediction = predict_fingers(
        &recording.fingers,
        requirements.object_weight_n,
        requirements.friction_mu_lower,
        requirements.actuator_cap_n,
        requirements.vertical_fraction_min,
        requirements.actuator_util_refuse,
    )?;
    let scalar_proxy_n = prediction.scalar_capacity_proxy_n;
    let would_accept = scalar_proxy_n >= requirements.object_weight_n;
    let shadow_allows = prediction.decision == "conditionally_allow_scalar_and_direction";
    let scalar_decision = if would_accept {
        "accept_lift"
    } else {
        "refuse_lift"
    };
    let disagrees = would_accept != shadow_allows;
    let recorded_miss = provenance.observed_first_lift_supports_weight == Some(false);
    let known = requirements.trial_id.ends_with(KNOWN_TRIAL_SUFFIX)
        && requirements.recording_class == "simulated_recording"
        && would_accept
        && recorded_miss
        && prediction.decision == "refuse_lift"
        && prediction
            .refuse_reasons
            .iter()
            .any(|reason| reason == "saturated_horizontal_pinch_negligible_vertical_share");
    let basis = if known {
        "Scalar mu*normal accepts the frozen simulated trial, the recorded first lift does not support object weight, and the post-close direction check refuses the saturated horizontal pinch."
    } else if provenance.recording_class == "synthetic_fixture" {
        "Synthetic fixture. It is not a recorded robot failure and it is not trial 21006."
    } else if provenance.recording_class == "physical_recording" {
        "The bag declares a physical recording. This tool did not witness the robot and does not confirm that declaration."
    } else {
        "No known scalar false-accept discrepancy was established on this recording."
    };
    let mut diagnosis = Vec::new();
    if would_accept && prediction.decision == "refuse_lift" {
        diagnosis.push(
            "A scalar friction check would accept this grasp. The post-close wrench direction does not."
                .into(),
        );
    }
    for reason in &prediction.refuse_reasons {
        diagnosis.push(match reason.as_str() {
            "scalar_proxy_below_weight" => format!(
                "Friction proxy {:.6} N is below object weight {:.6} N.",
                prediction.scalar_capacity_proxy_n, requirements.object_weight_n
            ),
            "saturated_horizontal_pinch_negligible_vertical_share" => format!(
                "Actuator utilization {:.6} is at the {:.2} saturation screen and the vertical force share {:.6} is below {:.2}.",
                prediction.actuator_utilization,
                requirements.actuator_util_refuse,
                prediction.post_close_force_vertical_fraction,
                requirements.vertical_fraction_min
            ),
            "missing_post_close_contact_wrenches" => "No post-close contact wrench was recorded.".into(),
            other => format!("Refuse reason {other}."),
        });
    }
    if let Some(false) = provenance.observed_first_lift_supports_weight {
        diagnosis.push(
            "The bag's recorded observation says the first lift did not support object weight. That observation is carried in provenance; this check did not resimulate the lift."
                .into(),
        );
    }
    if prediction.decision == "conditionally_allow_scalar_and_direction" {
        diagnosis.push(
            "Post-close scalar proxy and vertical-share screen both pass. This is not a lift authorization."
                .into(),
        );
    }
    let duration = started.elapsed().as_nanos();
    Ok(EvidenceReport {
        schema: SCHEMA_REPORT.into(),
        classification: "OFFLINE_RECORDED_DATA_CHECK; NOT_A_SAFETY_CONTROLLER; NOT_ADMITTED".into(),
        trial_id: requirements.trial_id.clone(),
        recording_class: requirements.recording_class.clone(),
        tool_confirmed_physical_measurement: false,
        prediction,
        scalar_baseline: ScalarBaseline {
            method: "manual scalar: mu_lower * sum(normal_force) compared with object weight".into(),
            decision: scalar_decision.into(),
            scalar_capacity_proxy_n: scalar_proxy_n,
            would_accept,
            disagrees_with_shadow: disagrees,
        },
        recorded_observation: Some(provenance),
        known_discrepancy: KnownDiscrepancy {
            id: "scalar_false_accept_21006".into(),
            detected: known,
            basis: basis.into(),
        },
        diagnosis,
        ignored_topics: recording.ignored_topics,
        check_duration_ns: duration,
        authority: Authority::closed(),
        limits: vec![
            "Offline shadow assessment of a recorded post-close sample. It does not command the robot.".into(),
            "Not a certified safety function, not ISO 10218 evidence, and not a metal or shop release.".into(),
            "recording_class is a declaration stored with the bag. This tool never confirms a physical measurement.".into(),
            "Simulated, synthetic, and physical declarations stay distinct. A synthetic fixture is not trial 21006.".into(),
            "Thresholds are the frozen screening rule (actuator cap 1.95 N, utilization 0.98, vertical fraction 0.15), not a measured friction model.".into(),
        ],
    })
}

pub fn render_markdown(report: &EvidenceReport) -> String {
    let observed = report
        .recorded_observation
        .as_ref()
        .map(|item| {
            format!(
                "outcome `{}`; first lift supports weight: `{}`",
                item.observed_outcome.as_deref().unwrap_or("not recorded"),
                item.observed_first_lift_supports_weight
                    .map(|value| value.to_string())
                    .unwrap_or_else(|| "not recorded".into())
            )
        })
        .unwrap_or_else(|| "none".into());
    format!(
        "# Shadow hold evidence report\n\n\
         **Classification:** `{classification}`\n\n\
         Trial `{trial}` is a declared `{class}` recording. This tool confirmed a physical measurement: `{physical}`.\n\n\
         ## Decisions\n\n\
         | Check | Decision |\n\
         |---|---|\n\
         | Manual scalar friction proxy | `{scalar}` (accepts: {accepts}) |\n\
         | Post-close direction screen | `{shadow}` |\n\
         | Disagreement | {disagreement} |\n\
         | Known 21006 false-accept discrepancy | {known} |\n\n\
         Recorded observation: {observed}.\n\n\
         ## Diagnosis\n\n\
         {diagnosis}\n\n\
         Check duration: {nanos} ns, including MCAP decode.\n\n\
         ## Limits\n\n\
         {limits}\n\n\
         Authority: `{admission}`; hardware authorized: false; metal: false; shop release: false.\n",
        classification = report.classification,
        trial = report.trial_id,
        class = report.recording_class,
        physical = report.tool_confirmed_physical_measurement,
        scalar = report.scalar_baseline.decision,
        accepts = report.scalar_baseline.would_accept,
        shadow = report.prediction.decision,
        disagreement = report.scalar_baseline.disagrees_with_shadow,
        known = report.known_discrepancy.detected,
        observed = observed,
        diagnosis = report
            .diagnosis
            .iter()
            .map(|line| format!("- {line}"))
            .collect::<Vec<_>>()
            .join("\n"),
        nanos = report.check_duration_ns,
        limits = report
            .limits
            .iter()
            .map(|line| format!("- {line}"))
            .collect::<Vec<_>>()
            .join("\n"),
        admission = report.authority.admission_status,
    )
}

pub fn pack_frozen_trial(
    root: &Path,
    result_rel: &str,
    freeze_rel: &str,
    model_rel: &str,
    trial_id: &str,
) -> Result<PackedTrial, ShadowError> {
    let result_bytes = read_rooted(root, result_rel)?;
    let freeze_bytes = read_rooted(root, freeze_rel)?;
    let model = String::from_utf8(read_rooted(root, model_rel)?)
        .map_err(|_| ShadowError("model xml is not utf-8".into()))?;
    let result: Value = serde_json::from_slice(&result_bytes)
        .map_err(|err| ShadowError(format!("result json: {err}")))?;
    let freeze: Value = serde_json::from_slice(&freeze_bytes)
        .map_err(|err| ShadowError(format!("freeze json: {err}")))?;
    let freeze_hash = sha256_upper(&freeze_bytes);
    if result.get("freeze_sha256").and_then(Value::as_str) != Some(freeze_hash.as_str()) {
        return Err(ShadowError("RESULT is not bound to FREEZE".into()));
    }
    let guard = freeze
        .pointer("/fixed_guards/per_finger_force_ceiling_n")
        .and_then(Value::as_f64)
        .ok_or_else(|| ShadowError("freeze is missing the per-finger force ceiling".into()))?;
    if (guard - ACTUATOR_CAP_N).abs() > 1e-12 {
        return Err(ShadowError(
            "freeze force ceiling does not match the predictor actuator cap".into(),
        ));
    }
    let binding = freeze["primary_control_inputs"]
        .as_array()
        .ok_or_else(|| ShadowError("freeze has no primary control inputs".into()))?
        .iter()
        .find(|item| item.get("trial_id").and_then(Value::as_str) == Some(trial_id))
        .ok_or_else(|| ShadowError(format!("trial {trial_id} is not a frozen primary input")))?;
    let input_rel = binding
        .get("path")
        .and_then(Value::as_str)
        .ok_or_else(|| ShadowError("frozen input path missing".into()))?;
    let expected_input_hash = binding
        .get("sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| ShadowError("frozen input hash missing".into()))?;
    let input_bytes = read_rooted(root, input_rel)?;
    let input_hash = sha256_upper(&input_bytes);
    if input_hash != expected_input_hash {
        return Err(ShadowError(format!("input hash mismatch for {trial_id}")));
    }
    let trial_bundle: Value = serde_json::from_slice(&input_bytes)
        .map_err(|err| ShadowError(format!("trial json: {err}")))?;
    let weight = object_weight_n(&trial_bundle, &model)?;
    let episode = result["records"]
        .as_array()
        .ok_or_else(|| ShadowError("result has no records".into()))?
        .iter()
        .find(|record| {
            record.pointer("/episode/trial_id").and_then(Value::as_str) == Some(trial_id)
        })
        .ok_or_else(|| ShadowError(format!("missing episode {trial_id}")))?["episode"]
        .clone();
    let mu_lower = episode["grasp_simulated_friction_oracle_interval"][0]
        .as_f64()
        .ok_or_else(|| ShadowError("friction interval missing".into()))?;
    let pair = first_bilateral_post_close(
        episode["grasp_contact_audits"]
            .as_array()
            .ok_or_else(|| ShadowError("grasp contact audits missing".into()))?,
    )?;
    let lift_vertical =
        first_lift_vertical(episode["grasp_contact_audits"].as_array().expect("audits"));
    let fingers = pair
        .iter()
        .map(|row| finger_from_audit(row))
        .collect::<Result<Vec<_>, _>>()?;
    let provenance = Provenance {
        schema: SCHEMA_PROVENANCE.into(),
        recording_class: "simulated_recording".into(),
        trial_id: trial_id.into(),
        source_kind: "frozen_mujoco_episode".into(),
        source_result_sha256: Some(sha256_upper(&result_bytes)),
        source_freeze_sha256: Some(freeze_hash),
        source_trial_input_sha256: Some(input_hash),
        observed_outcome: episode.get("outcome").and_then(Value::as_str).map(str::to_string),
        observed_first_lift_vertical_force_n: Some(lift_vertical),
        observed_first_lift_supports_weight: Some(lift_vertical >= weight),
        observation_note: "Copied from the frozen MuJoCo episode. Not a physical measurement and not recomputed as a new simulation.".into(),
    };
    pack_samples(
        trial_id,
        "simulated_recording",
        weight,
        mu_lower,
        fingers,
        provenance,
    )
}

pub fn pack_synthetic(kind: &str) -> Result<PackedTrial, ShadowError> {
    let (trial_id, weight, mu, fingers) = match kind {
        "vertical_hold" => (
            "synthetic:vertical_hold",
            2.0,
            0.5,
            vec![
                finger(
                    "finger_l",
                    3.0,
                    vec![0.4],
                    vec![contact([0.1, 0.0, 2.0], [0.0, 0.0, 0.0])],
                ),
                finger(
                    "finger_r",
                    3.0,
                    vec![0.4],
                    vec![contact([0.1, 0.0, 2.0], [0.0, 0.0, 0.0])],
                ),
            ],
        ),
        "horizontal_pinch" => (
            "synthetic:horizontal_pinch",
            2.0,
            0.8,
            vec![
                finger(
                    "finger_l",
                    2.0,
                    vec![1.95],
                    vec![contact([2.0, 0.0, 0.0], [0.0, 0.0, 0.0])],
                ),
                finger(
                    "finger_r",
                    2.0,
                    vec![-1.95],
                    vec![contact([-2.0, 0.0, 0.0], [0.0, 0.0, 0.0])],
                ),
            ],
        ),
        other => {
            return Err(ShadowError(format!(
                "unknown synthetic fixture {other}; use vertical_hold or horizontal_pinch"
            )))
        }
    };
    let provenance = Provenance {
        schema: SCHEMA_PROVENANCE.into(),
        recording_class: "synthetic_fixture".into(),
        trial_id: trial_id.into(),
        source_kind: "constructed_fixture".into(),
        source_result_sha256: None,
        source_freeze_sha256: None,
        source_trial_input_sha256: None,
        observed_outcome: None,
        observed_first_lift_vertical_force_n: None,
        observed_first_lift_supports_weight: None,
        observation_note:
            "Constructed numbers for the checker. Not a robot recording and not trial 21006.".into(),
    };
    pack_samples(
        trial_id,
        "synthetic_fixture",
        weight,
        mu,
        fingers,
        provenance,
    )
}

pub fn write_json_pretty<T: Serialize>(value: &T) -> Result<Vec<u8>, ShadowError> {
    let mut bytes = serde_json::to_vec_pretty(value).map_err(|err| ShadowError(err.to_string()))?;
    bytes.push(b'\n');
    Ok(bytes)
}

fn pack_samples(
    trial_id: &str,
    class: &str,
    weight: f64,
    mu_lower: f64,
    fingers: Vec<FingerSample>,
    provenance: Provenance,
) -> Result<PackedTrial, ShadowError> {
    let requirements = Requirements {
        schema: SCHEMA_REQUIREMENTS.into(),
        trial_id: trial_id.into(),
        object_weight_n: weight,
        friction_mu_lower: mu_lower,
        actuator_cap_n: ACTUATOR_CAP_N,
        vertical_fraction_min: VERTICAL_FRACTION_MIN,
        actuator_util_refuse: ACTUATOR_UTIL_REFUSE,
        recording_class: class.into(),
        authority: Authority::closed(),
    };
    let manual = ManualRows {
        schema: SCHEMA_MANUAL.into(),
        recording_class: class.into(),
        trial_id: trial_id.into(),
        fingers: fingers.iter().map(manual_finger).collect(),
    };
    let provenance_json =
        serde_json::to_vec(&provenance).map_err(|err| ShadowError(err.to_string()))?;
    let mcap = write_grasp_recording(&GraspRecording {
        fingers,
        provenance_json,
        ignored_topics: Vec::new(),
    })
    .map_err(|err| ShadowError(err.to_string()))?;
    Ok(PackedTrial {
        mcap,
        requirements,
        manual,
        provenance,
    })
}

fn manual_finger(finger: &FingerSample) -> ManualFinger {
    ManualFinger {
        finger: finger.finger.clone(),
        normal_force_n: finger.normal_force_n,
        actuator_effort_n: finger.actuator_effort_n.clone(),
        contact_force_n: finger
            .contacts
            .iter()
            .map(|contact| contact.force_n)
            .collect(),
        contact_torque_nm: finger
            .contacts
            .iter()
            .map(|contact| contact.torque_nm)
            .collect(),
    }
}

fn finger(name: &str, normal: f64, effort: Vec<f64>, contacts: Vec<ContactSample>) -> FingerSample {
    FingerSample {
        finger: name.into(),
        normal_force_n: normal,
        actuator_effort_n: effort,
        contacts,
    }
}

fn contact(force_n: [f64; 3], torque_nm: [f64; 3]) -> ContactSample {
    ContactSample { force_n, torque_nm }
}

fn finger_from_audit(row: &Value) -> Result<FingerSample, ShadowError> {
    let finger_name = row
        .get("finger_body")
        .and_then(Value::as_str)
        .ok_or_else(|| ShadowError("audit finger missing".into()))?;
    let normal = row
        .get("normal_force_n")
        .and_then(Value::as_f64)
        .ok_or_else(|| ShadowError("audit normal missing".into()))?;
    let effort = row
        .get("actuator_force")
        .and_then(Value::as_array)
        .ok_or_else(|| ShadowError("audit actuator force missing".into()))?
        .iter()
        .map(|value| {
            value
                .as_f64()
                .ok_or_else(|| ShadowError("actuator component is not a number".into()))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut contacts = Vec::new();
    for contact_row in row
        .get("contact_wrenches")
        .and_then(Value::as_array)
        .ok_or_else(|| ShadowError("contact wrenches missing".into()))?
    {
        let force = contact_row.get("force_world_on_object_n");
        let moment = contact_row.get("moment_world_about_object_com_nm");
        if force.is_none() || moment.is_none() {
            continue;
        }
        contacts.push(ContactSample {
            force_n: vec3(force.expect("force"), "force")?,
            torque_nm: vec3(moment.expect("moment"), "moment")?,
        });
    }
    Ok(finger(finger_name, normal, effort, contacts))
}

fn first_bilateral_post_close(audits: &[Value]) -> Result<Vec<&Value>, ShadowError> {
    let rows: Vec<&Value> = audits
        .iter()
        .filter(|row| row.get("phase").and_then(Value::as_str) == Some("post_close"))
        .take(2)
        .collect();
    if rows.len() < 2 {
        return Err(ShadowError("need at least two post_close audits".into()));
    }
    if rows[0].get("finger_body") == rows[1].get("finger_body") {
        return Err(ShadowError("first post_close pair is not bilateral".into()));
    }
    Ok(rows)
}

fn first_lift_vertical(audits: &[Value]) -> f64 {
    audits
        .iter()
        .filter(|row| row.get("phase").and_then(Value::as_str) == Some("lift_waypoint_1"))
        .take(2)
        .flat_map(|row| {
            row.get("contact_wrenches")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
        })
        .filter_map(|contact| {
            contact
                .pointer("/force_world_on_object_n/2")
                .and_then(Value::as_f64)
        })
        .sum()
}

fn object_weight_n(trial_bundle: &Value, model_xml: &str) -> Result<f64, ShadowError> {
    let object_id = trial_bundle
        .pointer("/trial/scenario/object_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ShadowError("object id missing".into()))?;
    let objects = trial_bundle
        .pointer("/trial/scenario/objects")
        .and_then(Value::as_array)
        .ok_or_else(|| ShadowError("scenario objects missing".into()))?;
    let matches: Vec<&Value> = objects
        .iter()
        .filter(|object| object.get("name").and_then(Value::as_str) == Some(object_id))
        .collect();
    if matches.len() != 1 {
        return Err(ShadowError("object mass ambiguous".into()));
    }
    let mass = matches[0]
        .get("mass")
        .and_then(Value::as_f64)
        .ok_or_else(|| ShadowError("mass missing".into()))?;
    let gravity = parse_gravity(model_xml)?;
    Ok(finite(mass, "mass")? * gravity[2].abs())
}

fn parse_gravity(xml: &str) -> Result<[f64; 3], ShadowError> {
    let key = "gravity=\"";
    let start = xml
        .find(key)
        .ok_or_else(|| ShadowError("model gravity attribute missing".into()))?;
    let rest = &xml[start + key.len()..];
    let end = rest
        .find('"')
        .ok_or_else(|| ShadowError("model gravity attribute unclosed".into()))?;
    let parts: Vec<&str> = rest[..end].split_whitespace().collect();
    if parts.len() != 3 {
        return Err(ShadowError("gravity does not have three components".into()));
    }
    let mut gravity = [0.0; 3];
    for (index, part) in parts.iter().enumerate() {
        gravity[index] = part
            .parse()
            .map_err(|_| ShadowError("gravity component is not a number".into()))?;
    }
    if gravity[2] >= 0.0 {
        return Err(ShadowError("gravity z must be negative".into()));
    }
    Ok(gravity)
}

fn vec3(value: &Value, name: &str) -> Result<[f64; 3], ShadowError> {
    let array = value
        .as_array()
        .ok_or_else(|| ShadowError(format!("{name} is not a vector")))?;
    if array.len() != 3 {
        return Err(ShadowError(format!(
            "{name} does not have three components"
        )));
    }
    Ok([
        finite(
            array[0]
                .as_f64()
                .ok_or_else(|| ShadowError(format!("{name} component")))?,
            name,
        )?,
        finite(
            array[1]
                .as_f64()
                .ok_or_else(|| ShadowError(format!("{name} component")))?,
            name,
        )?,
        finite(
            array[2]
                .as_f64()
                .ok_or_else(|| ShadowError(format!("{name} component")))?,
            name,
        )?,
    ])
}

fn finite(value: f64, name: &str) -> Result<f64, ShadowError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(ShadowError(format!("{name} is non-finite")))
    }
}

fn validate_class(class: &str) -> Result<(), ShadowError> {
    if matches!(
        class,
        "simulated_recording" | "synthetic_fixture" | "physical_recording"
    ) {
        Ok(())
    } else {
        Err(ShadowError(format!("unknown recording class {class}")))
    }
}

fn read_rooted(root: &Path, rel: &str) -> Result<Vec<u8>, ShadowError> {
    let rel_path = Path::new(rel);
    if rel_path.is_absolute()
        || rel_path
            .components()
            .any(|component| component == Component::ParentDir)
    {
        return Err(ShadowError(format!(
            "path escapes the repository root: {rel}"
        )));
    }
    let path = root.join(rel_path);
    fs::read(&path).map_err(|err| ShadowError(format!("cannot read {}: {err}", path.display())))
}

fn sha256_upper(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes)).to_uppercase()
}

pub fn repo_root_from_manifest() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("repo root")
}

/// Kept so a caller can show the manual rows beside the bag without a second schema.
#[cfg(test)]
mod tests {
    use super::*;

    fn near(left: f64, right: f64) -> bool {
        (left - right).abs() <= 1e-12
    }

    #[test]
    fn frozen_21006_and_21010_match_python_predictor() {
        let root = repo_root_from_manifest();
        let golden: Value = serde_json::from_slice(
            &fs::read(
                root.join(
                    "docs/superpowers/evidence/grasp-lift-moment-aware-predictor-20261106/PREDICTOR_RESULT.json",
                ),
            )
            .expect("python predictor result"),
        )
        .expect("golden json");
        for suffix in [":21006:21", ":21010:25"] {
            let trial_id = format!("v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift{suffix}");
            let packed = pack_frozen_trial(
                &root,
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
                "robots/bundles/arm_gripper_lift/model.xml",
                &trial_id,
            )
            .expect("pack");
            let report = check_recording(&packed.mcap, &packed.requirements).expect("check");
            let golden_trial = golden["trials"]
                .as_array()
                .expect("trials")
                .iter()
                .find(|trial| trial["trial_id"] == trial_id)
                .expect("golden trial");
            let prediction = &golden_trial["prediction"];
            assert_eq!(report.prediction.decision, prediction["decision"]);
            let reasons: Vec<String> = prediction["refuse_reasons"]
                .as_array()
                .unwrap()
                .iter()
                .map(|reason| reason.as_str().unwrap().to_string())
                .collect();
            assert_eq!(report.prediction.refuse_reasons, reasons);
            assert!(near(
                report.prediction.scalar_capacity_proxy_n,
                prediction["scalar_capacity_proxy_n"].as_f64().unwrap()
            ));
            assert!(near(
                report.prediction.scalar_proxy_to_weight_ratio,
                prediction["scalar_proxy_to_weight_ratio"].as_f64().unwrap()
            ));
            assert!(near(
                report.prediction.post_close_vertical_force_n,
                prediction["post_close_vertical_force_n"].as_f64().unwrap()
            ));
            assert!(near(
                report.prediction.post_close_force_vertical_fraction,
                prediction["post_close_force_vertical_fraction"]
                    .as_f64()
                    .unwrap()
            ));
            assert!(near(
                report.prediction.post_close_net_moment_norm_nm,
                prediction["post_close_net_moment_norm_nm"]
                    .as_f64()
                    .unwrap()
            ));
            assert!(near(
                report.prediction.actuator_peak_n,
                prediction["actuator_peak_n"].as_f64().unwrap()
            ));
            assert!(near(
                report.prediction.actuator_utilization,
                prediction["actuator_utilization"].as_f64().unwrap()
            ));
            assert_eq!(
                report.prediction.contact_wrench_count,
                prediction["contact_wrench_count"].as_u64().unwrap()
            );
            assert!(near(
                packed.requirements.object_weight_n,
                golden_trial["object_weight_n"].as_f64().unwrap()
            ));
            assert_eq!(
                report.scalar_baseline.would_accept,
                golden_trial["scalar_proxy_would_accept"].as_bool().unwrap()
            );
            assert!(near(
                report
                    .recorded_observation
                    .as_ref()
                    .unwrap()
                    .observed_first_lift_vertical_force_n
                    .unwrap(),
                golden_trial["first_lift_vertical_force_n"]
                    .as_f64()
                    .unwrap()
            ));
            assert_eq!(report.recording_class, "simulated_recording");
            assert!(!report.tool_confirmed_physical_measurement);
            assert!(!report.authority.authorizes_hardware);
        }
        let known = check_recording(
            &pack_frozen_trial(
                &root,
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
                "robots/bundles/arm_gripper_lift/model.xml",
                "v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21",
            )
            .unwrap()
            .mcap,
            &pack_frozen_trial(
                &root,
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
                "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
                "robots/bundles/arm_gripper_lift/model.xml",
                "v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21",
            )
            .unwrap()
            .requirements,
        )
        .unwrap();
        assert!(known.known_discrepancy.detected);
        assert!(known.scalar_baseline.disagrees_with_shadow);
        let other = pack_frozen_trial(
            &root,
            "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
            "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
            "robots/bundles/arm_gripper_lift/model.xml",
            "v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21010:25",
        )
        .unwrap();
        let other_report = check_recording(&other.mcap, &other.requirements).unwrap();
        assert!(!other_report.known_discrepancy.detected);
        assert_eq!(other_report.prediction.decision, "refuse_lift");
        assert!(!other_report.scalar_baseline.would_accept);
    }

    #[test]
    fn synthetic_fixtures_stay_distinct_from_the_known_failure() {
        let allow = pack_synthetic("vertical_hold").expect("allow fixture");
        let allow_report = check_recording(&allow.mcap, &allow.requirements).expect("check");
        assert_eq!(
            allow_report.prediction.decision,
            "conditionally_allow_scalar_and_direction"
        );
        assert!(!allow_report.known_discrepancy.detected);
        assert_eq!(allow_report.recording_class, "synthetic_fixture");

        let pinch = pack_synthetic("horizontal_pinch").expect("pinch fixture");
        let pinch_report = check_recording(&pinch.mcap, &pinch.requirements).expect("check");
        assert_eq!(pinch_report.prediction.decision, "refuse_lift");
        assert!(pinch_report.scalar_baseline.would_accept);
        assert!(pinch_report.scalar_baseline.disagrees_with_shadow);
        assert!(!pinch_report.known_discrepancy.detected);
        assert_ne!(
            pinch.requirements.trial_id,
            "v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21"
        );
    }

    #[test]
    fn requirements_cannot_authorize_hardware() {
        let packed = pack_synthetic("vertical_hold").expect("fixture");
        let mut requirements = packed.requirements;
        requirements.authority.authorizes_hardware = true;
        let error = check_recording(&packed.mcap, &requirements).expect_err("closed");
        assert!(error.to_string().contains("non-authoritative"));
    }
}
