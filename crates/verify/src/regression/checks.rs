//! Check implementations. Each one states what it used and what it did not establish.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

use realityos_kernel::DecisionStatus;
use realityos_plant::{ActuationCommand, CommandLedger};
use realityos_ros2::frame::{conjugate, rotate_vector};
use realityos_ros2::native::{
    DecodedRecording, Inspection, JointSample, SampleTime, TransformSample,
};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

use super::{CheckReport, CommandLink, Config, Finding, Observation, Report};

const REPRO: &str = "realityos-shadow check RECORDING --config CONFIG";

pub fn requested_topics(config: &Config) -> BTreeSet<String> {
    let mut topics = BTreeSet::new();
    for topic in config
        .topics
        .joint_state
        .iter()
        .chain(&config.topics.wrench_stamped)
        .chain(&config.topics.twist)
        .chain(&config.topics.twist_stamped)
        .chain(&config.topics.joint_trajectory)
        .chain(&config.topics.transform)
    {
        topics.insert(topic.clone());
    }
    for wrench in &config.wrenches {
        topics.insert(wrench.topic.clone());
    }
    if let Some(link) = &config.command_observation {
        topics.insert(link.command_topic.clone());
        topics.insert(link.observation_topic.clone());
    }
    if let Some(ids) = &config.command_ids {
        topics.insert(ids.topic.clone());
    }
    topics
}

pub fn run_checks(
    config: &Config,
    inspection: &Inspection,
    decoded: &DecodedRecording,
    path: &Path,
) -> Vec<CheckReport> {
    vec![
        integrity(config, inspection, decoded),
        motion(config, decoded),
        contact(config, decoded, path),
        command(config, decoded),
    ]
}

fn integrity(config: &Config, inspection: &Inspection, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "recording_integrity",
        vec![
            "channel summary".into(),
            "configured clock".into(),
            "mcap recorder sequence".into(),
        ],
        "Applicability of a gap or sequence finding requires the configured clock or the recorder sequence. A topic name is not used as a sensor-health signal.".into(),
    );
    check.threshold_source =
        if config.integrity.max_gap_ns.is_some() || config.integrity.stale_ns.is_some() {
            "integrity.max_gap_ns and integrity.stale_ns in the config".into()
        } else {
            "no gap or stale bound was configured".into()
        };
    check.limitations.extend([
        "A missing or jumped MCAP sequence is the recorder's sequence. It is not proof that a sensor dropped a sample before the recorder.".into(),
        "These decoded message types do not carry a sensor sequence, so a proven sensor drop is unavailable.".into(),
        "Message counts for image and cloud topics come from the MCAP summary. Their payloads were not loaded.".into(),
    ]);
    check
        .observations
        .push(obs("recording", "proven_sensor_drop", json!("unavailable")));
    if config.clock.domain.is_empty() {
        check.applicability = "inconclusive".into();
        check.applicability_reason =
            "clock.domain was not configured, so timestamp continuity was not judged".into();
    } else {
        check.applicability = "applicable".into();
        check.applicability_reason = format!(
            "timestamps use the configured {} clock",
            config.clock.domain
        );
    }
    for topic in &config.integrity.expected_topics {
        match inspection
            .channels
            .iter()
            .find(|channel| &channel.topic == topic)
        {
            None => check.findings.push(violation(
                None,
                topic,
                "",
                format!("expected topic {topic} is not in the recording"),
                json!({"topic": topic}),
            )),
            Some(channel) if channel.message_count == Some(0) => check.findings.push(violation(
                None,
                topic,
                "",
                format!("expected topic {topic} has no messages"),
                json!({"topic": topic, "message_count": 0}),
            )),
            Some(channel) => {
                check
                    .observations
                    .push(obs(topic, "message_count", json!(channel.message_count)))
            }
        }
    }
    for channel in &inspection.channels {
        if channel.support.status == "unsupported" {
            check.observations.push(obs(
                &channel.topic,
                "unsupported_schema",
                json!({
                    "schema": channel.schema_name,
                    "fields": channel.support.unsupported_fields,
                    "notes": channel.support.notes,
                }),
            ));
        }
    }
    if decoded.decode_issue_count > 0 {
        check.findings.push(anomaly(
            None,
            "decode",
            format!(
                "{} message(s) failed CDR decode and were excluded",
                decoded.decode_issue_count
            ),
            json!({"count": decoded.decode_issue_count, "first": decoded.decode_issues}),
        ));
    }
    if config.clock.domain.is_empty() {
        return check;
    }
    let mut series: BTreeMap<String, Vec<(i64, u32)>> = BTreeMap::new();
    push_joint_times(&mut series, &decoded.joints, config);
    for sample in &decoded.wrenches {
        push_time(&mut series, &sample.topic, &sample.time, config);
    }
    for sample in &decoded.twists {
        push_time(&mut series, &sample.topic, &sample.time, config);
    }
    for sample in &decoded.trajectories {
        push_time(&mut series, &sample.topic, &sample.time, config);
    }
    for (topic, mut samples) in series {
        samples.sort_by_key(|sample| (sample.0, sample.1));
        let mut gaps = Vec::new();
        let mut backwards = 0u64;
        let mut sequence_jumps = 0u64;
        let mut duplicate_sequence = 0u64;
        let sequence_unused = samples.iter().all(|sample| sample.1 == 0);
        let mut worst_gap = 0u64;
        let mut worst_at = None;
        let mut intervals = Vec::new();
        for pair in samples.windows(2) {
            let (previous_time, previous_seq) = pair[0];
            let (time, sequence) = pair[1];
            if time < previous_time {
                backwards += 1;
            } else {
                let gap = (time - previous_time) as u64;
                intervals.push(gap);
                if let Some(bound) = config.integrity.max_gap_ns {
                    if gap > bound && gap > worst_gap {
                        worst_gap = gap;
                        worst_at = Some(time);
                    }
                    if gap > bound {
                        gaps.push(gap);
                    }
                }
            }
            if !sequence_unused {
                let delta = sequence as i64 - previous_seq as i64;
                if previous_seq != 0 && sequence != 0 && delta > 1 {
                    sequence_jumps += 1;
                } else if previous_seq != 0 && delta == 0 {
                    duplicate_sequence += 1;
                }
            }
        }
        let _ = sequence_unused;
        if backwards > 0 {
            check.findings.push(anomaly(
                samples.first().map(|sample| sample.0),
                &topic,
                format!(
                    "{backwards} timestamp step(s) go backwards on the configured {} clock",
                    config.clock.domain
                ),
                json!({"count": backwards}),
            ));
        }
        if !gaps.is_empty() {
            check.findings.push(anomaly(
                worst_at,
                &topic,
                format!(
                    "{count} interval(s) exceed the configured {bound} ns bound. The largest is {worst_gap} ns. This is a recording gap or a stalled source, not a proven dropped sensor message.",
                    count = gaps.len(),
                    bound = config.integrity.max_gap_ns.unwrap_or(0)
                ),
                json!({"count": gaps.len(), "worst_gap_ns": worst_gap}),
            ));
        }
        if sequence_jumps > 0 {
            check.findings.push(anomaly(
                None,
                &topic,
                format!(
                    "{sequence_jumps} MCAP recorder sequence jump(s) are larger than 1. This is not proof that the sensor dropped a sample."
                ),
                json!({"count": sequence_jumps}),
            ));
        }
        if duplicate_sequence > 0 {
            check.findings.push(anomaly(
                None,
                &topic,
                format!(
                    "{duplicate_sequence} repeated MCAP recorder sequence value(s). This is not a command-id replay."
                ),
                json!({"count": duplicate_sequence}),
            ));
        }
        if let Some(median) = median_u64(&mut intervals) {
            check
                .observations
                .push(obs(&topic, "median_interval_ns", json!(median)));
        }
        check
            .observations
            .push(obs(&topic, "samples", json!(samples.len())));
    }
    if config.clock.compare_header_and_log {
        if let Some(bound) = config.integrity.stale_ns {
            let mut stale = 0u64;
            let mut worst = 0u64;
            for sample in &decoded.joints {
                if let Some(header) = sample.time.header_ns {
                    let log = sample.time.log_time_ns as i64;
                    let delta = (log - header).unsigned_abs();
                    if delta > bound {
                        stale += 1;
                        worst = worst.max(delta);
                    }
                }
            }
            if stale > 0 {
                check.findings.push(anomaly(
                    None,
                    "header_vs_log",
                    format!(
                        "{stale} joint sample(s) have header and log timestamps differing by more than {bound} ns. The clocks were configured as comparable. The largest absolute difference is {worst} ns."
                    ),
                    json!({"count": stale, "worst_ns": worst}),
                ));
            }
            check.threshold_source = format!(
                "integrity.stale_ns = {bound}, compared only because clock.compare_header_and_log is true"
            );
        } else {
            check.observations.push(obs(
                "clock",
                "header_log_comparison",
                json!("compare_header_and_log is true and stale_ns was not set"),
            ));
        }
    }
    check
}

fn motion(config: &Config, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "actuator_motion",
        vec![
            "configured joint identities".into(),
            "joint state position, velocity, and effort fields".into(),
        ],
        "Limits apply only where the config names the joint, the unit, and the numeric bound."
            .into(),
    );
    check.threshold_source = "joints[].position_min, position_max, velocity_abs_max, effort_abs_max, tracking.position_residual_max, numeric.accel_abs_max, numeric.jerk_abs_max".into();
    check.limitations.extend([
        "Effort or torque saturation is unavailable unless effort_semantics is torque or force and effort_abs_max is set, or an applicable ed.local-limit-claim/v1 matches the joint identity. The topic name is not used. A claim that is not applicable withholds an operator effort bound.".into(),
        "Acceleration and jerk are backward differences on the configured clock. Intervals at or below zero, and intervals above integrity.max_gap_ns when that bound is set, are skipped.".into(),
        "A tracking residual above a configured bound is a requirement violation of that bound. It is not an independently confirmed mechanical failure.".into(),
        "An effort-limit finding that coincides with a tracking violation is a suspected cause only.".into(),
    ]);
    if config.clock.domain.is_empty() {
        check.applicability = "inconclusive".into();
        check.applicability_reason = "clock.domain was not configured".into();
        return check;
    }
    let twists_configured = !config.twists.is_empty()
        || !config.topics.twist.is_empty()
        || !config.topics.twist_stamped.is_empty();
    if config.topics.joint_state.is_empty()
        && config.command_observation.is_none()
        && !twists_configured
    {
        check.applicability = "unavailable".into();
        check.applicability_reason =
            "no joint state topic, twist topic, or command relationship was configured".into();
        return check;
    }
    check.applicability = "applicable".into();
    check.applicability_reason = if config.topics.joint_state.is_empty() {
        "configured twist bounds are checked where the unit is set".into()
    } else {
        "configured joints are checked where samples and units exist".into()
    };
    let mut saturated: BTreeSet<String> = BTreeSet::new();
    let mut seen_joints: BTreeSet<String> = BTreeSet::new();
    for topic in &config.topics.joint_state {
        let samples: Vec<&JointSample> = decoded
            .joints
            .iter()
            .filter(|sample| &sample.topic == topic)
            .collect();
        if samples.is_empty() {
            check
                .observations
                .push(obs(topic, "joint_samples", json!(0)));
            for joint in &config.joints {
                if joint.topics.iter().any(|expected| expected == topic) {
                    check.findings.push(violation(
                        None,
                        &format!("{topic}/{}", joint.name),
                        &joint.requirement_id,
                        format!(
                            "configured joint {} is required on {topic} and does not appear there",
                            joint.name
                        ),
                        json!({"joint": joint.name, "topic": topic}),
                    ));
                }
            }
            continue;
        }
        let mut mismatched = 0u64;
        for sample in &samples {
            if sample.position.len() != sample.name.len()
                || (!sample.velocity.is_empty() && sample.velocity.len() != sample.name.len())
                || (!sample.effort.is_empty() && sample.effort.len() != sample.name.len())
            {
                mismatched += 1;
            }
        }
        if mismatched > 0 {
            check.findings.push(anomaly(
                None,
                topic,
                format!(
                    "{mismatched} joint state message(s) have field lengths that do not match the name list and were excluded from the envelope"
                ),
                json!({"count": mismatched}),
            ));
        }
        for joint in &config.joints {
            let mut series = Vec::new();
            let mut saw = false;
            for sample in &samples {
                let Some(index) = sample.name.iter().position(|name| name == &joint.name) else {
                    continue;
                };
                saw = true;
                if sample.position.len() != sample.name.len() {
                    continue;
                }
                let Some(time) = clock_of(config, &sample.time) else {
                    continue;
                };
                let position = sample.position[index];
                let velocity = sample
                    .velocity
                    .get(index)
                    .copied()
                    .filter(|_| sample.velocity.len() == sample.name.len());
                let effort = sample
                    .effort
                    .get(index)
                    .copied()
                    .filter(|_| sample.effort.len() == sample.name.len());
                series.push((time, position, velocity, effort));
            }
            let subject = format!("{topic}/{}", joint.name);
            if !saw {
                if joint.topics.iter().any(|expected| expected == topic) {
                    check.findings.push(violation(
                        None,
                        &subject,
                        &joint.requirement_id,
                        format!(
                            "configured joint {} is required on {topic} and does not appear there",
                            joint.name
                        ),
                        json!({"joint": joint.name, "topic": topic}),
                    ));
                }
                continue;
            }
            seen_joints.insert(joint.name.clone());
            envelope(&mut check, &subject, joint, &series);
            derivatives(&mut check, config, &subject, joint, &series);
            apply_effort(&mut check, &mut saturated, &subject, joint, &series);
        }
        let known: BTreeSet<_> = config
            .joints
            .iter()
            .map(|joint| joint.name.as_str())
            .collect();
        let mut unknown = BTreeSet::new();
        for sample in &samples {
            for name in &sample.name {
                if !known.contains(name.as_str()) {
                    unknown.insert(name.clone());
                }
            }
        }
        for name in unknown {
            check
                .observations
                .push(obs(topic, "unconfigured_joint", json!(name)));
        }
    }
    for joint in &config.joints {
        if joint.topics.is_empty() && !seen_joints.contains(&joint.name) {
            check.findings.push(violation(
                None,
                &joint.name,
                &joint.requirement_id,
                format!(
                    "configured joint {} does not appear on any configured joint state topic",
                    joint.name
                ),
                json!({"joint": joint.name}),
            ));
        }
    }
    if let Some(link) = &config.command_observation {
        tracking(&mut check, config, decoded, link, &saturated);
    } else {
        check.observations.push(obs(
            "tracking",
            "command_observation",
            json!("not configured"),
        ));
    }
    apply_twists(&mut check, config, decoded);
    check
}

fn apply_twists(check: &mut CheckReport, config: &Config, decoded: &DecodedRecording) {
    let mut limited = BTreeSet::new();
    for limit in &config.twists {
        limited.insert(limit.topic.as_str());
        let samples: Vec<_> = decoded
            .twists
            .iter()
            .filter(|sample| sample.topic == limit.topic)
            .collect();
        let (expected_unit, configured_unit) = match limit.component.as_str() {
            "linear" => ("m/s", config.units.twist_linear.as_str()),
            "angular" => ("rad/s", config.units.twist_angular.as_str()),
            _ => {
                check.observations.push(obs(
                    &limit.topic,
                    "twist_envelope",
                    json!("component is not linear or angular, so the bound was not applied"),
                ));
                continue;
            }
        };
        if limit.unit != expected_unit
            || configured_unit != expected_unit
            || !limit.abs_max.is_finite()
        {
            check.observations.push(obs(
                &limit.topic,
                "twist_envelope",
                json!(format!(
                    "bound not applied; {component} requires unit {expected_unit} on both the limit and units.{field}",
                    component = limit.component,
                    field = if limit.component == "linear" { "twist_linear" } else { "twist_angular" },
                )),
            ));
            continue;
        }
        if samples.is_empty() {
            check
                .observations
                .push(obs(&limit.topic, "twist_samples", json!(0)));
            continue;
        }
        let mut count = 0u64;
        let mut worst = 0.0f64;
        let mut at = None;
        for sample in samples {
            let vector = if limit.component == "linear" {
                sample.linear
            } else {
                sample.angular
            };
            if vector.iter().any(|value| !value.is_finite()) {
                continue;
            }
            let magnitude = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
            if magnitude > limit.abs_max {
                count += 1;
                if magnitude >= worst {
                    worst = magnitude;
                    at = clock_of(config, &sample.time);
                }
            }
        }
        if count > 0 {
            check.findings.push(violation(
                at,
                &format!("{}/{}", limit.topic, limit.component),
                &limit.requirement_id,
                format!(
                    "{count} sample(s) exceed the configured absolute {} speed {} {expected_unit}",
                    limit.component, limit.abs_max
                ),
                json!({"count": count, "worst_abs": worst, "unit": expected_unit}),
            ));
        }
    }
    for topic in config
        .topics
        .twist
        .iter()
        .chain(&config.topics.twist_stamped)
    {
        if !limited.contains(topic.as_str()) {
            check.observations.push(obs(
                topic,
                "twist_envelope",
                json!("no bound configured; the topic name was not used as a speed limit"),
            ));
        }
    }
}

fn apply_effort(
    check: &mut CheckReport,
    saturated: &mut BTreeSet<String>,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
) {
    match resolve_effort(joint) {
        EffortBound::Unavailable => {
            check
                .observations
                .push(obs(subject, "effort_semantics", json!("unavailable")));
        }
        EffortBound::Withheld(reason) => {
            check
                .observations
                .push(obs(subject, "effort_claim", json!(reason)));
        }
        EffortBound::Apply {
            limit,
            semantics,
            source,
        } => {
            let mut count = 0u64;
            let mut worst = 0.0f64;
            let mut at = None;
            let mut present = false;
            for (time, _, _, effort) in series {
                let Some(effort) = effort else { continue };
                present = true;
                if effort.abs() >= limit {
                    count += 1;
                    if effort.abs() > worst {
                        worst = effort.abs();
                        at = Some(*time);
                    }
                }
            }
            if !present {
                check
                    .observations
                    .push(obs(subject, "effort", json!("field empty or absent")));
            } else if count > 0 {
                saturated.insert(subject.to_string());
                check.findings.push(violation(
                    at,
                    subject,
                    &joint.requirement_id,
                    format!(
                        "{count} sample(s) are at or beyond the absolute {semantics} limit {limit} from {source}"
                    ),
                    json!({"count": count, "worst_abs": worst, "semantics": semantics, "source": source}),
                ));
            }
        }
    }
}

enum EffortBound {
    Unavailable,
    Withheld(String),
    Apply {
        limit: f64,
        semantics: String,
        source: String,
    },
}

fn resolve_effort(joint: &super::JointConfig) -> EffortBound {
    let Some(claim) = &joint.effort_claim else {
        return operator_effort(joint);
    };
    let claim_semantics = match claim.unit.as_str() {
        "nm" => "torque",
        "n" => "force",
        _ => "",
    };
    let hash_ok =
        is_sha256_hex(&claim.evidence_sha256) && is_sha256_hex(&claim.original_evidence_sha256);
    let identity_ok = claim.component_identity == joint.identity
        && claim.decision_subject == joint.identity
        && !joint.identity.is_empty();
    let operator_agrees = match joint.effort_abs_max {
        None => true,
        Some(limit) => (limit - claim.value).abs() <= 1.0e-9,
    };
    let semantics_agree = joint.effort_semantics.is_empty()
        || joint.effort_semantics == "unavailable"
        || joint.effort_semantics == claim_semantics;
    let acceptable = claim.schema == "ed.local-limit-claim/v1"
        && claim.applicable
        && claim.conflicts.is_empty()
        && claim.rights_permitted_use == "local_engineering_use"
        && claim.quantity == "effort"
        && !claim_semantics.is_empty()
        && identity_ok
        && hash_ok
        && operator_agrees
        && semantics_agree
        && claim.value.is_finite()
        && claim.value > 0.0
        && !claim.project_id.trim().is_empty()
        && !claim.source_id.trim().is_empty()
        && !claim.source_revision.trim().is_empty();
    if acceptable {
        return EffortBound::Apply {
            limit: claim.value,
            semantics: claim_semantics.to_string(),
            source: format!("{}@{}", claim.source_id, claim.source_revision),
        };
    }
    EffortBound::Withheld(format!(
        "effort bound withheld; {}",
        if claim.reason.is_empty() {
            "the engineering-data claim is not applicable to this joint"
        } else {
            claim.reason.as_str()
        }
    ))
}

fn operator_effort(joint: &super::JointConfig) -> EffortBound {
    let Some(limit) = joint.effort_abs_max else {
        if joint.effort_semantics == "unavailable" || joint.effort_semantics.is_empty() {
            return EffortBound::Unavailable;
        }
        return EffortBound::Unavailable;
    };
    if joint.effort_semantics == "torque" || joint.effort_semantics == "force" {
        EffortBound::Apply {
            limit,
            semantics: joint.effort_semantics.clone(),
            source: "operator effort_abs_max".into(),
        }
    } else {
        EffortBound::Unavailable
    }
}

fn is_sha256_hex(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn envelope(
    check: &mut CheckReport,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
) {
    let mut min_p = f64::INFINITY;
    let mut max_p = f64::NEG_INFINITY;
    let mut over = 0u64;
    let mut at = None;
    let mut worst = 0.0f64;
    for (time, position, _, _) in series {
        min_p = min_p.min(*position);
        max_p = max_p.max(*position);
        let low = joint.position_min.is_some_and(|bound| *position < bound);
        let high = joint.position_max.is_some_and(|bound| *position > bound);
        if low || high {
            over += 1;
            let exceed = joint
                .position_min
                .map(|bound| (bound - *position).max(0.0))
                .unwrap_or(0.0)
                .max(
                    joint
                        .position_max
                        .map(|bound| (*position - bound).max(0.0))
                        .unwrap_or(0.0),
                );
            if exceed >= worst {
                worst = exceed;
                at = Some(*time);
            }
        }
    }
    if min_p.is_finite() {
        check.observations.push(obs(
            subject,
            "position_range",
            json!({"min": min_p, "max": max_p, "unit": joint.position_unit}),
        ));
    }
    if joint.position_unit.is_empty() || joint.position_unit == "unspecified" {
        if joint.position_min.is_some() || joint.position_max.is_some() {
            check.observations.push(obs(
                subject,
                "position_envelope",
                json!("bound set but position unit is unspecified, so the bound was not applied"),
            ));
        }
        return;
    }
    if over > 0 {
        check.findings.push(violation(
            at,
            subject,
            &joint.requirement_id,
            format!(
                "{over} sample(s) are outside the configured position envelope in {}",
                joint.position_unit
            ),
            json!({"count": over, "worst_exceedance": worst, "unit": joint.position_unit}),
        ));
    }
    if let Some(limit) = joint.velocity_abs_max {
        if joint.velocity_unit.is_empty() || joint.velocity_unit == "unspecified" {
            check.observations.push(obs(
                subject,
                "velocity_envelope",
                json!("bound set but velocity unit is unspecified, so the bound was not applied"),
            ));
        } else {
            let mut count = 0u64;
            let mut worst_v = 0.0;
            let mut when = None;
            let mut present = false;
            for (time, _, velocity, _) in series {
                let Some(velocity) = velocity else { continue };
                present = true;
                if velocity.abs() > limit {
                    count += 1;
                    if velocity.abs() >= worst_v {
                        worst_v = velocity.abs();
                        when = Some(*time);
                    }
                }
            }
            if !present {
                check
                    .observations
                    .push(obs(subject, "velocity", json!("field absent")));
            } else if count > 0 {
                check.findings.push(violation(
                    when,
                    subject,
                    &joint.requirement_id,
                    format!(
                        "{count} sample(s) exceed the configured absolute velocity limit {limit} {}",
                        joint.velocity_unit
                    ),
                    json!({"count": count, "worst_abs": worst_v, "unit": joint.velocity_unit}),
                ));
            }
        }
    }
}

fn derivatives(
    check: &mut CheckReport,
    config: &Config,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
) {
    if !matches!(joint.position_unit.as_str(), "rad" | "m" | "deg" | "mm") {
        check.observations.push(obs(
            subject,
            "derivative",
            json!("not estimated; position unit is not rad, m, deg, or mm"),
        ));
        return;
    }
    if series.len() < config.numeric.min_samples_for_derivative.max(4) {
        check
            .observations
            .push(obs(subject, "derivative", json!("insufficient samples")));
        return;
    }
    let times: Vec<i64> = series.iter().map(|sample| sample.0).collect();
    let values: Vec<f64> = series.iter().map(|sample| sample.1).collect();
    let stats = backward_derivatives(&times, &values, config.integrity.max_gap_ns);
    let max_accel = stats
        .accel
        .iter()
        .copied()
        .fold(0.0_f64, |acc, value| acc.max(value.abs()));
    let max_jerk = stats
        .jerk
        .iter()
        .copied()
        .fold(0.0_f64, |acc, value| acc.max(value.abs()));
    check.observations.push(obs(
        subject,
        "estimated_accel_abs_max",
        json!({"value": max_accel, "unit": format!("{}/s^2", joint.position_unit), "skipped_gap": stats.skipped_gap, "skipped_nonpositive": stats.skipped_nonpositive}),
    ));
    check.observations.push(obs(
        subject,
        "estimated_jerk_abs_max",
        json!({"value": max_jerk, "unit": format!("{}/s^3", joint.position_unit)}),
    ));
    if let Some(limit) = config.numeric.accel_abs_max {
        if max_accel > limit {
            check.findings.push(violation(
                None,
                subject,
                &joint.requirement_id,
                format!(
                    "estimated absolute acceleration {max_accel} exceeds the configured bound {limit}"
                ),
                json!({"max_abs": max_accel, "limit": limit}),
            ));
        }
    }
    if let Some(limit) = config.numeric.jerk_abs_max {
        if max_jerk > limit {
            check.findings.push(violation(
                None,
                subject,
                &joint.requirement_id,
                format!("estimated absolute jerk {max_jerk} exceeds the configured bound {limit}"),
                json!({"max_abs": max_jerk, "limit": limit}),
            ));
        }
    }
}

struct DerivativeStats {
    accel: Vec<f64>,
    jerk: Vec<f64>,
    skipped_gap: u64,
    skipped_nonpositive: u64,
}

fn backward_derivatives(times: &[i64], values: &[f64], max_gap_ns: Option<u64>) -> DerivativeStats {
    let mut velocity = vec![None; values.len()];
    let mut skipped_gap = 0u64;
    let mut skipped_nonpositive = 0u64;
    for index in 1..values.len() {
        let dt = times[index] - times[index - 1];
        if dt <= 0 {
            skipped_nonpositive += 1;
            continue;
        }
        if max_gap_ns.is_some_and(|bound| dt as u64 > bound) {
            skipped_gap += 1;
            continue;
        }
        let dt_s = dt as f64 / 1.0e9;
        velocity[index] = Some((values[index] - values[index - 1]) / dt_s);
    }
    let mut accel = Vec::new();
    let mut accel_at = vec![None; values.len()];
    for index in 2..values.len() {
        let (Some(current), Some(previous)) = (velocity[index], velocity[index - 1]) else {
            continue;
        };
        let dt = times[index] - times[index - 1];
        if dt <= 0 {
            continue;
        }
        let value = (current - previous) / (dt as f64 / 1.0e9);
        accel_at[index] = Some(value);
        accel.push(value);
    }
    let mut jerk = Vec::new();
    for index in 3..values.len() {
        let (Some(current), Some(previous)) = (accel_at[index], accel_at[index - 1]) else {
            continue;
        };
        let dt = times[index] - times[index - 1];
        if dt <= 0 {
            continue;
        }
        jerk.push((current - previous) / (dt as f64 / 1.0e9));
    }
    DerivativeStats {
        accel,
        jerk,
        skipped_gap,
        skipped_nonpositive,
    }
}

fn tracking(
    check: &mut CheckReport,
    config: &Config,
    decoded: &DecodedRecording,
    link: &CommandLink,
    saturated: &BTreeSet<String>,
) {
    if link.relationship != "same_joint_names_position" {
        check.observations.push(obs(
            "tracking",
            "relationship",
            json!(format!("{} is not implemented", link.relationship)),
        ));
        return;
    }
    let window = match config.tracking.align_window_ns {
        Some(window) => window,
        None => {
            check.observations.push(obs(
                "tracking",
                "align_window_ns",
                json!("not configured, so residuals were not computed"),
            ));
            return;
        }
    };
    let commands = timed_positions(decoded, &link.command_topic, config);
    let observed = timed_positions(decoded, &link.observation_topic, config);
    if commands.is_empty() || observed.is_empty() {
        check.applicability = "inconclusive".into();
        check.applicability_reason = format!(
            "command topic {} has {} positioned samples and observation topic {} has {}",
            link.command_topic,
            commands.values().map(Vec::len).sum::<usize>(),
            link.observation_topic,
            observed.values().map(Vec::len).sum::<usize>()
        );
        return;
    }
    let mut unmatched = 0u64;
    let mut tracked: BTreeSet<String> = BTreeSet::new();
    for (joint, command_series) in &commands {
        let Some(observation_series) = observed.get(joint) else {
            check.observations.push(obs(
                joint,
                "tracking",
                json!("joint absent from observation topic"),
            ));
            continue;
        };
        let mut worst = 0.0f64;
        let mut worst_at = None;
        let mut over = 0u64;
        let mut matched = 0u64;
        for (time, command) in command_series {
            let Some((observed_value, _)) = nearest(observation_series, *time, window) else {
                unmatched += 1;
                continue;
            };
            matched += 1;
            let residual = (observed_value - *command).abs();
            if residual >= worst {
                worst = residual;
                worst_at = Some(*time);
            }
            if config
                .tracking
                .position_residual_max
                .is_some_and(|limit| residual > limit)
            {
                over += 1;
            }
        }
        let subject = format!("{}/{}", link.observation_topic, joint);
        check.observations.push(obs(
            &subject,
            "tracking_abs_max",
            json!({"value": worst, "matched": matched, "source": link.source}),
        ));
        if let Some(limit) = config.tracking.position_residual_max {
            if over > 0 {
                tracked.insert(subject.clone());
                check.findings.push(violation(
                    worst_at,
                    &subject,
                    "",
                    format!(
                        "{over} command sample(s) have an absolute position residual above the configured bound {limit}"
                    ),
                    json!({"count": over, "worst_abs": worst, "limit": limit, "window_ns": window}),
                ));
            }
        }
    }
    if config.tracking.require_match && unmatched > 0 {
        check.findings.push(violation(
            None,
            "tracking",
            "",
            format!(
                "{unmatched} command sample(s) have no observation inside the {window} ns window"
            ),
            json!({"count": unmatched, "window_ns": window}),
        ));
    } else if unmatched > 0 {
        check
            .observations
            .push(obs("tracking", "unmatched_commands", json!(unmatched)));
    }
    for subject in &tracked {
        let joint_name = subject.rsplit('/').next().unwrap_or(subject);
        if saturated
            .iter()
            .any(|item| item.ends_with(&format!("/{joint_name}")))
        {
            check.findings.push(Finding {
                kind: "suspected_cause".into(),
                severity: "warning".into(),
                timestamp_ns: None,
                subject: subject.clone(),
                requirement_id: String::new(),
                summary: "The joint is at its configured effort limit in the same recording as a tracking-bound violation. This is a suspected association, not an independently confirmed cause.".into(),
                evidence: json!({"saturated": true, "tracking_violation": true}),
            });
        }
    }
}

fn timed_positions(
    decoded: &DecodedRecording,
    topic: &str,
    config: &Config,
) -> BTreeMap<String, Vec<(i64, f64)>> {
    let mut out: BTreeMap<String, Vec<(i64, f64)>> = BTreeMap::new();
    for sample in decoded.joints.iter().filter(|sample| sample.topic == topic) {
        if sample.position.len() != sample.name.len() {
            continue;
        }
        let Some(time) = clock_of(config, &sample.time) else {
            continue;
        };
        for (name, position) in sample.name.iter().zip(&sample.position) {
            out.entry(name.clone()).or_default().push((time, *position));
        }
    }
    for series in out.values_mut() {
        series.sort_by_key(|sample| sample.0);
    }
    out
}

fn nearest(series: &[(i64, f64)], time: i64, window: u64) -> Option<(f64, i64)> {
    if series.is_empty() {
        return None;
    }
    let index = series.partition_point(|sample| sample.0 < time);
    let mut best: Option<(u64, i64, f64)> = None;
    let mut consider = |sample_time: i64, value: f64| {
        let delta = sample_time.abs_diff(time);
        if delta > window {
            return;
        }
        let replace = match best {
            None => true,
            Some((best_delta, best_time, _)) => {
                delta < best_delta || (delta == best_delta && sample_time < best_time)
            }
        };
        if replace {
            best = Some((delta, sample_time, value));
        }
    };
    if index < series.len() {
        consider(series[index].0, series[index].1);
    }
    if index > 0 {
        consider(series[index - 1].0, series[index - 1].1);
    }
    best.map(|(_, sample_time, value)| (value, sample_time))
}

fn contact(config: &Config, decoded: &DecodedRecording, path: &Path) -> CheckReport {
    let mut check = blank(
        "contact_grasp",
        vec![
            "shadow hold profile when configured".into(),
            "wrench samples whose measurement role is configured".into(),
        ],
        "Per-finger force direction is used only for the frozen shadow-hold finger sample. A wrist wrench without a qualified contact model does not receive that screen.".into(),
    );
    check.threshold_source =
        "shadow_hold requirements, or wrenches[].force_abs_max and torque_abs_max".into();
    check.limitations.extend([
        "The frozen 21006 screen is the existing post-close rule. It is not a new physical model and it does not confirm a measurement.".into(),
        "A topic name is not a force direction.".into(),
        "Frame resolution uses recorded transforms. A missing or non-unit rotation leaves the direction inconclusive.".into(),
    ]);
    if let Some(requirements) = &config.shadow_hold {
        let bytes = match std::fs::read(path) {
            Ok(bytes) => bytes,
            Err(err) => {
                check.applicability = "inconclusive".into();
                check.applicability_reason =
                    format!("shadow hold profile could not read the bag: {err}");
                return check;
            }
        };
        match crate::shadow_hold::check_recording(&bytes, requirements) {
            Ok(report) => {
                check.applicability = "applicable".into();
                check.applicability_reason =
                    "the recording matched the frozen shadow-hold finger profile".into();
                check.threshold_source = "frozen screening rule carried in the shadow_hold requirements: actuator cap, utilization, and vertical fraction".into();
                for reason in &report.prediction.refuse_reasons {
                    check.findings.push(violation(
                        None,
                        &report.trial_id,
                        "shadow_hold_v1",
                        format!("frozen post-close screen refuses the lift: {reason}"),
                        json!({"reason": reason, "decision": report.prediction.decision}),
                    ));
                }
                check.observations.push(obs(
                    &report.trial_id,
                    "known_21006_discrepancy_detected",
                    json!(report.known_discrepancy.detected),
                ));
                check.observations.push(obs(
                    &report.trial_id,
                    "scalar_accepts",
                    json!(report.scalar_baseline.would_accept),
                ));
                if report
                    .recorded_observation
                    .as_ref()
                    .and_then(|item| item.observed_first_lift_supports_weight)
                    == Some(false)
                {
                    check.findings.push(Finding {
                        kind: "recorded_observation".into(),
                        severity: "info".into(),
                        timestamp_ns: None,
                        subject: report.trial_id.clone(),
                        requirement_id: "shadow_hold_v1".into(),
                        summary: "The bag provenance says the first lift did not support object weight. This tool did not remeasure that outcome.".into(),
                        evidence: json!({"known_discrepancy": report.known_discrepancy.detected}),
                    });
                }
                check.limitations.push(
                    "The frozen grasp profile does not carry a separate sensor timestamp on the finding; the subject is the trial id.".into(),
                );
                return check;
            }
            Err(err) => {
                check.observations.push(obs(
                    "shadow_hold",
                    "profile_not_applied",
                    json!(err.to_string()),
                ));
            }
        }
    }
    if config.wrenches.is_empty() {
        if check.applicability.is_empty() {
            check.applicability = "unavailable".into();
            check.applicability_reason =
                "no shadow-hold profile and no wrench measurement were configured".into();
        }
        return check;
    }
    check.applicability = "applicable".into();
    check.applicability_reason =
        "configured wrench roles are applied; unmatched roles stay inconclusive".into();
    for wrench_cfg in &config.wrenches {
        let samples: Vec<_> = decoded
            .wrenches
            .iter()
            .filter(|sample| sample.topic == wrench_cfg.topic)
            .collect();
        if samples.is_empty() {
            check.applicability = "inconclusive".into();
            check.applicability_reason = format!(
                "configured wrench topic {} has no decoded samples",
                wrench_cfg.topic
            );
            continue;
        }
        let measurement = if wrench_cfg.measurement.is_empty() {
            "unspecified"
        } else {
            wrench_cfg.measurement.as_str()
        };
        if measurement == "per_finger_contact" && !wrench_cfg.qualified_contact_model {
            check.applicability = "inconclusive".into();
            check.applicability_reason = format!(
                "{} is configured as per-finger contact without a qualified contact model, so finger force direction was not applied",
                wrench_cfg.topic
            );
            continue;
        }
        if measurement == "per_finger_contact" && wrench_cfg.qualified_contact_model {
            check.applicability = "inconclusive".into();
            check.applicability_reason = format!(
                "{} names a qualified per-finger model, but a wrench stamp is not the shadow-hold finger sample of normal force, actuator effort, and contact wrench",
                wrench_cfg.topic
            );
            continue;
        }
        if measurement == "wrist_wrench" && !wrench_cfg.qualified_contact_model {
            check.limitations.push(format!(
                "Per-finger force assumptions were not applied to {} because the measurement is a wrist wrench without a qualified contact model.",
                wrench_cfg.topic
            ));
        }
        if measurement == "unspecified" {
            check.observations.push(obs(
                &wrench_cfg.topic,
                "measurement",
                json!("unspecified, so no force-direction screen was applied"),
            ));
        }
        apply_wrench_bounds(
            &mut check,
            config,
            wrench_cfg,
            &samples,
            &decoded.transforms,
        );
    }
    check
}

fn apply_wrench_bounds(
    check: &mut CheckReport,
    config: &Config,
    wrench_cfg: &super::WrenchConfig,
    samples: &[&realityos_ros2::native::WrenchSample],
    transforms: &[realityos_ros2::native::TransformSample],
) {
    let mut max_force = 0.0;
    let mut max_torque = 0.0;
    let mut force_over = 0u64;
    let mut torque_over = 0u64;
    let mut force_at = None;
    let mut torque_at = None;
    for sample in samples {
        let time = clock_of(config, &sample.time);
        let force = sample
            .force
            .iter()
            .fold(0.0f64, |acc, value| acc.max(value.abs()));
        let torque = sample
            .torque
            .iter()
            .fold(0.0f64, |acc, value| acc.max(value.abs()));
        if force >= max_force {
            max_force = force;
        }
        if torque >= max_torque {
            max_torque = torque;
        }
        if config.units.wrench_force == "n" {
            if let Some(limit) = wrench_cfg.force_abs_max {
                if force > limit {
                    force_over += 1;
                    force_at = time;
                }
            }
        }
        if config.units.wrench_torque == "nm" {
            if let Some(limit) = wrench_cfg.torque_abs_max {
                if torque > limit {
                    torque_over += 1;
                    torque_at = time;
                }
            }
        }
    }
    check.observations.push(obs(
        &wrench_cfg.topic,
        "wrench_component_abs_max",
        json!({"force": max_force, "torque": max_torque, "force_unit": config.units.wrench_force, "torque_unit": config.units.wrench_torque}),
    ));
    if wrench_cfg.force_abs_max.is_some() && config.units.wrench_force != "n" {
        check.observations.push(obs(
            &wrench_cfg.topic,
            "force_limit",
            json!("not applied; wrench_force unit is not n"),
        ));
    }
    if force_over > 0 {
        check.findings.push(violation(
            force_at,
            &wrench_cfg.topic,
            &wrench_cfg.requirement_id,
            format!("{force_over} sample(s) exceed the configured absolute force component bound"),
            json!({"count": force_over}),
        ));
    }
    if torque_over > 0 {
        check.findings.push(violation(
            torque_at,
            &wrench_cfg.topic,
            &wrench_cfg.requirement_id,
            format!(
                "{torque_over} sample(s) exceed the configured absolute torque component bound"
            ),
            json!({"count": torque_over}),
        ));
    }
    if let Some(gravity) = &config.gravity {
        let frame = if wrench_cfg.frame_id.is_empty() {
            samples
                .first()
                .map(|sample| sample.time.frame_id.as_str())
                .unwrap_or("")
        } else {
            wrench_cfg.frame_id.as_str()
        };
        if frame.is_empty() {
            check.observations.push(obs(
                &wrench_cfg.topic,
                "gravity_component",
                json!("inconclusive; wrench frame_id was not configured and the message frame is empty"),
            ));
        } else if let Some(sample) = samples.first() {
            match force_in_gravity_frame(sample.force, frame, &gravity.frame_id, transforms) {
                Ok(projected) => {
                    let norm = gravity
                        .direction
                        .iter()
                        .map(|component| component * component)
                        .sum::<f64>()
                        .sqrt();
                    let unit = [
                        gravity.direction[0] / norm,
                        gravity.direction[1] / norm,
                        gravity.direction[2] / norm,
                    ];
                    let along =
                        projected[0] * unit[0] + projected[1] * unit[1] + projected[2] * unit[2];
                    check.observations.push(obs(
                        &wrench_cfg.topic,
                        "force_along_configured_gravity",
                        json!(along),
                    ));
                }
                Err(reason) => check.observations.push(obs(
                    &wrench_cfg.topic,
                    "gravity_component",
                    json!(reason),
                )),
            }
        }
    }
}

fn force_in_gravity_frame(
    force: [f64; 3],
    from: &str,
    to: &str,
    transforms: &[TransformSample],
) -> Result<[f64; 3], String> {
    if from == to {
        return Ok(force);
    }
    if transforms.is_empty() {
        return Err(format!(
            "frames {from} and {to} were not resolved; no transform connects them"
        ));
    }
    let mut edges: Vec<(String, String, [f64; 4])> = Vec::new();
    for transform in transforms {
        let rotation = transform.rotation_xyzw;
        if rotate_vector(rotation, [1.0, 0.0, 0.0]).is_none() {
            return Err("a recorded rotation is not a unit quaternion".into());
        }
        edges.push((
            transform.child_frame_id.clone(),
            transform.time.frame_id.clone(),
            rotation,
        ));
        edges.push((
            transform.time.frame_id.clone(),
            transform.child_frame_id.clone(),
            conjugate(rotation),
        ));
    }
    let mut stack = vec![(from.to_string(), force, vec![from.to_string()])];
    let mut found = None;
    while let Some((frame, vector, path)) = stack.pop() {
        if frame == to {
            if found.is_some() {
                return Err("more than one transform path connects the frames".into());
            }
            found = Some(vector);
            continue;
        }
        if path.len() > 8 {
            continue;
        }
        for (start, end, rotation) in &edges {
            if start == &frame && !path.iter().any(|item| item == end) {
                let Some(rotated) = rotate_vector(*rotation, vector) else {
                    return Err("a recorded rotation is not a unit quaternion".into());
                };
                let mut next = path.clone();
                next.push(end.clone());
                stack.push((end.clone(), rotated, next));
            }
        }
    }
    found.ok_or_else(|| format!("frames {from} and {to} were not resolved"))
}

fn command(config: &Config, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "command_sequence",
        vec![
            "joint trajectory time_from_start".into(),
            "optional command id topic".into(),
            "CommandLedger duplicate command id rule".into(),
        ],
        "CommandLedger::check reports replayed command_id only when the same non-empty command id is presented again. Repeated joint targets without an id are not that condition and are not described as replay attacks.".into(),
    );
    check.threshold_source = "trajectory time_from_start monotonicity; CommandLedger duplicate id rule when command ids are present".into();
    check.limitations.push(
        "Repeated legitimate joint commands are not replay attacks. The ledger rule is applied only to configured command ids.".into(),
    );
    let mut used = false;
    for sample in &decoded.trajectories {
        used = true;
        let mut previous = None;
        let mut backwards = 0u64;
        for point in &sample.points {
            let Some(time) = point.time_from_start_ns else {
                continue;
            };
            if let Some(prior) = previous {
                if time < prior {
                    backwards += 1;
                }
            }
            previous = Some(time);
        }
        if backwards > 0 {
            check.findings.push(anomaly(
                clock_of(config, &sample.time),
                &sample.topic,
                format!(
                    "{backwards} joint trajectory point(s) have time_from_start earlier than the previous point"
                ),
                json!({"count": backwards}),
            ));
        }
    }
    if let Some(ids) = &config.command_ids {
        used = true;
        let mut ordered: Vec<&realityos_ros2::native::StringSample> = decoded
            .strings
            .iter()
            .filter(|sample| sample.topic == ids.topic)
            .collect();
        ordered.sort_by_key(|sample| (sample.log_time_ns, sample.sequence));
        if ordered.is_empty() {
            check
                .observations
                .push(obs(&ids.topic, "command_ids", json!(0)));
        } else {
            let hits = ledger_duplicate_ids(ordered.iter().map(|sample| sample.data.as_str()));
            if hits.is_empty() {
                check
                    .observations
                    .push(obs(&ids.topic, "duplicate_command_ids", json!(0)));
            } else {
                let summary = format!(
                    "{} command id(s) are repeated. CommandLedger::check reports this as replayed command_id. A repeated id is a ledger conflict, not a confirmed hostile replay.",
                    hits.len()
                );
                let finding = if ids.duplicate_is_requirement {
                    violation(
                        None,
                        &ids.topic,
                        "command_id",
                        summary,
                        json!({"ids": hits}),
                    )
                } else {
                    anomaly(None, &ids.topic, summary, json!({"ids": hits}))
                };
                check.findings.push(finding);
            }
        }
    }
    if config.command_observation.is_some() {
        used = true;
        check.observations.push(obs(
            "command",
            "repeated_joint_targets",
            json!("not classified as replayed command_id; no command id is present on the joint samples"),
        ));
    }
    if used {
        check.applicability = "applicable".into();
        check.applicability_reason =
            "configured command records were checked for sequence and command-id consistency"
                .into();
    } else {
        check.applicability = "unavailable".into();
        check.applicability_reason =
            "no trajectory, command id topic, or command relationship was configured".into();
    }
    check
}

fn ledger_duplicate_ids<'a>(ids: impl Iterator<Item = &'a str>) -> Vec<String> {
    let mut ledger = CommandLedger::new();
    let mut hits = Vec::new();
    let mut seen = HashSet::new();
    for (index, id) in ids.enumerate() {
        if id.is_empty() {
            continue;
        }
        let command = IdCommand {
            id: id.to_string(),
            sequence: index as i64 + 1,
            empty: Vec::new(),
        };
        let issues = ledger.check(&command, 0.0, None, &[], None, false, true);
        if issues.iter().any(|issue| issue == "replayed command_id") {
            if seen.insert(id.to_string()) {
                hits.push(id.to_string());
            }
        } else if let Err(err) = ledger.prepare(&command) {
            hits.push(format!("ledger prepare failed: {err}"));
        }
    }
    hits
}

struct IdCommand {
    id: String,
    sequence: i64,
    empty: Vec<String>,
}

impl ActuationCommand for IdCommand {
    fn command_id(&self) -> &str {
        &self.id
    }
    fn sequence(&self) -> i64 {
        self.sequence
    }
    fn issued_at_s(&self) -> f64 {
        0.0
    }
    fn expires_at_s(&self) -> f64 {
        1.0e9
    }
    fn allowed_action(&self) -> &[f64] {
        &[]
    }
    fn issuer_allowed_action(&self) -> &[f64] {
        &[]
    }
    fn certificate_status(&self) -> DecisionStatus {
        DecisionStatus::Refuse
    }
    fn issuer_certificate_status(&self) -> &str {
        "refuse"
    }
    fn issuer_physical_reason(&self) -> &str {
        ""
    }
    fn release_hash(&self) -> &str {
        ""
    }
    fn as_built_hash(&self) -> &str {
        ""
    }
    fn calibration_ids(&self) -> &[String] {
        &self.empty
    }
    fn acknowledged(&self) -> bool {
        false
    }
    fn sensor_snapshot_id(&self) -> &str {
        ""
    }
    fn sensor_packet_hash(&self) -> &str {
        ""
    }
    fn belief_snapshot_id(&self) -> &str {
        ""
    }
    fn payload_hash(&self) -> &str {
        ""
    }
    fn signature(&self) -> &str {
        ""
    }
    fn signer(&self) -> &str {
        ""
    }
    fn signing_scheme(&self) -> &str {
        ""
    }
    fn actuator_ids(&self) -> &[String] {
        &self.empty
    }
}

pub fn compare_reports(
    config: &Config,
    baseline: &Report,
    candidate: &Report,
) -> (Vec<Finding>, Vec<Observation>, Vec<String>) {
    let mut findings = Vec::new();
    let mut observations = Vec::new();
    let mut limitations = vec![
        "Both recordings are checked with the same config. The task and condition identities are that config, not a property inferred from the file names.".into(),
        "A requirement violation that is present in both recordings is not reported as a new regression.".into(),
        "Position deltas use the configured alignment. They are not a fleet-scale performance result.".into(),
    ];
    let base_keys = violation_keys(&baseline.checks);
    let cand_keys = violation_keys(&candidate.checks);
    let mut introduced: Vec<_> = cand_keys.difference(&base_keys).cloned().collect();
    introduced.sort();
    for (check_id, subject) in &introduced {
        findings.push(violation(
            None,
            subject,
            "",
            format!("requirement violation `{check_id}` / `{subject}` is present in the candidate and absent from the baseline"),
            json!({"check": check_id, "subject": subject}),
        ));
    }
    let mut resolved: Vec<_> = base_keys.difference(&cand_keys).cloned().collect();
    resolved.sort();
    for (check_id, subject) in &resolved {
        observations.push(obs(
            subject,
            "violation_absent_in_candidate",
            json!(check_id),
        ));
    }
    if config.compare.alignment != "normalized_time" && config.compare.alignment != "index" {
        limitations.push(format!(
            "alignment {} is not implemented; numeric position comparison is inconclusive",
            config.compare.alignment
        ));
    }
    (findings, observations, limitations)
}

pub fn position_deltas(
    config: &Config,
    baseline: &DecodedRecording,
    candidate: &DecodedRecording,
) -> (Vec<Finding>, Vec<Observation>, Vec<String>) {
    let mut findings = Vec::new();
    let mut observations = Vec::new();
    let mut limitations = Vec::new();
    let Some(window) = config.compare.align_window_ns else {
        return (findings, observations, limitations);
    };
    if config.topics.joint_state.is_empty() {
        return (findings, observations, limitations);
    }
    for topic in &config.topics.joint_state {
        let base = timed_positions(baseline, topic, config);
        let cand = timed_positions(candidate, topic, config);
        let mut names: BTreeSet<_> = base.keys().cloned().collect();
        names.extend(cand.keys().cloned());
        for name in names {
            let subject = format!("{topic}/{name}");
            let (Some(base_series), Some(cand_series)) = (base.get(&name), cand.get(&name)) else {
                observations.push(obs(
                    &subject,
                    "joint_presence",
                    json!("present in only one recording"),
                ));
                continue;
            };
            let (base_series, cand_series) = if config.compare.alignment == "normalized_time" {
                (normalize(base_series), normalize(cand_series))
            } else {
                (base_series.clone(), cand_series.clone())
            };
            let mut worst = 0.0f64;
            let mut matched = 0u64;
            for (time, value) in &cand_series {
                let Some((other, _)) = nearest(&base_series, *time, window) else {
                    continue;
                };
                matched += 1;
                worst = worst.max((value - other).abs());
            }
            observations.push(obs(
                &subject,
                "max_abs_position_delta",
                json!({"value": worst, "matched": matched, "alignment": config.compare.alignment}),
            ));
            if let Some(limit) = config.compare.max_position_delta {
                if worst > limit {
                    findings.push(violation(
                        None,
                        &subject,
                        &config.compare.requirement_id,
                        format!(
                            "maximum absolute position difference {worst} exceeds the configured comparison bound {limit}"
                        ),
                        json!({"worst": worst, "limit": limit, "matched": matched}),
                    ));
                }
            }
        }
    }
    if config.compare.alignment == "normalized_time" {
        limitations.push(
            "Normalized time subtracts each recording's first sample time on the configured clock. It does not synchronize external clocks.".into(),
        );
    }
    (findings, observations, limitations)
}

fn normalize(series: &[(i64, f64)]) -> Vec<(i64, f64)> {
    let Some(origin) = series.first().map(|sample| sample.0) else {
        return Vec::new();
    };
    series
        .iter()
        .map(|(time, value)| (time - origin, *value))
        .collect()
}

fn violation_keys(checks: &[CheckReport]) -> BTreeSet<(String, String)> {
    checks
        .iter()
        .flat_map(|check| {
            check.findings.iter().filter_map(|finding| {
                if finding.kind == "requirement_violation" {
                    Some((check.id.clone(), finding.subject.clone()))
                } else {
                    None
                }
            })
        })
        .collect()
}

pub fn joint_position_fingerprint(samples: &[JointSample]) -> String {
    let mut ordered = samples.to_vec();
    ordered.sort_by(|left, right| {
        left.time
            .log_time_ns
            .cmp(&right.time.log_time_ns)
            .then(left.time.sequence.cmp(&right.time.sequence))
    });
    let mut hasher = Sha256::new();
    for sample in &ordered {
        hasher.update(sample.topic.as_bytes());
        hasher.update([0]);
        for name in &sample.name {
            hasher.update(name.as_bytes());
            hasher.update([0]);
        }
        for value in &sample.position {
            hasher.update(&value.to_le_bytes());
        }
    }
    hex::encode(hasher.finalize())
}

fn push_joint_times(
    into: &mut BTreeMap<String, Vec<(i64, u32)>>,
    samples: &[JointSample],
    config: &Config,
) {
    for sample in samples {
        push_time(into, &sample.topic, &sample.time, config);
    }
}

fn push_time(
    into: &mut BTreeMap<String, Vec<(i64, u32)>>,
    topic: &str,
    time: &SampleTime,
    config: &Config,
) {
    if let Some(stamp) = clock_of(config, time) {
        into.entry(topic.to_string())
            .or_default()
            .push((stamp, time.sequence));
    }
}

fn clock_of(config: &Config, time: &SampleTime) -> Option<i64> {
    match config.clock.domain.as_str() {
        "log_time" => i64::try_from(time.log_time_ns).ok(),
        "publish_time" => i64::try_from(time.publish_time_ns).ok(),
        "header_stamp" => time.header_ns,
        _ => None,
    }
}

fn median_u64(values: &mut [u64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_unstable();
    let mid = values.len() / 2;
    if values.len() % 2 == 1 {
        Some(values[mid] as f64)
    } else {
        Some((values[mid - 1] as f64 + values[mid] as f64) / 2.0)
    }
}

fn blank(id: &str, inputs: Vec<String>, assumptions: &str) -> CheckReport {
    CheckReport {
        id: id.into(),
        inputs,
        assumptions: vec![assumptions.into()],
        applicability: String::new(),
        applicability_reason: String::new(),
        threshold_source: String::new(),
        findings: Vec::new(),
        observations: Vec::new(),
        limitations: Vec::new(),
        reproduction: REPRO.into(),
    }
}

fn obs(subject: &str, name: &str, value: Value) -> Observation {
    Observation {
        subject: subject.into(),
        name: name.into(),
        value,
    }
}

fn anomaly(timestamp_ns: Option<i64>, subject: &str, summary: String, evidence: Value) -> Finding {
    Finding {
        kind: "anomaly".into(),
        severity: "warning".into(),
        timestamp_ns,
        subject: subject.into(),
        requirement_id: String::new(),
        summary,
        evidence,
    }
}

fn violation(
    timestamp_ns: Option<i64>,
    subject: &str,
    requirement_id: &str,
    summary: String,
    evidence: Value,
) -> Finding {
    Finding {
        kind: "requirement_violation".into(),
        severity: "fail".into(),
        timestamp_ns,
        subject: subject.into(),
        requirement_id: requirement_id.into(),
        summary,
        evidence,
    }
}

pub fn attach_position_deltas(
    config: &Config,
    baseline: &DecodedRecording,
    candidate: &DecodedRecording,
    findings: &mut Vec<Finding>,
    observations: &mut Vec<Observation>,
    limitations: &mut Vec<String>,
) {
    let (extra_findings, extra_observations, extra_limitations) =
        position_deltas(config, baseline, candidate);
    findings.extend(extra_findings);
    observations.extend(extra_observations);
    limitations.extend(extra_limitations);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regression::TrackingConfig;
    use realityos_ros2::native::{
        ChannelInspection, JointSample, SampleTime, StringSample, TwistSample, WrenchSample,
    };

    fn config() -> Config {
        Config {
            schema: super::super::SCHEMA.into(),
            robot_id: "fixture".into(),
            component_ids: vec!["arm".into()],
            task_id: "move".into(),
            condition_id: "bench".into(),
            recording_class: "synthetic_fixture".into(),
            semantics_source: "unit test".into(),
            clock: super::super::ClockConfig {
                domain: "log_time".into(),
                compare_header_and_log: false,
                note: String::new(),
            },
            units: super::super::UnitConfig {
                joint_position: "rad".into(),
                wrench_force: "n".into(),
                wrench_torque: "nm".into(),
                ..super::super::UnitConfig::default()
            },
            gravity: None,
            topics: super::super::TopicConfig {
                joint_state: vec!["/joint_states".into(), "/joint_cmd".into()],
                ..super::super::TopicConfig::default()
            },
            joints: vec![super::super::JointConfig {
                name: "j1".into(),
                identity: "fixture/j1".into(),
                joint_type: "revolute".into(),
                position_unit: "rad".into(),
                position_min: Some(-1.0),
                position_max: Some(1.0),
                velocity_unit: String::new(),
                velocity_abs_max: None,
                effort_abs_max: None,
                effort_semantics: "unavailable".into(),
                requirement_id: "j1_position".into(),
                topics: Vec::new(),
                effort_claim: None,
            }],
            wrenches: Vec::new(),
            twists: Vec::new(),
            command_observation: None,
            command_ids: None,
            integrity: super::super::IntegrityConfig {
                expected_topics: vec!["/joint_states".into()],
                max_gap_ns: Some(50_000_000),
                stale_ns: None,
            },
            tracking: TrackingConfig::default(),
            numeric: super::super::NumericConfig::default(),
            compare: super::super::CompareConfig::default(),
            shadow_hold: None,
        }
    }

    fn joint(
        topic: &str,
        time: u64,
        sequence: u32,
        position: f64,
        effort: Vec<f64>,
    ) -> JointSample {
        JointSample {
            topic: topic.into(),
            time: SampleTime {
                log_time_ns: time,
                publish_time_ns: time,
                header_ns: Some(time as i64),
                frame_id: "base".into(),
                sequence,
            },
            name: vec!["j1".into()],
            position: vec![position],
            velocity: Vec::new(),
            effort,
        }
    }

    fn inspection(topics: &[(&str, &str, &str)]) -> Inspection {
        Inspection {
            profile: "ros2".into(),
            library: "test".into(),
            summary_present: true,
            start_time_ns: Some(0),
            end_time_ns: Some(1),
            duration_ns: Some(1),
            message_count: Some(topics.len() as u64),
            chunk_count: 0,
            compression: Vec::new(),
            max_uncompressed_chunk_bytes: 0,
            max_compressed_chunk_bytes: 0,
            channels: topics
                .iter()
                .enumerate()
                .map(|(index, (topic, schema, status))| ChannelInspection {
                    id: index as u16,
                    topic: (*topic).into(),
                    schema_name: (*schema).into(),
                    schema_encoding: "ros2msg".into(),
                    message_encoding: "cdr".into(),
                    message_count: Some(1),
                    schema_text_bytes: 1,
                    support: realityos_ros2::native::ChannelSupport {
                        status: (*status).into(),
                        kind: None,
                        unsupported_fields: Vec::new(),
                        notes: Vec::new(),
                    },
                })
                .collect(),
            notes: Vec::new(),
        }
    }

    #[test]
    fn nearest_sample_respects_the_window_and_an_earlier_tie() {
        let series = [(10, 1.0), (30, 2.0), (50, 3.0)];
        assert_eq!(nearest(&series, 20, 10), Some((1.0, 10)));
        assert_eq!(nearest(&series, 40, 10), Some((2.0, 30)));
        assert_eq!(nearest(&series, 40, 9), None);
        assert_eq!(nearest(&series, 30, 0), Some((2.0, 30)));
    }

    #[test]
    fn gap_with_contiguous_sequence_is_not_a_proven_drop() {
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 10_000_000, 2, 0.0, vec![]),
                joint("/joint_states", 200_000_000, 3, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &config(),
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        let gap = report
            .findings
            .iter()
            .find(|finding| {
                finding.summary.contains("recording gap")
                    || finding.summary.contains("not a proven dropped")
            })
            .expect("gap finding");
        assert!(gap.summary.contains("not a proven dropped sensor message"));
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "proven_sensor_drop" && item.value == "unavailable"));
        assert!(!report
            .findings
            .iter()
            .any(|finding| finding.summary.contains("sequence jump")));
    }

    #[test]
    fn sequence_jump_is_not_a_sensor_drop() {
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 10_000_000, 2, 0.0, vec![]),
                joint("/joint_states", 20_000_000, 5, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &config(),
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        let jump = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("recorder sequence"))
            .expect("jump");
        assert!(jump.summary.contains("not proof"));
    }

    #[test]
    fn position_envelope_and_unavailable_effort_stay_distinct() {
        let mut cfg = config();
        cfg.joints[0].effort_abs_max = Some(1.0);
        cfg.joints[0].effort_semantics = "unavailable".into();
        let decoded = DecodedRecording {
            joints: vec![joint("/joint_states", 0, 1, 2.0, vec![50.0])],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        assert!(report.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.summary.contains("position envelope")
        }));
        assert!(!report
            .findings
            .iter()
            .any(|finding| finding.summary.contains("effort")
                && finding.kind == "requirement_violation"));
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "effort_semantics"));
    }

    #[test]
    fn constant_acceleration_backward_difference_is_exact() {
        let dt = 100_000_000i64;
        let accel = 2.0;
        let mut times = Vec::new();
        let mut values = Vec::new();
        for index in 0..6 {
            let t = index as f64 * 0.1;
            times.push(index * dt);
            values.push(0.5 * accel * t * t);
        }
        let stats = backward_derivatives(&times, &values, None);
        assert!(stats.accel.iter().all(|value| (value - accel).abs() < 1e-9));
        assert!(stats.jerk.iter().all(|value| value.abs() < 1e-8));
    }

    #[test]
    fn wrist_wrench_does_not_apply_the_finger_screen() {
        let mut cfg = config();
        cfg.wrenches.push(super::super::WrenchConfig {
            topic: "/ft".into(),
            frame_id: "wrist".into(),
            measurement: "wrist_wrench".into(),
            qualified_contact_model: false,
            force_abs_max: None,
            torque_abs_max: None,
            requirement_id: String::new(),
        });
        let decoded = DecodedRecording {
            wrenches: vec![WrenchSample {
                topic: "/ft".into(),
                time: SampleTime {
                    log_time_ns: 1,
                    publish_time_ns: 1,
                    header_ns: Some(1),
                    frame_id: "wrist".into(),
                    sequence: 1,
                },
                force: [10.0, 0.0, 0.0],
                torque: [0.0; 3],
            }],
            ..DecodedRecording::default()
        };
        let report = contact(&cfg, &decoded, Path::new("unused"));
        assert!(!report
            .findings
            .iter()
            .any(|finding| finding.summary.contains("pinch")
                || finding.summary.contains("per-finger force direction")));
        assert!(report
            .limitations
            .iter()
            .any(|item| item.contains("Per-finger force assumptions were not applied")));
    }

    #[test]
    fn repeated_joint_targets_are_not_replayed_command_ids() {
        let mut cfg = config();
        cfg.command_observation = Some(CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_cmd", 0, 1, 0.2, vec![]),
                joint("/joint_cmd", 10_000_000, 2, 0.2, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = command(&cfg, &decoded);
        assert!(!report
            .findings
            .iter()
            .any(|finding| finding.summary.contains("replayed command_id")));
        assert!(report
            .limitations
            .iter()
            .any(|item| item.contains("not replay attacks")));
    }

    #[test]
    fn duplicate_command_id_uses_the_ledger_rule() {
        let mut cfg = config();
        cfg.command_ids = Some(super::super::CommandIdConfig {
            topic: "/command_id".into(),
            duplicate_is_requirement: false,
        });
        let decoded = DecodedRecording {
            strings: vec![
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 1,
                    publish_time_ns: 1,
                    sequence: 1,
                    data: "cmd-a".into(),
                },
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 2,
                    publish_time_ns: 2,
                    sequence: 2,
                    data: "cmd-a".into(),
                },
            ],
            ..DecodedRecording::default()
        };
        let report = command(&cfg, &decoded);
        let finding = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("replayed command_id"))
            .expect("ledger phrase");
        assert!(!finding.summary.to_lowercase().contains("attack"));
        assert_eq!(finding.kind, "anomaly");
    }

    #[test]
    fn frozen_21006_remains_a_screen_finding_and_not_a_confirmed_failure() {
        let root = crate::shadow_hold::repo_root_from_manifest();
        let packed = crate::shadow_hold::pack_frozen_trial(
            &root,
            "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/RESULT.json",
            "docs/superpowers/evidence/grasp-lift-wrench-trace-20261103/FREEZE.json",
            "robots/bundles/arm_gripper_lift/model.xml",
            "v7:grasp_fixture:arm_gripper_lift:pinch_grasp_lift:21006:21",
        )
        .expect("pack");
        let dir = std::env::temp_dir().join(format!("realityos-21006-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("trace.mcap");
        std::fs::write(&path, &packed.mcap).unwrap();
        let mut cfg = config();
        cfg.shadow_hold = Some(packed.requirements);
        cfg.recording_class = "simulated_recording".into();
        let checks = run_checks(&cfg, &inspection(&[]), &DecodedRecording::default(), &path);
        let contact = checks
            .iter()
            .find(|check| check.id == "contact_grasp")
            .expect("contact");
        assert!(contact
            .observations
            .iter()
            .any(|item| { item.name == "known_21006_discrepancy_detected" && item.value == true }));
        assert!(contact
            .findings
            .iter()
            .any(|finding| finding.summary.contains("saturated_horizontal_pinch")));
        assert!(!contact
            .findings
            .iter()
            .any(|finding| finding.kind == "independently_confirmed_failure"));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn missing_expected_topic_is_a_requirement_violation() {
        let report = integrity(&config(), &inspection(&[]), &DecodedRecording::default());
        assert!(report.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                && finding.summary.contains("not in the recording")
        }));
    }

    #[test]
    fn a_joint_absent_from_one_state_topic_is_not_a_violation() {
        let mut cfg = config();
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.2, vec![]),
                JointSample {
                    topic: "/gripper".into(),
                    time: SampleTime {
                        log_time_ns: 0,
                        publish_time_ns: 0,
                        header_ns: None,
                        frame_id: String::new(),
                        sequence: 1,
                    },
                    name: vec!["other_gripper".into()],
                    position: vec![0.0],
                    velocity: vec![],
                    effort: vec![],
                },
            ],
            ..DecodedRecording::default()
        };
        cfg.topics.joint_state.push("/gripper".into());
        let report = motion(&cfg, &decoded);
        assert!(
            !report
                .findings
                .iter()
                .any(|finding| finding.summary.contains("does not appear")),
            "{:?}",
            report.findings
        );
        assert!(report.observations.iter().any(|item| {
            item.name == "unconfigured_joint" && item.value == json!("other_gripper")
        }));
        cfg.topics.joint_state.push("/missing".into());
        cfg.joints[0].topics = vec!["/joint_states".into(), "/missing".into()];
        let required = motion(&cfg, &decoded);
        assert!(required.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                && finding.summary.contains("required on /missing")
        }));
    }

    fn effort_claim(identity: &str, applicable: bool, rights: &str) -> super::super::EffortClaim {
        super::super::EffortClaim {
            schema: "ed.local-limit-claim/v1".into(),
            project_id: "realityos-shadow-local".into(),
            decision_subject: identity.into(),
            component_identity: identity.into(),
            quantity: "effort".into(),
            unit: "nm".into(),
            value: 1.0,
            uncertainty_note: "fixture value with no measurement uncertainty".into(),
            rights_permitted_use: rights.into(),
            source_id: "fixture-policy:actuator-limit".into(),
            source_revision: "v1".into(),
            evidence_sha256: "cd".repeat(32),
            original_evidence_sha256: "ab".repeat(32),
            applicable,
            conflicts: Vec::new(),
            reason: if applicable {
                "applicable to the named decision subject".into()
            } else {
                "rights do not grant local_engineering_use; possession is not permission".into()
            },
        }
    }

    #[test]
    fn a_permitted_effort_claim_changes_an_unavailable_check() {
        let decoded = DecodedRecording {
            joints: vec![joint("/joint_states", 0, 1, 0.0, vec![5.0])],
            ..DecodedRecording::default()
        };
        let without = motion(&config(), &decoded);
        assert!(!without.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.summary.contains("torque")
        }));
        let mut permitted = config();
        permitted.joints[0].effort_claim = Some(
            serde_json::from_str(include_str!("fixture_j1_effort_claim.json"))
                .expect("judged effort claim"),
        );
        let with_claim = motion(&permitted, &decoded);
        assert!(with_claim.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                && finding.summary.contains("fixture-policy:actuator-limit@v1")
        }));
        let mut other_machine = config();
        other_machine.joints[0].effort_claim = Some(effort_claim(
            "dual_arx_r5a/left_joint1",
            true,
            "local_engineering_use",
        ));
        let withheld = motion(&other_machine, &decoded);
        assert!(!withheld.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.summary.contains("torque")
        }));
        assert!(withheld
            .observations
            .iter()
            .any(|item| item.name == "effort_claim"));
    }

    #[test]
    fn a_synthetic_position_change_on_a_later_topic_is_a_comparison_violation() {
        let mut cfg = config();
        cfg.compare.alignment = "normalized_time".into();
        cfg.compare.align_window_ns = Some(1_000_000);
        cfg.compare.max_position_delta = Some(0.1);
        cfg.compare.requirement_id = "synthetic_position_delta".into();
        let baseline = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, 0.0, vec![]),
                joint("/joint_cmd", 1_000, 1, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let within = DecodedRecording {
            joints: vec![
                joint("/joint_states", 9_000, 1, 0.0, vec![]),
                joint("/joint_cmd", 9_000, 1, 0.05, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let (quiet, observations, _) = position_deltas(&cfg, &baseline, &within);
        assert!(quiet.is_empty(), "{quiet:?}");
        assert!(observations.iter().any(|item| {
            item.subject == "/joint_cmd/j1" && item.name == "max_abs_position_delta"
        }));
        let shifted = DecodedRecording {
            joints: vec![
                joint("/joint_states", 9_000, 1, 0.0, vec![]),
                joint("/joint_cmd", 9_000, 1, 0.25, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let (findings, _, _) = position_deltas(&cfg, &baseline, &shifted);
        let finding = findings
            .iter()
            .find(|finding| finding.subject == "/joint_cmd/j1")
            .expect("command-topic delta");
        assert_eq!(finding.kind, "requirement_violation");
        assert_eq!(finding.requirement_id, "synthetic_position_delta");
        assert!(findings
            .iter()
            .all(|item| item.subject != "/joint_states/j1"));
    }

    fn twist_sample(linear: [f64; 3]) -> TwistSample {
        TwistSample {
            topic: "/cmd_vel".into(),
            time: SampleTime {
                log_time_ns: 0,
                publish_time_ns: 0,
                header_ns: Some(0),
                frame_id: "base".into(),
                sequence: 1,
            },
            linear,
            angular: [0.0, 0.0, 0.0],
            stamped: false,
        }
    }

    #[test]
    fn a_twist_speed_bound_uses_the_configured_unit() {
        let mut cfg = config();
        cfg.joints.clear();
        cfg.topics.joint_state.clear();
        cfg.topics.twist = vec!["/cmd_vel".into()];
        cfg.units.twist_linear = "m/s".into();
        cfg.twists.push(super::super::TwistLimit {
            topic: "/cmd_vel".into(),
            component: "linear".into(),
            unit: "m/s".into(),
            abs_max: 1.0,
            requirement_id: "cmd_linear_speed".into(),
        });
        let decoded = DecodedRecording {
            twists: vec![twist_sample([2.0, 0.0, 0.0])],
            ..DecodedRecording::default()
        };
        let limited = motion(&cfg, &decoded);
        assert!(limited.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                && finding.requirement_id == "cmd_linear_speed"
                && finding.subject == "/cmd_vel/linear"
        }));
        cfg.twists.clear();
        let unnamed = motion(&cfg, &decoded);
        assert!(unnamed.findings.is_empty());
        assert!(unnamed.observations.iter().any(|item| {
            item.name == "twist_envelope"
                && item.value
                    == json!("no bound configured; the topic name was not used as a speed limit")
        }));
        cfg.twists.push(super::super::TwistLimit {
            topic: "/cmd_vel".into(),
            component: "linear".into(),
            unit: "m/s".into(),
            abs_max: 1.0,
            requirement_id: "cmd_linear_speed".into(),
        });
        cfg.units.twist_linear = "unspecified".into();
        let unspecified = motion(&cfg, &decoded);
        assert!(unspecified.findings.is_empty());
        assert!(unspecified
            .observations
            .iter()
            .any(|item| item.name == "twist_envelope"));
    }
}
