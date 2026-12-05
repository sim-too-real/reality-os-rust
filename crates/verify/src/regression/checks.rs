//! Check implementations. Each one states what it used and what it did not establish.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

use realityos_kernel::DecisionStatus;
use realityos_plant::{ActuationCommand, CommandLedger};
use realityos_ros2::frame::{conjugate, rotate_vector};
use realityos_ros2::native::{
    DecodedRecording, Inspection, JointSample, PoseSample, PoseValue, SampleTime, TransformSample,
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
        .chain(&config.topics.pose_array)
    {
        topics.insert(topic.clone());
    }
    for pose in &config.poses {
        topics.insert(pose.topic.clone());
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
    for topic in &config.integrity.expected_topics {
        topics.insert(topic.clone());
    }
    topics
}

pub fn run_checks(
    config: &Config,
    inspection: &Inspection,
    decoded: &DecodedRecording,
    path: &Path,
) -> Vec<CheckReport> {
    let mut checks = vec![
        integrity(config, inspection, decoded),
        motion(config, decoded),
        contact(config, decoded, path),
        command(config, decoded),
        end_effector_pose(config, decoded),
    ];
    if !config.dataset_use.intended_use.trim().is_empty() {
        checks.push(dataset_suitability(config, inspection, decoded, &checks));
    }
    checks
}

fn integrity(config: &Config, inspection: &Inspection, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "recording_integrity",
        vec![
            "channel summary".into(),
            "configured clock".into(),
            "mcap recorder sequence".into(),
            "decoded std_msgs/String payloads".into(),
        ],
        "Applicability of a gap or sequence finding requires the configured clock or the recorder sequence. A topic name is not used as a sensor-health signal.",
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
    note_recorded_strings(&mut check, config, decoded);
    note_header_log(&mut check, config, decoded);
    if config.clock.domain.is_empty() {
        return check;
    }
    let mut series: BTreeMap<String, Vec<(i64, u32, u64)>> = BTreeMap::new();
    let mut untimed_clock: BTreeMap<String, u64> = BTreeMap::new();
    push_joint_times(&mut series, &mut untimed_clock, &decoded.joints, config);
    for sample in &decoded.wrenches {
        push_time(
            &mut series,
            &mut untimed_clock,
            &sample.topic,
            &sample.time,
            config,
        );
    }
    for sample in &decoded.twists {
        push_time(
            &mut series,
            &mut untimed_clock,
            &sample.topic,
            &sample.time,
            config,
        );
    }
    for sample in &decoded.trajectories {
        push_time(
            &mut series,
            &mut untimed_clock,
            &sample.topic,
            &sample.time,
            config,
        );
    }
    for sample in &decoded.poses {
        push_time(
            &mut series,
            &mut untimed_clock,
            &sample.topic,
            &sample.time,
            config,
        );
    }
    for sample in &decoded.transforms {
        push_time(
            &mut series,
            &mut untimed_clock,
            &sample.topic,
            &sample.time,
            config,
        );
    }
    for sample in &decoded.strings {
        let stamp = match config.clock.domain.as_str() {
            "log_time" => i64::try_from(sample.log_time_ns).ok(),
            "publish_time" => i64::try_from(sample.publish_time_ns).ok(),
            _ => None,
        };
        if let Some(stamp) = stamp {
            series.entry(sample.topic.clone()).or_default().push((
                stamp,
                sample.sequence,
                sample.log_time_ns,
            ));
        } else {
            *untimed_clock.entry(sample.topic.clone()).or_default() += 1;
        }
    }
    let mut clock_series_withheld = false;
    let mut topics_in_series = BTreeSet::new();
    let mut stream_spans: Vec<(String, i64, i64, usize)> = Vec::new();
    for (topic, mut samples) in series {
        topics_in_series.insert(topic.clone());
        if let Some(skipped) = untimed_clock.get(&topic).copied() {
            clock_series_withheld = true;
            check.observations.push(obs(
                &topic,
                "untimed_clock_samples",
                json!({
                    "clock": config.clock.domain,
                    "timed": samples.len(),
                    "untimed": skipped,
                }),
            ));
            continue;
        }
        samples.sort_by_key(|sample| sample.0);
        if let (Some(first), Some(last)) = (samples.first(), samples.last()) {
            stream_spans.push((topic.clone(), first.0, last.0, samples.len()));
            check.observations.push(obs(
                &topic,
                "stream_coverage",
                json!({
                    "clock": config.clock.domain,
                    "samples": samples.len(),
                    "first_ns": first.0,
                    "last_ns": last.0,
                }),
            ));
        }
        let mut gaps = Vec::new();
        let sequence_unused = samples.iter().all(|sample| sample.1 == 0);
        let mut worst_gap = 0u64;
        let mut worst_at = None;
        let mut intervals = Vec::new();
        for pair in samples.windows(2) {
            let (previous_time, _, _) = pair[0];
            let (time, _, _) = pair[1];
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
        samples.sort_by_key(|sample| sample.2);
        let mut sequence_jumps = 0u64;
        let mut duplicate_sequence = 0u64;
        let mut sequence_backwards = 0u64;
        let mut jump_at = None;
        let mut duplicate_at = None;
        let mut sequence_back_at = None;
        if !sequence_unused {
            for pair in samples.windows(2) {
                let (_, previous_seq, _) = pair[0];
                let (time, sequence, _) = pair[1];
                let delta = sequence as i64 - previous_seq as i64;
                if delta > 1 {
                    sequence_jumps += 1;
                    if jump_at.is_none() {
                        jump_at = Some(time);
                    }
                } else if delta == 0 {
                    duplicate_sequence += 1;
                    if duplicate_at.is_none() {
                        duplicate_at = Some(time);
                    }
                } else if delta < 0 {
                    sequence_backwards += 1;
                    if sequence_back_at.is_none() {
                        sequence_back_at = Some(time);
                    }
                }
            }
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
                jump_at,
                &topic,
                format!(
                    "{sequence_jumps} MCAP recorder sequence jump(s) are larger than 1. This is not proof that the sensor dropped a sample."
                ),
                json!({"count": sequence_jumps}),
            ));
        }
        if duplicate_sequence > 0 {
            check.findings.push(anomaly(
                duplicate_at,
                &topic,
                format!(
                    "{duplicate_sequence} repeated MCAP recorder sequence value(s). This is not a command-id replay."
                ),
                json!({"count": duplicate_sequence}),
            ));
        }
        if sequence_backwards > 0 {
            check.findings.push(anomaly(
                sequence_back_at,
                &topic,
                format!(
                    "{sequence_backwards} MCAP recorder sequence step(s) decrease. This is not proof that the sensor dropped a sample and it is not a command-id replay."
                ),
                json!({"count": sequence_backwards}),
            ));
        }
        if !intervals.is_empty() {
            let min_interval = intervals.iter().copied().min();
            let max_interval = intervals.iter().copied().max();
            if let Some(median) = median_u64(&mut intervals) {
                check
                    .observations
                    .push(obs(&topic, "median_interval_ns", json!(median)));
                check.observations.push(obs(
                    &topic,
                    "interval_span_ns",
                    json!({
                        "min_positive_interval_ns": min_interval,
                        "max_interval_ns": max_interval,
                        "note": "These are intervals on the configured clock. A short interval amplifies a backward difference. This is not a sampling-rate specification.",
                    }),
                ));
            }
        }
        check
            .observations
            .push(obs(&topic, "samples", json!(samples.len())));
    }
    for (topic, skipped) in &untimed_clock {
        if topics_in_series.contains(topic) {
            continue;
        }
        clock_series_withheld = true;
        check.observations.push(obs(
            topic,
            "untimed_clock_samples",
            json!({
                "clock": config.clock.domain,
                "timed": 0,
                "untimed": skipped,
            }),
        ));
    }
    note_clock_reversals(&mut check, config, decoded, &untimed_clock);
    if clock_series_withheld {
        check.limitations.push(
            "A decoded sample with no usable time on the configured clock was not placed in the gap or sequence series. Those results were not computed for that topic. This is not a proven sensor drop and not a requirement violation.".into(),
        );
        let reason = "a decoded sample has no usable time on the configured clock, so the gap and sequence series for that topic were not computed";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            let prior = check.applicability_reason.clone();
            check.applicability_reason = format!("{prior}; {reason}");
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    if config.clock.compare_header_and_log {
        if let Some(bound) = config.integrity.stale_ns {
            let mut skew = ClockSkew::default();
            for sample in &decoded.joints {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            for sample in &decoded.wrenches {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            for sample in &decoded.twists {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            for sample in &decoded.trajectories {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            for sample in &decoded.poses {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            for sample in &decoded.transforms {
                note_clock_skew(&mut skew, &sample.time, bound);
            }
            if skew.missing_header > 0 {
                check
                    .observations
                    .push(obs("clock", "header_absent", json!(skew.missing_header)));
                check.limitations.push(
                    "Samples with no header stamp were not compared with log time. Their absence is not a clock difference.".into(),
                );
            }
            if skew.stale > 0 {
                check.findings.push(anomaly(
                    skew.worst_log,
                    "header_vs_log",
                    format!(
                        "{count} sample(s) have header and log timestamps differing by more than {bound} ns. The clocks were configured as comparable. The largest absolute difference is {worst} ns. This is not a proven dropped sensor message.",
                        count = skew.stale,
                        worst = skew.worst
                    ),
                    json!({"count": skew.stale, "worst_ns": skew.worst}),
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
    if stream_spans.len() >= 2 {
        let continuous: Vec<_> = stream_spans
            .iter()
            .filter(|span| span.3 >= 2)
            .cloned()
            .collect();
        let overlap_source = if continuous.len() >= 2 {
            continuous.as_slice()
        } else {
            stream_spans.as_slice()
        };
        let overlap_start = overlap_source.iter().map(|span| span.1).max();
        let overlap_end = overlap_source.iter().map(|span| span.2).min();
        let overlap_ns = match (overlap_start, overlap_end) {
            (Some(start), Some(end)) if end >= start => Some(end - start),
            _ => None,
        };
        let streams: Vec<_> = stream_spans
            .iter()
            .map(|(topic, first, last, count)| {
                json!({
                    "topic": topic,
                    "first_ns": first,
                    "last_ns": last,
                    "samples": count,
                    "in_overlap": *count >= 2 || continuous.len() < 2,
                })
            })
            .collect();
        check.observations.push(obs(
            "recording",
            "cross_stream_coverage",
            json!({
                "clock": config.clock.domain,
                "streams": streams,
                "overlap_start_ns": overlap_start,
                "overlap_end_ns": overlap_end,
                "overlap_ns": overlap_ns,
                "overlap_empty": overlap_ns.is_none(),
                "single_sample_topics_excluded": continuous.len() >= 2,
                "note": "Overlap is the intersection of decoded streams that have at least two samples on the configured clock. A one-sample topic does not empty that intersection. The overlap is not proof that the streams observed one physical event, and a recorder timestamp is not a capture timestamp.",
            }),
        ));
    }
    if inspection.channels.iter().any(|channel| {
        channel.support.status == "bulk_skipped"
            || channel.schema_name.contains("Image")
            || channel.schema_name.contains("CameraInfo")
    }) {
        check.limitations.push(
            "Compressed image and camera-info payloads were not decoded. A recorder timestamp on those channels is not a capture timestamp, so vision-action alignment was not verified.".into(),
        );
    }
    check
}

#[derive(Default)]
struct ClockSkew {
    stale: u64,
    missing_header: u64,
    worst: u64,
    worst_log: Option<i64>,
}

fn note_clock_skew(skew: &mut ClockSkew, time: &SampleTime, bound: u64) {
    let Some(header) = time.header_ns else {
        skew.missing_header += 1;
        return;
    };
    let Ok(log) = i64::try_from(time.log_time_ns) else {
        return;
    };
    let delta = (log - header).unsigned_abs();
    if delta > bound {
        skew.stale += 1;
        if delta >= skew.worst {
            skew.worst = delta;
            skew.worst_log = Some(log);
        }
    }
}

fn motion(config: &Config, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "actuator_motion",
        vec![
            "configured joint identities".into(),
            "joint state position, velocity, and effort fields".into(),
        ],
        "Limits apply only where the config names the joint, the unit, and the numeric bound.",
    );
    check.threshold_source = "joints[].position_min, position_max, velocity_abs_max, effort_abs_max, tracking.position_residual_max, numeric.accel_abs_max, numeric.jerk_abs_max".into();
    check.limitations.extend([
        "Effort or torque saturation is unavailable unless effort_semantics is torque or force and effort_abs_max is set, or an applicable ed.local-limit-claim/v1 matches the joint identity. The topic name is not used. A claim that is not applicable withholds an operator effort bound.".into(),
        "Acceleration and jerk are backward differences on the configured clock. Intervals at or below zero, and intervals above integrity.max_gap_ns when that bound is set, are skipped. min_positive_dt_ns is the shortest interval used anywhere in the estimate. peak_dt_ns is the interval at the reported maximum, and peak_time_ns is that sample's time on the configured clock. The two intervals can differ. Neither value is a measured joint jerk. A command topic is labeled series command and is not observed joint motion.".into(),
        "A tracking residual above a configured bound is a requirement violation of that bound. It is not an independently confirmed mechanical failure. The observation records the command-clock time of the largest residual.".into(),
        "The JointState velocity array is reported as velocity_field_abs_max when it is present and aligned with the joint names. That recorded field is not a confirmed joint-speed measurement. The envelope is applied only when velocity_abs_max is set and velocity_unit is not unspecified.".into(),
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
    let mut absent_joint_topics = Vec::new();
    let mut motion_untimed = false;
    let mut motion_nonfinite = false;
    let mut derivative_bound_open = false;
    for topic in &config.topics.joint_state {
        let samples: Vec<&JointSample> = decoded
            .joints
            .iter()
            .filter(|sample| &sample.topic == topic)
            .collect();
        if samples.is_empty() {
            absent_joint_topics.push(topic.clone());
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
            let mut untimed = 0u64;
            let mut nonfinite = 0u64;
            for sample in &samples {
                let Some(index) = sample.name.iter().position(|name| name == &joint.name) else {
                    continue;
                };
                saw = true;
                if sample.position.len() != sample.name.len() {
                    continue;
                }
                let Some(time) = clock_of(config, &sample.time) else {
                    untimed += 1;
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
                if !position.is_finite()
                    || velocity.is_some_and(|value| !value.is_finite())
                    || effort.is_some_and(|value| !value.is_finite())
                {
                    nonfinite += 1;
                    continue;
                }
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
            if untimed > 0 {
                motion_untimed = true;
                check.observations.push(obs(
                    &subject,
                    "untimed_motion_samples",
                    json!({
                        "clock": config.clock.domain,
                        "untimed": untimed,
                        "timed": series.len(),
                    }),
                ));
                continue;
            }
            if nonfinite > 0 {
                motion_nonfinite = true;
                check.observations.push(obs(
                    &subject,
                    "nonfinite_motion_samples",
                    json!({
                        "nonfinite": nonfinite,
                        "finite": series.len(),
                    }),
                ));
                continue;
            }
            let role = series_role(config, topic);
            envelope(&mut check, &subject, joint, &series, role);
            derivatives(
                &mut check,
                config,
                &subject,
                joint,
                &series,
                role,
                &mut derivative_bound_open,
            );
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
    if motion_untimed {
        check.limitations.push(
            "A positioned sample with no usable time on the configured clock was not included in the envelope or the derivative. Those estimates were not computed for that joint. A missing time is not a requirement violation and not a confirmed cause.".into(),
        );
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
    let clock_residuals_withheld = if let Some(link) = &config.command_observation {
        tracking(&mut check, config, decoded, link, &saturated)
    } else {
        check.observations.push(obs(
            "tracking",
            "command_observation",
            json!("not configured"),
        ));
        None
    };
    let (twist_missing, twist_nonfinite) = apply_twists(&mut check, config, decoded);
    if !absent_joint_topics.is_empty() || twist_missing {
        let mut reasons = Vec::new();
        if !absent_joint_topics.is_empty() {
            reasons.push(format!(
                "configured joint-state topic(s) {} have no decoded samples",
                absent_joint_topics.join(", ")
            ));
        }
        if twist_missing {
            reasons.push("a configured twist topic has no decoded samples".into());
        }
        check.applicability = "inconclusive".into();
        check.applicability_reason = reasons.join("; ");
    }
    if twist_nonfinite {
        check.limitations.push(
            "A non-finite twist component is not a measured speed. The bound was not applied to the other samples. This is not a requirement violation.".into(),
        );
        let reason =
            "a twist sample has a non-finite component, so the speed bound was not applied";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            let prior = check.applicability_reason.clone();
            check.applicability_reason = format!("{prior}; {reason}");
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    if motion_nonfinite {
        check.limitations.push(
            "A non-finite position, velocity, or effort is not a measured value. The envelope, derivative, and effort for that joint were not computed from the other samples. This is not a requirement violation and not a confirmed cause.".into(),
        );
        let reason = "a configured joint has a non-finite position, velocity, or effort, so the envelope and derivative were not computed";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            let prior = check.applicability_reason.clone();
            check.applicability_reason = format!("{prior}; {reason}");
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    if motion_untimed {
        let reason = "a configured joint has positioned samples with no usable time on the configured clock, so the envelope and derivative were not computed";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            let prior = check.applicability_reason.clone();
            check.applicability_reason = format!("{prior}; {reason}");
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    if derivative_bound_open {
        let reason = "a configured acceleration or jerk bound was not evaluated because that estimate was not computed";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            if !check.applicability_reason.contains(reason) {
                let prior = check.applicability_reason.clone();
                check.applicability_reason = format!("{prior}; {reason}");
            }
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    if let Some(reason) = clock_residuals_withheld {
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            let prior = check.applicability_reason.clone();
            check.applicability_reason = format!("{prior}; {reason}");
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
    }
    check
}

fn apply_twists(
    check: &mut CheckReport,
    config: &Config,
    decoded: &DecodedRecording,
) -> (bool, bool) {
    let mut limited = BTreeSet::new();
    let mut missing = false;
    let mut nonfinite_twist = false;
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
            missing = true;
            check
                .observations
                .push(obs(&limit.topic, "twist_samples", json!(0)));
            continue;
        }
        let mut count = 0u64;
        let mut worst = 0.0f64;
        let mut at = None;
        let mut chose_peak = false;
        let mut nonfinite = 0u64;
        for sample in samples {
            let vector = if limit.component == "linear" {
                sample.linear
            } else {
                sample.angular
            };
            if vector.iter().any(|value| !value.is_finite()) {
                nonfinite += 1;
                continue;
            }
            let magnitude = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
            if magnitude > limit.abs_max {
                count += 1;
                if !chose_peak || magnitude > worst {
                    chose_peak = true;
                    worst = magnitude;
                    at = clock_of(config, &sample.time);
                }
            }
        }
        if nonfinite > 0 {
            nonfinite_twist = true;
            check.observations.push(obs(
                &limit.topic,
                "nonfinite_twist_samples",
                json!({"component": limit.component, "nonfinite": nonfinite}),
            ));
            continue;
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
            if !decoded.twists.iter().any(|sample| &sample.topic == topic) {
                missing = true;
                check
                    .observations
                    .push(obs(topic, "twist_samples", json!(0)));
            }
            check.observations.push(obs(
                topic,
                "twist_envelope",
                json!("no bound configured; the topic name was not used as a speed limit"),
            ));
        }
    }
    (missing, nonfinite_twist)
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
    let fields_ok = claim.schema == "ed.local-limit-claim/v1"
        && claim.conflicts.is_empty()
        && claim.rights_permitted_use == "local_engineering_use"
        && claim.quantity == "effort"
        && !claim_semantics.is_empty()
        && identity_ok
        && is_sha256_hex(&claim.original_evidence_sha256)
        && operator_agrees
        && semantics_agree
        && claim.value.is_finite()
        && claim.value > 0.0
        && !claim.project_id.trim().is_empty()
        && !claim.source_id.trim().is_empty()
        && !claim.source_revision.trim().is_empty()
        && !claim.applicability_note.trim().is_empty()
        && !claim.uncertainty_note.trim().is_empty();
    let recomputed = super::local_limit_import_sha256(claim).ok();
    let hash_matches = recomputed.as_deref() == Some(claim.evidence_sha256.as_str());
    let file_checked = if claim.original_evidence_path.trim().is_empty() {
        None
    } else {
        match super::sha256_file(Path::new(&claim.original_evidence_path)) {
            Ok(hash) if hash == claim.original_evidence_sha256 => Some(true),
            _ => Some(false),
        }
    };
    let file_ok = file_checked != Some(false);
    if fields_ok && hash_matches && file_ok {
        let file_note = if file_checked == Some(true) {
            "original-file-checked"
        } else {
            "original-file-not-reread"
        };
        return EffortBound::Apply {
            limit: claim.value,
            semantics: claim_semantics.to_string(),
            source: format!(
                "{}@{}; import-hash-checked; {file_note}",
                claim.source_id, claim.source_revision
            ),
        };
    }
    let why = if !hash_matches {
        "evidence_sha256 does not match the import document; the declared hash and applicable flag were not trusted"
    } else if file_checked == Some(false) {
        "original evidence file was not read or its hash does not match original_evidence_sha256"
    } else if !identity_ok {
        "component identity does not match the decision subject"
    } else if claim.rights_permitted_use != "local_engineering_use" {
        "rights do not grant local_engineering_use; possession is not permission"
    } else if claim.reason.is_empty() {
        "the engineering-data claim is not applicable to this joint"
    } else {
        claim.reason.as_str()
    };
    EffortBound::Withheld(format!("effort bound withheld; {why}"))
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

fn series_role(config: &Config, topic: &str) -> &'static str {
    let link = config.command_observation.as_ref();
    let command = link.is_some_and(|item| item.command_topic == topic);
    let observation = link.is_some_and(|item| item.observation_topic == topic);
    match (command, observation) {
        (true, true) => "command_and_observation",
        (true, false) => "command",
        (false, true) => "observation",
        (false, false) => "recorded",
    }
}

fn envelope(
    check: &mut CheckReport,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
    role: &str,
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
            if at.is_none() || exceed > worst {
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
    report_velocity_field(check, subject, joint, series, role);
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
                    if when.is_none() || velocity.abs() > worst_v {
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

fn report_velocity_field(
    check: &mut CheckReport,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
    role: &str,
) {
    let mut count = 0u64;
    let mut worst = 0.0f64;
    let mut when = None;
    for (time, _, velocity, _) in series {
        let Some(velocity) = velocity else { continue };
        count += 1;
        if when.is_none() || velocity.abs() > worst {
            worst = velocity.abs();
            when = Some(*time);
        }
    }
    if count == 0 {
        return;
    }
    let unit_known = !joint.velocity_unit.is_empty() && joint.velocity_unit != "unspecified";
    let envelope_applied = unit_known && joint.velocity_abs_max.is_some();
    check.observations.push(obs(
        subject,
        "velocity_field_abs_max",
        json!({
            "value": worst,
            "samples": count,
            "peak_time_ns": when,
            "unit": if unit_known { joint.velocity_unit.as_str() } else { "unspecified" },
            "envelope": if envelope_applied { "applied" } else { "not applied" },
            "series": role,
            "confirmed_measurement": false,
        }),
    ));
}

fn derivatives(
    check: &mut CheckReport,
    config: &Config,
    subject: &str,
    joint: &super::JointConfig,
    series: &[(i64, f64, Option<f64>, Option<f64>)],
    role: &str,
    bound_open: &mut bool,
) {
    if !matches!(joint.position_unit.as_str(), "rad" | "m" | "deg" | "mm") {
        check.observations.push(obs(
            subject,
            "derivative",
            json!({"reason": "not estimated; position unit is not rad, m, deg, or mm", "series": role}),
        ));
        return;
    }
    if series.len() < config.numeric.min_samples_for_derivative.max(4) {
        check.observations.push(obs(
            subject,
            "derivative",
            json!({"reason": "insufficient samples", "series": role}),
        ));
        return;
    }
    let times: Vec<i64> = series.iter().map(|sample| sample.0).collect();
    let values: Vec<f64> = series.iter().map(|sample| sample.1).collect();
    let stats = backward_derivatives(&times, &values, config.integrity.max_gap_ns);
    if stats.accel.is_empty() {
        check.observations.push(obs(
            subject,
            "derivative",
            json!({"reason": "not computed; no interval produced an acceleration estimate", "skipped_gap": stats.skipped_gap, "skipped_nonpositive": stats.skipped_nonpositive, "series": role}),
        ));
        if !check
            .limitations
            .iter()
            .any(|item| item.contains("not a zero acceleration"))
        {
            check.limitations.push(
                "No interval produced an acceleration estimate. The skipped gaps and non-positive steps are not a zero acceleration or a zero jerk, and they are not a pass.".into(),
            );
        }
        if config.numeric.accel_abs_max.is_some() || config.numeric.jerk_abs_max.is_some() {
            *bound_open = true;
        }
        return;
    }
    let max_accel = stats
        .accel
        .iter()
        .copied()
        .fold(0.0_f64, |acc, value| acc.max(value.abs()));
    check.observations.push(obs(
        subject,
        "estimated_accel_abs_max",
        json!({"value": max_accel, "unit": format!("{}/s^2", joint.position_unit), "skipped_gap": stats.skipped_gap, "skipped_nonpositive": stats.skipped_nonpositive, "min_positive_dt_ns": stats.min_positive_dt_ns, "peak_dt_ns": stats.peak_accel_dt_ns, "peak_time_ns": stats.peak_accel_time_ns, "series": role}),
    ));
    if stats.jerk.is_empty() {
        check.observations.push(obs(
            subject,
            "derivative",
            json!({"reason": "jerk was not computed; there were not two consecutive acceleration estimates", "series": role}),
        ));
        if config.numeric.jerk_abs_max.is_some() {
            *bound_open = true;
        }
    } else {
        let max_jerk = stats
            .jerk
            .iter()
            .copied()
            .fold(0.0_f64, |acc, value| acc.max(value.abs()));
        check.observations.push(obs(
            subject,
            "estimated_jerk_abs_max",
            json!({"value": max_jerk, "unit": format!("{}/s^3", joint.position_unit), "min_positive_dt_ns": stats.min_positive_dt_ns, "peak_dt_ns": stats.peak_jerk_dt_ns, "peak_time_ns": stats.peak_jerk_time_ns, "series": role}),
        ));
        if let Some(limit) = config.numeric.jerk_abs_max {
            if max_jerk > limit {
                check.findings.push(violation(
                    stats.peak_jerk_time_ns,
                    subject,
                    &joint.requirement_id,
                    format!(
                        "estimated absolute jerk {max_jerk} on the {role} series exceeds the configured bound {limit}. The peak interval is {} ns. The shortest interval used in the estimate is {} ns. This is a backward difference, not an independently confirmed joint measurement.",
                        interval_ns(stats.peak_jerk_dt_ns),
                        interval_ns(stats.min_positive_dt_ns)
                    ),
                    json!({"max_abs": max_jerk, "limit": limit, "peak_time_ns": stats.peak_jerk_time_ns, "peak_dt_ns": stats.peak_jerk_dt_ns, "min_positive_dt_ns": stats.min_positive_dt_ns, "series": role}),
                ));
            }
        }
    }
    if let Some(limit) = config.numeric.accel_abs_max {
        if max_accel > limit {
            check.findings.push(violation(
                stats.peak_accel_time_ns,
                subject,
                &joint.requirement_id,
                format!(
                    "estimated absolute acceleration {max_accel} on the {role} series exceeds the configured bound {limit}. The peak interval is {} ns. The shortest interval used in the estimate is {} ns. This is a backward difference, not an independently confirmed joint measurement.",
                    interval_ns(stats.peak_accel_dt_ns),
                    interval_ns(stats.min_positive_dt_ns)
                ),
                json!({"max_abs": max_accel, "limit": limit, "peak_time_ns": stats.peak_accel_time_ns, "peak_dt_ns": stats.peak_accel_dt_ns, "min_positive_dt_ns": stats.min_positive_dt_ns, "series": role}),
            ));
        }
    }
}

fn interval_ns(value: Option<u64>) -> String {
    value.map_or_else(|| "absent".to_string(), |dt| dt.to_string())
}

struct HeaderLog {
    samples: u64,
    missing: u64,
    max_abs: u64,
    signed: i64,
    log_time: Option<i64>,
    deltas: Vec<i64>,
}

fn absorb_header(rows: &mut BTreeMap<String, HeaderLog>, topic: &str, time: &SampleTime) {
    let row = rows.entry(topic.to_string()).or_insert(HeaderLog {
        samples: 0,
        missing: 0,
        max_abs: 0,
        signed: 0,
        log_time: None,
        deltas: Vec::new(),
    });
    row.samples += 1;
    let Some(header) = time.header_ns else {
        row.missing += 1;
        return;
    };
    let Ok(log) = i64::try_from(time.log_time_ns) else {
        return;
    };
    let signed = header.saturating_sub(log);
    row.deltas.push(signed);
    let abs = signed.unsigned_abs();
    if row.log_time.is_none() || abs > row.max_abs {
        row.max_abs = abs;
        row.signed = signed;
        row.log_time = Some(log);
    }
}

fn note_header_log(check: &mut CheckReport, config: &Config, decoded: &DecodedRecording) {
    let mut rows: BTreeMap<String, HeaderLog> = BTreeMap::new();
    for sample in &decoded.joints {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    for sample in &decoded.wrenches {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    for sample in &decoded.twists {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    for sample in &decoded.trajectories {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    for sample in &decoded.poses {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    for sample in &decoded.transforms {
        absorb_header(&mut rows, &sample.topic, &sample.time);
    }
    if rows.is_empty() {
        return;
    }
    let bound_applied = config.clock.compare_header_and_log && config.integrity.stale_ns.is_some();
    check.limitations.push(
        "header_minus_log_ns is the header stamp minus the MCAP log time at the largest absolute difference on that topic. median_header_minus_log_ns is the middle of the samples that have a header, so a large median is an offset across the topic and not one extreme sample. It is not a proven sensor drop. The difference becomes an anomaly only when clock.compare_header_and_log is true and integrity.stale_ns is set.".into(),
    );
    for (topic, row) in &mut rows {
        let halves = header_offset_halves(&row.deltas);
        let median = median_i64(&mut row.deltas);
        let min_delta = row.deltas.iter().copied().min();
        let max_delta = row.deltas.iter().copied().max();
        check.observations.push(obs(
            topic,
            "header_vs_log",
            json!({
                "samples": row.samples,
                "header_absent": row.missing,
                "max_abs_delta_ns": row.max_abs,
                "header_minus_log_ns": row.signed,
                "log_time_ns": row.log_time,
                "median_header_minus_log_ns": median,
                "min_header_minus_log_ns": min_delta,
                "max_header_minus_log_ns": max_delta,
                "early_median_header_minus_log_ns": halves.map(|item| item.0),
                "late_median_header_minus_log_ns": halves.map(|item| item.1),
                "header_offset_drift_ns": halves.map(|item| item.1 - item.0),
                "bound_applied": bound_applied,
                "drift_note": "Drift is the late-half median minus the early-half median in log-time order. It is not a proven clock correction and it is not sensor latency.",
            }),
        ));
    }
}

fn header_offset_halves(deltas: &[i64]) -> Option<(f64, f64)> {
    if deltas.len() < 4 {
        return None;
    }
    let mid = deltas.len() / 2;
    let mut early = deltas[..mid].to_vec();
    let mut late = deltas[mid..].to_vec();
    Some((median_i64(&mut early)?, median_i64(&mut late)?))
}

fn median_i64(values: &mut [i64]) -> Option<f64> {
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

fn note_recorded_strings(check: &mut CheckReport, config: &Config, decoded: &DecodedRecording) {
    if decoded.strings.is_empty() {
        return;
    }
    check.limitations.push(
        "A std_msgs/String payload is recorded text. It is not read as a unit, a frame, a joint name, or a command id. A command-id topic still uses the separate CommandLedger rule.".into(),
    );
    let command_topic = config.command_ids.as_ref().map(|ids| ids.topic.as_str());
    let mut topics: BTreeMap<&str, Vec<&realityos_ros2::native::StringSample>> = BTreeMap::new();
    for sample in &decoded.strings {
        topics
            .entry(sample.topic.as_str())
            .or_default()
            .push(sample);
    }
    for (topic, samples) in topics {
        let first = &samples[0].data;
        let shown: String = first.chars().take(200).collect();
        check.observations.push(obs(
            topic,
            "string_field",
            json!({
                "count": samples.len(),
                "first_text": shown,
                "first_truncated": first.chars().count() > 200,
                "log_time_ns": samples[0].log_time_ns,
                "interpreted_as_units": false,
                "configured_as_command_id": command_topic == Some(topic),
            }),
        ));
    }
}

struct DerivativeStats {
    accel: Vec<f64>,
    jerk: Vec<f64>,
    skipped_gap: u64,
    skipped_nonpositive: u64,
    min_positive_dt_ns: Option<u64>,
    peak_accel_dt_ns: Option<u64>,
    peak_jerk_dt_ns: Option<u64>,
    peak_accel_time_ns: Option<i64>,
    peak_jerk_time_ns: Option<i64>,
}

fn backward_derivatives(times: &[i64], values: &[f64], max_gap_ns: Option<u64>) -> DerivativeStats {
    let mut velocity = vec![None; values.len()];
    let mut skipped_gap = 0u64;
    let mut skipped_nonpositive = 0u64;
    let mut min_positive_dt_ns = None;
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
        let dt_ns = dt as u64;
        min_positive_dt_ns = Some(min_positive_dt_ns.map_or(dt_ns, |prior: u64| prior.min(dt_ns)));
        let dt_s = dt as f64 / 1.0e9;
        velocity[index] = Some((values[index] - values[index - 1]) / dt_s);
    }
    let mut accel = Vec::new();
    let mut accel_at = vec![None; values.len()];
    let mut peak_accel_abs = 0.0f64;
    let mut peak_accel_dt_ns = None;
    let mut peak_accel_time_ns = None;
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
        if peak_accel_dt_ns.is_none() || value.abs() > peak_accel_abs {
            peak_accel_abs = value.abs();
            peak_accel_dt_ns = Some(dt as u64);
            peak_accel_time_ns = Some(times[index]);
        }
    }
    let mut jerk = Vec::new();
    let mut peak_jerk_abs = 0.0f64;
    let mut peak_jerk_dt_ns = None;
    let mut peak_jerk_time_ns = None;
    for index in 3..values.len() {
        let (Some(current), Some(previous)) = (accel_at[index], accel_at[index - 1]) else {
            continue;
        };
        let dt = times[index] - times[index - 1];
        if dt <= 0 {
            continue;
        }
        let value = (current - previous) / (dt as f64 / 1.0e9);
        jerk.push(value);
        if peak_jerk_dt_ns.is_none() || value.abs() > peak_jerk_abs {
            peak_jerk_abs = value.abs();
            peak_jerk_dt_ns = Some(dt as u64);
            peak_jerk_time_ns = Some(times[index]);
        }
    }
    DerivativeStats {
        accel,
        jerk,
        skipped_gap,
        skipped_nonpositive,
        min_positive_dt_ns,
        peak_accel_dt_ns,
        peak_jerk_dt_ns,
        peak_accel_time_ns,
        peak_jerk_time_ns,
    }
}

fn tracking(
    check: &mut CheckReport,
    config: &Config,
    decoded: &DecodedRecording,
    link: &CommandLink,
    saturated: &BTreeSet<String>,
) -> Option<&'static str> {
    if link.relationship != "same_joint_names_position" {
        check.observations.push(obs(
            "tracking",
            "relationship",
            json!(format!("{} is not implemented", link.relationship)),
        ));
        return None;
    }
    let window = match config.tracking.align_window_ns {
        Some(window) => window,
        None => {
            check.observations.push(obs(
                "tracking",
                "align_window_ns",
                json!("not configured, so residuals were not computed"),
            ));
            return None;
        }
    };
    let (command_positioned, command_untimed) =
        untimed_position_samples(decoded, &link.command_topic, config);
    let (observation_positioned, observation_untimed) =
        untimed_position_samples(decoded, &link.observation_topic, config);
    if command_untimed > 0 || observation_untimed > 0 {
        check.limitations.push(
            "Positioned samples with no usable time on the configured clock were not given a residual. Residuals were not computed. A missing time is not a requirement violation and not a confirmed cause.".into(),
        );
        check.observations.push(obs(
            "tracking",
            "untimed_samples",
            json!({
                "clock": config.clock.domain,
                "command_positioned": command_positioned,
                "command_untimed": command_untimed,
                "observation_positioned": observation_positioned,
                "observation_untimed": observation_untimed,
            }),
        ));
        return Some("positioned samples on the command or observation topic have no usable time on the configured clock, so residuals were not computed");
    }
    if config.clock.domain == "header_stamp" || config.clock.domain == "publish_time" {
        let command_median =
            median_clock_minus_log(decoded, &link.command_topic, &config.clock.domain);
        let observation_median =
            median_clock_minus_log(decoded, &link.observation_topic, &config.clock.domain);
        if let (Some(command_median), Some(observation_median)) =
            (command_median, observation_median)
        {
            let difference = command_median - observation_median;
            if difference.abs() > window as f64 {
                let (name, alignment_field, limitation) = if config.clock.domain == "publish_time" {
                    (
                        "publish_offset_vs_alignment",
                        "publish_alignment",
                        "The configured clock is publish_time. The command and observation publish offsets from log time differ by more than the alignment window, so a publish-time match is not a log-time match. Residuals were not computed. That difference is not a requirement violation and not a confirmed cause.",
                    )
                } else {
                    (
                        "header_offset_vs_alignment",
                        "header_alignment",
                        "The configured clock is header_stamp. The command and observation header offsets from log time differ by more than the alignment window, so a header match is not a log-time match. Residuals were not computed. That difference is not a requirement violation and not a confirmed cause.",
                    )
                };
                check.limitations.push(limitation.into());
                check.observations.push(obs(
                    "tracking",
                    name,
                    json!({
                        "clock": config.clock.domain,
                        "align_window_ns": window,
                        "command_median_offset_from_log_ns": command_median,
                        "observation_median_offset_from_log_ns": observation_median,
                        "command_minus_observation_ns": difference,
                        alignment_field: "not computed",
                    }),
                ));
                return Some(if config.clock.domain == "publish_time" {
                    "the configured clock is publish_time and the command and observation publish offsets differ by more than the alignment window, so residuals were not computed"
                } else {
                    "the configured clock is header_stamp and the command and observation header offsets differ by more than the alignment window, so residuals were not computed"
                });
            }
        }
    }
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
        return None;
    }
    let mut unmatched = 0u64;
    let mut unmatched_at = None;
    let mut tracked: BTreeMap<String, Option<i64>> = BTreeMap::new();
    let mut nonfinite_tracking = false;
    for (joint, command_series) in &commands {
        let Some(observation_series) = observed.get(joint) else {
            check.observations.push(obs(
                joint,
                "tracking",
                json!("joint absent from observation topic"),
            ));
            continue;
        };
        if command_series.iter().any(|(_, value)| !value.is_finite())
            || observation_series
                .iter()
                .any(|(_, value)| !value.is_finite())
        {
            nonfinite_tracking = true;
            check.observations.push(obs(
                &format!("{}/{}", link.observation_topic, joint),
                "nonfinite_tracking_samples",
                json!("a position is not finite, so the residual was not computed"),
            ));
            continue;
        }
        let mut worst = 0.0f64;
        let mut worst_at = None;
        let mut over = 0u64;
        let mut matched = 0u64;
        for (time, command) in command_series {
            let Some((observed_value, _)) = nearest(observation_series, *time, window) else {
                unmatched += 1;
                if unmatched_at.is_none() {
                    unmatched_at = Some(*time);
                }
                continue;
            };
            matched += 1;
            let residual = (observed_value - *command).abs();
            if worst_at.is_none() || residual > worst {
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
        if matched == 0 {
            check.observations.push(obs(
                &subject,
                "tracking",
                json!(
                    "no command sample had an observation inside the alignment window, so the residual was not computed"
                ),
            ));
            if !check
                .limitations
                .iter()
                .any(|item| item.contains("not a zero residual"))
            {
                check.limitations.push(
                    "No command sample had an observation inside the alignment window, so the tracking residual was not computed. A missing match is not a zero residual and not a pass.".into(),
                );
            }
            continue;
        }
        check.observations.push(obs(
            &subject,
            "tracking_abs_max",
            json!({"value": worst, "matched": matched, "peak_time_ns": worst_at, "source": link.source}),
        ));
        if let Some(limit) = config.tracking.position_residual_max {
            if over > 0 {
                tracked.insert(subject.clone(), worst_at);
                check.findings.push(violation(
                    worst_at,
                    &subject,
                    &config.tracking.requirement_id,
                    format!(
                        "{over} command sample(s) have an absolute position residual above the configured bound {limit}"
                    ),
                    json!({"count": over, "worst_abs": worst, "limit": limit, "window_ns": window, "requirement_id": config.tracking.requirement_id}),
                ));
            }
        }
    }
    if config.tracking.require_match && unmatched > 0 {
        check.findings.push(violation(
            unmatched_at,
            "tracking",
            &config.tracking.requirement_id,
            format!(
                "{unmatched} command sample(s) have no observation inside the {window} ns window"
            ),
            json!({"count": unmatched, "window_ns": window, "requirement_id": config.tracking.requirement_id}),
        ));
    } else if unmatched > 0 {
        check
            .observations
            .push(obs("tracking", "unmatched_commands", json!(unmatched)));
    }
    for (subject, peak_time) in &tracked {
        let joint_name = subject.rsplit('/').next().unwrap_or(subject);
        let same_joint = saturated
            .iter()
            .any(|item| item.rsplit('/').next().unwrap_or(item.as_str()) == joint_name);
        if same_joint {
            check.findings.push(Finding {
                kind: "suspected_cause".into(),
                severity: "warning".into(),
                timestamp_ns: *peak_time,
                subject: subject.clone(),
                requirement_id: String::new(),
                summary: "The joint is at its configured effort limit in the same recording as a tracking-bound violation. This is a suspected association, not an independently confirmed cause.".into(),
                evidence: json!({"saturated": true, "tracking_violation": true, "tracking_peak_time_ns": peak_time}),
            });
        }
    }
    if let (Some(command_median), Some(observation_median)) = (
        median_header_minus_log(decoded, &link.command_topic),
        median_header_minus_log(decoded, &link.observation_topic),
    ) {
        let difference = command_median - observation_median;
        if difference.abs() > window as f64 {
            check.limitations.push(
                "Residuals use the configured clock. Header stamps are not a substitute for that alignment when the command and observation header offsets differ by more than the alignment window. That difference is not a requirement violation and not a confirmed cause.".into(),
            );
            check.observations.push(obs(
                "tracking",
                "header_offset_vs_alignment",
                json!({
                    "clock": config.clock.domain,
                    "align_window_ns": window,
                    "command_median_header_minus_log_ns": command_median,
                    "observation_median_header_minus_log_ns": observation_median,
                    "command_minus_observation_ns": difference,
                    "header_alignment": "not used",
                }),
            ));
        }
    }
    if nonfinite_tracking {
        check.limitations.push(
            "A non-finite position is not a measured position. The tracking residual was not computed from the other samples. This is not a requirement violation and not a confirmed cause.".into(),
        );
        return Some(
            "a command or observation position is not finite, so the tracking residual was not computed",
        );
    }
    None
}

fn median_header_minus_log(decoded: &DecodedRecording, topic: &str) -> Option<f64> {
    let mut deltas = Vec::new();
    for sample in decoded.joints.iter().filter(|sample| sample.topic == topic) {
        let (Some(header), Ok(log)) = (
            sample.time.header_ns,
            i64::try_from(sample.time.log_time_ns),
        ) else {
            continue;
        };
        deltas.push(header.saturating_sub(log));
    }
    median_i64(&mut deltas)
}

fn median_clock_minus_log(decoded: &DecodedRecording, topic: &str, domain: &str) -> Option<f64> {
    if domain == "header_stamp" {
        return median_header_minus_log(decoded, topic);
    }
    let mut deltas = Vec::new();
    for sample in decoded.joints.iter().filter(|sample| sample.topic == topic) {
        let (Ok(publish), Ok(log)) = (
            i64::try_from(sample.time.publish_time_ns),
            i64::try_from(sample.time.log_time_ns),
        ) else {
            continue;
        };
        deltas.push(publish.saturating_sub(log));
    }
    median_i64(&mut deltas)
}

fn untimed_position_samples(
    decoded: &DecodedRecording,
    topic: &str,
    config: &Config,
) -> (u64, u64) {
    let mut positioned = 0u64;
    let mut untimed = 0u64;
    for sample in decoded.joints.iter().filter(|sample| sample.topic == topic) {
        if sample.position.len() != sample.name.len() {
            continue;
        }
        positioned += 1;
        if clock_of(config, &sample.time).is_none() {
            untimed += 1;
        }
    }
    (positioned, untimed)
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
        "Per-finger force direction is used only for the frozen shadow-hold finger sample. A wrist wrench without a qualified contact model does not receive that screen.",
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
    let mut force_peak = 0.0f64;
    let mut torque_peak = 0.0f64;
    let mut chose_force = false;
    let mut chose_torque = false;
    let mut nonfinite = 0u64;
    for sample in samples {
        if sample.force.iter().any(|value| !value.is_finite())
            || sample.torque.iter().any(|value| !value.is_finite())
        {
            nonfinite += 1;
            continue;
        }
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
                    if !chose_force || force > force_peak {
                        chose_force = true;
                        force_peak = force;
                        force_at = time;
                    }
                }
            }
        }
        if config.units.wrench_torque == "nm" {
            if let Some(limit) = wrench_cfg.torque_abs_max {
                if torque > limit {
                    torque_over += 1;
                    if !chose_torque || torque > torque_peak {
                        chose_torque = true;
                        torque_peak = torque;
                        torque_at = time;
                    }
                }
            }
        }
    }
    if nonfinite > 0 {
        check.observations.push(obs(
            &wrench_cfg.topic,
            "nonfinite_wrench_samples",
            json!({"nonfinite": nonfinite}),
        ));
        if !check
            .limitations
            .iter()
            .any(|item| item.contains("not a measured wrench"))
        {
            check.limitations.push(
                "A non-finite wrench component is not a measured force or torque. The bound and the gravity component were not computed from the other samples. This is not a requirement violation.".into(),
            );
        }
        let reason = "a wrench sample has a non-finite component, so the bound was not applied";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            if !check.applicability_reason.contains(reason) {
                let prior = check.applicability_reason.clone();
                check.applicability_reason = format!("{prior}; {reason}");
            }
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
        return;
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
        } else if let Some(sample) = peak_force_sample(samples) {
            check.limitations.push(
                "The gravity component uses the wrench sample with the largest absolute force component. Each parent-child transform is the latest sample at or before that time on the configured clock. A later transform is not applied backward, and a repeated publication of the same edge is one edge.".into(),
            );
            let query = clock_of(config, &sample.time);
            match force_in_gravity_frame(
                sample.force,
                frame,
                &gravity.frame_id,
                query,
                config,
                transforms,
            ) {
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
                        json!({
                            "value": along,
                            "timestamp_ns": query,
                            "wrench_frame_id": frame,
                            "gravity_frame_id": gravity.frame_id,
                        }),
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

fn peak_force_sample<'a>(
    samples: &[&'a realityos_ros2::native::WrenchSample],
) -> Option<&'a realityos_ros2::native::WrenchSample> {
    let mut chosen = None;
    let mut best = f64::NEG_INFINITY;
    for sample in samples {
        let magnitude = sample
            .force
            .iter()
            .fold(0.0f64, |acc, value| acc.max(value.abs()));
        if chosen.is_none() || magnitude > best {
            best = magnitude;
            chosen = Some(*sample);
        }
    }
    chosen
}

fn force_in_gravity_frame(
    force: [f64; 3],
    from: &str,
    to: &str,
    query_time: Option<i64>,
    config: &Config,
    transforms: &[TransformSample],
) -> Result<[f64; 3], String> {
    if from == to {
        return Ok(force);
    }
    let Some(query_time) = query_time else {
        return Err(
            "the wrench sample has no timestamp on the configured clock, so its transform was not selected"
                .into(),
        );
    };
    if transforms.is_empty() {
        return Err(format!(
            "frames {from} and {to} were not resolved; no transform connects them"
        ));
    }
    if transforms
        .iter()
        .any(|transform| clock_of(config, &transform.time).is_none())
    {
        return Err(
            "a transform has no usable time on the configured clock, so the gravity component was not computed"
                .into(),
        );
    }
    let mut selected: BTreeMap<(String, String), &TransformSample> = BTreeMap::new();
    for transform in transforms {
        let Some(time) = clock_of(config, &transform.time) else {
            continue;
        };
        if time > query_time {
            continue;
        }
        let key = (
            transform.time.frame_id.clone(),
            transform.child_frame_id.clone(),
        );
        if let Some(current) = selected.get(&key) {
            let current_time = clock_of(config, &current.time).unwrap_or(i64::MIN);
            if time < current_time {
                continue;
            }
            if time == current_time && current.rotation_xyzw != transform.rotation_xyzw {
                return Err(
                    "more than one rotation was recorded for the same frames at the wrench time"
                        .into(),
                );
            }
            if time == current_time {
                continue;
            }
        }
        selected.insert(key, transform);
    }
    let mut edges: Vec<(String, String, [f64; 4])> = Vec::new();
    for transform in selected.values() {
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

fn end_effector_pose(config: &Config, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "end_effector_pose",
        vec![
            "geometry_msgs/PoseArray position and quaternion fields".into(),
            "configured pose component bounds".into(),
        ],
        "A pose array index is not a link name. Position components are meters only when units.pose_position is m. A quaternion norm error is dimensionless and is a requirement only when that bound is configured with unit 1.",
    );
    check.limitations.extend([
        "The message does not name individual poses. Index 0 is the first pose in the array. The topic-level position maximum mixes every index. The per-index observations do not assign those indexes to links.".into(),
        "No inverse kinematics or link length is applied. A position number is the field in the message.".into(),
        "A bound whose unit does not match the configured unit is not applied.".into(),
    ]);
    let mut topics = BTreeSet::new();
    for topic in &config.topics.pose_array {
        topics.insert(topic.clone());
    }
    for limit in &config.poses {
        topics.insert(limit.topic.clone());
    }
    if topics.is_empty() {
        check.applicability = "unavailable".into();
        check.applicability_reason = "no pose array topic was configured".into();
        check.threshold_source = "no pose bound was configured".into();
        return check;
    }
    check.threshold_source = "poses[].component, unit, and abs_max; a position bound also requires units.pose_position m".into();
    let mut any_samples = false;
    for topic in &topics {
        let samples: Vec<_> = decoded
            .poses
            .iter()
            .filter(|sample| &sample.topic == topic)
            .collect();
        if samples.is_empty() {
            check
                .observations
                .push(obs(topic, "pose_samples", json!(0)));
            continue;
        }
        any_samples = true;
        let mut min_count = usize::MAX;
        let mut max_count = 0usize;
        let mut frames = BTreeSet::new();
        let mut abs_max = [0.0f64; 3];
        let mut norm_error = 0.0f64;
        let mut abs_by_index: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
        let mut quat_by_index: BTreeMap<usize, f64> = BTreeMap::new();
        for sample in &samples {
            min_count = min_count.min(sample.poses.len());
            max_count = max_count.max(sample.poses.len());
            if !sample.time.frame_id.is_empty() {
                frames.insert(sample.time.frame_id.clone());
            }
            for (index, pose) in sample.poses.iter().enumerate() {
                let slot = abs_by_index.entry(index).or_insert([0.0, 0.0, 0.0]);
                for (axis, value) in pose.position.iter().enumerate() {
                    abs_max[axis] = abs_max[axis].max(value.abs());
                    slot[axis] = slot[axis].max(value.abs());
                }
                let norm = pose
                    .orientation_xyzw
                    .iter()
                    .map(|value| value * value)
                    .sum::<f64>()
                    .sqrt();
                if norm.is_finite() {
                    let error = (norm - 1.0).abs();
                    norm_error = norm_error.max(error);
                    let entry = quat_by_index.entry(index).or_insert(0.0);
                    *entry = entry.max(error);
                }
            }
        }
        check
            .observations
            .push(obs(topic, "pose_messages", json!(samples.len())));
        check.observations.push(obs(
            topic,
            "poses_per_message",
            json!({"min": min_count, "max": max_count}),
        ));
        let frame_list: Vec<_> = frames.into_iter().collect();
        check
            .observations
            .push(obs(topic, "frame_ids", json!(frame_list)));
        check.observations.push(obs(
            topic,
            "position_abs_max",
            json!({"x": abs_max[0], "y": abs_max[1], "z": abs_max[2], "unit": pose_unit(config)}),
        ));
        check.observations.push(obs(
            topic,
            "quaternion_norm_abs_error_max",
            json!(norm_error),
        ));
        for (index, value) in &abs_by_index {
            check.observations.push(obs(
                &format!("{topic}[{index}]"),
                "position_abs_max",
                json!({"x": value[0], "y": value[1], "z": value[2], "unit": pose_unit(config)}),
            ));
        }
        for (index, value) in &quat_by_index {
            check.observations.push(obs(
                &format!("{topic}[{index}]"),
                "quaternion_norm_abs_error_max",
                json!(value),
            ));
        }
        if frame_list.is_empty() {
            check.observations.push(obs(
                topic,
                "frame_id",
                json!("absent on every decoded message; no frame was inferred"),
            ));
        }
        if !config.poses.iter().any(|limit| &limit.topic == topic) {
            check.observations.push(obs(
                topic,
                "pose_envelope",
                json!("no bound configured; the topic name was not used as a position limit"),
            ));
        }
    }
    for limit in &config.poses {
        apply_pose_limit(&mut check, config, decoded, limit);
    }
    if any_samples {
        check.applicability = "applicable".into();
        check.applicability_reason =
            "decoded pose array fields were checked; a component bound applies only when its unit matches"
                .into();
    } else {
        check.applicability = "inconclusive".into();
        check.applicability_reason = "configured pose topics have no decoded samples".into();
    }
    check
}

fn apply_pose_limit(
    check: &mut CheckReport,
    config: &Config,
    decoded: &DecodedRecording,
    limit: &super::PoseLimit,
) {
    let subject = match limit.index {
        Some(index) => format!("{}[{index}].{}", limit.topic, limit.component),
        None => format!("{}[*].{}", limit.topic, limit.component),
    };
    let position_component = matches!(limit.component.as_str(), "x" | "y" | "z" | "position_norm");
    let applies = if position_component {
        limit.unit == "m" && config.units.pose_position == "m" && limit.abs_max.is_finite()
    } else if limit.component == "quaternion_norm_error" {
        limit.unit == "1" && limit.abs_max.is_finite()
    } else {
        false
    };
    if !applies {
        let reason = if position_component {
            "position bound not applied; component requires unit m on the limit and units.pose_position"
        } else if limit.component == "quaternion_norm_error" {
            "quaternion bound not applied; quaternion_norm_error requires unit 1"
        } else {
            "component is not x, y, z, position_norm, or quaternion_norm_error, so the bound was not applied"
        };
        check
            .observations
            .push(obs(&subject, "pose_envelope", json!(reason)));
        return;
    }
    let samples: Vec<_> = decoded
        .poses
        .iter()
        .filter(|sample| sample.topic == limit.topic)
        .collect();
    if samples.is_empty() {
        return;
    }
    let mut over = 0u64;
    let mut worst = 0.0f64;
    let mut at = None;
    let mut chose_pose_peak = false;
    let mut considered = 0u64;
    let mut missing_index = 0u64;
    let mut nonfinite = 0u64;
    for sample in samples {
        let selected: Vec<&PoseValue> = match limit.index {
            Some(index) => match sample.poses.get(index as usize) {
                Some(pose) => vec![pose],
                None => {
                    missing_index += 1;
                    Vec::new()
                }
            },
            None => sample.poses.iter().collect(),
        };
        let time = clock_of(config, &sample.time);
        for pose in selected {
            let Some(magnitude) = pose_magnitude(pose, &limit.component) else {
                nonfinite += 1;
                continue;
            };
            considered += 1;
            if magnitude > limit.abs_max {
                over += 1;
                if !chose_pose_peak || magnitude > worst {
                    chose_pose_peak = true;
                    worst = magnitude;
                    at = time;
                }
            }
        }
    }
    if nonfinite > 0 {
        check.observations.push(obs(
            &subject,
            "nonfinite_pose_samples",
            json!(
                "a pose component is not finite, so the bound was not applied to the other samples"
            ),
        ));
        if !check
            .limitations
            .iter()
            .any(|item| item.contains("not a measured pose"))
        {
            check.limitations.push(
                "A non-finite pose component is not a measured pose. The bound was not applied to the other samples. This is not a requirement violation.".into(),
            );
        }
        let reason = "a pose component is not finite, so the bound was not applied";
        if check.applicability == "inconclusive" && !check.applicability_reason.is_empty() {
            if !check.applicability_reason.contains(reason) {
                let prior = check.applicability_reason.clone();
                check.applicability_reason = format!("{prior}; {reason}");
            }
        } else {
            check.applicability = "inconclusive".into();
            check.applicability_reason = reason.into();
        }
        return;
    }
    if considered == 0 {
        check.observations.push(obs(
            &subject,
            "pose_envelope",
            json!(format!(
                "bound not applied; index is absent on {missing_index} message(s)"
            )),
        ));
        return;
    }
    if over > 0 {
        check.findings.push(violation(
            at,
            &subject,
            &limit.requirement_id,
            format!(
                "{over} pose sample(s) exceed the configured absolute {} bound {}",
                limit.component, limit.abs_max
            ),
            json!({
                "count": over,
                "worst_abs": worst,
                "unit": limit.unit,
                "considered": considered,
            }),
        ));
    }
}

fn pose_magnitude(pose: &PoseValue, component: &str) -> Option<f64> {
    let value = match component {
        "x" => pose.position[0],
        "y" => pose.position[1],
        "z" => pose.position[2],
        "position_norm" => pose
            .position
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt(),
        "quaternion_norm_error" => {
            let norm = pose
                .orientation_xyzw
                .iter()
                .map(|value| value * value)
                .sum::<f64>()
                .sqrt();
            (norm - 1.0).abs()
        }
        _ => return None,
    };
    value.is_finite().then_some(
        if component == "quaternion_norm_error" || component == "position_norm" {
            value
        } else {
            value.abs()
        },
    )
}

fn command(config: &Config, decoded: &DecodedRecording) -> CheckReport {
    let mut check = blank(
        "command_sequence",
        vec![
            "joint trajectory time_from_start".into(),
            "optional command id topic".into(),
            "CommandLedger duplicate command id rule".into(),
        ],
        "CommandLedger::check reports replayed command_id only when the same non-empty command id is presented again. Repeated joint targets without an id are not that condition and are not described as replay attacks.",
    );
    check.threshold_source = "trajectory time_from_start monotonicity; CommandLedger duplicate id rule when command ids are present".into();
    check.limitations.push(
        "Repeated legitimate joint commands are not replay attacks. The ledger rule is applied only to configured command ids.".into(),
    );
    let mut missing_time = false;
    for sample in &decoded.trajectories {
        let mut previous = None;
        let mut backwards = 0u64;
        let mut missing = 0u64;
        for point in &sample.points {
            let Some(time) = point.time_from_start_ns else {
                missing += 1;
                continue;
            };
            if let Some(prior) = previous {
                if time < prior {
                    backwards += 1;
                }
            }
            previous = Some(time);
        }
        if missing > 0 {
            missing_time = true;
            check
                .observations
                .push(obs(&sample.topic, "time_from_start_absent", json!(missing)));
        }
        if !sample.points.is_empty() && missing == sample.points.len() as u64 {
            check.observations.push(obs(
                &sample.topic,
                "trajectory_order",
                json!("inconclusive; every point lacks time_from_start"),
            ));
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
    if missing_time {
        check.limitations.push(
            "Points without time_from_start were not placed in the order check. A message whose every point lacks that field has no monotonicity result.".into(),
        );
    }
    let command_id_clock = matches!(config.clock.domain.as_str(), "log_time" | "publish_time");
    if let Some(ids) = &config.command_ids {
        if !command_id_clock {
            check.observations.push(obs(
                &ids.topic,
                "command_ids",
                json!(
                    "not ordered; std_msgs/String has no header stamp, so the configured header_stamp clock cannot order these ids"
                ),
            ));
        } else {
            let mut ordered: Vec<&realityos_ros2::native::StringSample> = decoded
                .strings
                .iter()
                .filter(|sample| sample.topic == ids.topic)
                .collect();
            ordered.sort_by_key(|sample| {
                (
                    string_clock_ns(sample, &config.clock.domain),
                    sample.sequence,
                )
            });
            if ordered.is_empty() {
                check
                    .observations
                    .push(obs(&ids.topic, "command_ids", json!(0)));
            } else if ordered
                .iter()
                .any(|sample| i64::try_from(string_clock_ns(sample, &config.clock.domain)).is_err())
            {
                check.observations.push(obs(
                    &ids.topic,
                    "command_ids",
                    json!(
                        "not ordered; a sample time does not fit the signed clock used by the findings"
                    ),
                ));
            } else {
                let hits = ledger_duplicate_ids(ordered.iter().map(|sample| {
                    (
                        sample.data.as_str(),
                        i64::try_from(string_clock_ns(sample, &config.clock.domain)).unwrap_or(0),
                    )
                }));
                if hits.is_empty() {
                    check
                        .observations
                        .push(obs(&ids.topic, "duplicate_command_ids", json!(0)));
                } else {
                    let summary = format!(
                        "{} command id(s) are repeated. CommandLedger::check reports this as replayed command_id. A repeated id is a ledger conflict, not a confirmed hostile replay.",
                        hits.len()
                    );
                    let evidence_ids: Vec<&str> = hits.iter().map(|(id, _)| id.as_str()).collect();
                    let repeated_at = hits.first().map(|(_, time)| *time);
                    let finding = if ids.duplicate_is_requirement {
                        violation(
                            repeated_at,
                            &ids.topic,
                            "command_id",
                            summary,
                            json!({"ids": evidence_ids}),
                        )
                    } else {
                        anomaly(
                            repeated_at,
                            &ids.topic,
                            summary,
                            json!({"ids": evidence_ids}),
                        )
                    };
                    check.findings.push(finding);
                }
            }
        }
    }
    if config.command_observation.is_some() {
        check.observations.push(obs(
            "command",
            "repeated_joint_targets",
            json!("not classified as replayed command_id; no command id is present on the joint samples"),
        ));
    }
    let timed_points = decoded.trajectories.iter().any(|sample| {
        sample
            .points
            .iter()
            .any(|point| point.time_from_start_ns.is_some())
    });
    let untimed_only = !decoded.trajectories.is_empty() && !timed_points;
    let relationship_only = config.command_observation.is_some()
        && config.command_ids.is_none()
        && decoded.trajectories.is_empty()
        && config.topics.joint_trajectory.is_empty();
    if untimed_only && config.command_ids.is_none() {
        check.applicability = "inconclusive".into();
        check.applicability_reason =
            "every trajectory point lacks time_from_start, so the order was not checked".into();
    } else if relationship_only {
        check.applicability = "unavailable".into();
        check.applicability_reason =
            "no trajectory and no command-id topic were configured. Repeated joint targets are not a command-id sequence. The command-to-observation residual is reported by actuator_motion."
                .into();
    } else if timed_points || (config.command_ids.is_some() && command_id_clock) {
        check.applicability = "applicable".into();
        check.applicability_reason = if untimed_only {
            "command ids were checked. Trajectory points without time_from_start were not ordered."
                .into()
        } else if config.command_ids.is_some() && !command_id_clock {
            "trajectory points with time_from_start were ordered. Command ids have no header stamp, so they were not ordered on the configured clock."
                .into()
        } else {
            "configured command records were checked for sequence and command-id consistency".into()
        };
    } else if config.command_ids.is_some() && !command_id_clock {
        check.applicability = "inconclusive".into();
        check.applicability_reason =
            "command ids are std_msgs/String values and have no header stamp, so they were not ordered on the configured header_stamp clock"
                .into();
    } else if !config.topics.joint_trajectory.is_empty() {
        check.applicability = "inconclusive".into();
        check.applicability_reason =
            "a joint trajectory topic was configured and no trajectory message was decoded".into();
        for topic in &config.topics.joint_trajectory {
            check
                .observations
                .push(obs(topic, "trajectory_messages", json!(0)));
        }
    } else {
        check.applicability = "unavailable".into();
        check.applicability_reason =
            "no trajectory, command id topic, or command relationship was configured".into();
    }
    check
}

fn string_clock_ns(sample: &realityos_ros2::native::StringSample, domain: &str) -> u64 {
    if domain == "publish_time" {
        sample.publish_time_ns
    } else {
        sample.log_time_ns
    }
}

fn ledger_duplicate_ids<'a>(ids: impl Iterator<Item = (&'a str, i64)>) -> Vec<(String, i64)> {
    let mut ledger = CommandLedger::new();
    let mut hits = Vec::new();
    let mut seen = HashSet::new();
    for (index, (id, time)) in ids.enumerate() {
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
                hits.push((id.to_string(), time));
            }
        } else if let Err(err) = ledger.prepare(&command) {
            hits.push((format!("ledger prepare failed: {err}"), time));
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

fn check_applicable(report: &Report, check_id: &str) -> bool {
    report
        .checks
        .iter()
        .any(|check| check.id == check_id && check.applicability == "applicable")
}

fn check_applicability(report: &Report, check_id: &str) -> String {
    report
        .checks
        .iter()
        .find(|check| check.id == check_id)
        .map(|check| check.applicability.clone())
        .unwrap_or_else(|| "absent".into())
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
        "A requirement violation or confirmed failure with the same check, subject, and requirement id in both recordings is not reported as a new regression.".into(),
        "Anomalies and suspected causes are not regression findings.".into(),
        "Position deltas use the configured alignment. They are not a fleet-scale performance result.".into(),
    ];
    let mut withheld_checks = BTreeSet::new();
    for report in [baseline, candidate] {
        for check in &report.checks {
            if check.applicability == "inconclusive" || check.applicability == "unavailable" {
                withheld_checks.insert(check.id.clone());
            }
        }
    }
    let mut saw_inconclusive = false;
    let mut saw_unconfigured = false;
    for check_id in &withheld_checks {
        let baseline_state = check_applicability(baseline, check_id);
        let candidate_state = check_applicability(candidate, check_id);
        if baseline_state == "inconclusive"
            || candidate_state == "inconclusive"
            || baseline_state == "absent"
            || candidate_state == "absent"
        {
            saw_inconclusive = true;
        }
        if baseline_state == "unavailable" || candidate_state == "unavailable" {
            saw_unconfigured = true;
        }
    }
    if saw_inconclusive {
        limitations.push(
            "A check that is inconclusive on either recording is not a complete regression result. Absence of a finding is not a pass. A finding that was computed is still reported when the other recording's check is applicable.".into(),
        );
    }
    if saw_unconfigured {
        limitations.push(
            "A check that was not configured was not compared. That absence is not a regression result and not a requirement violation.".into(),
        );
    }
    let base_keys = violation_keys(&baseline.checks);
    let cand_keys = violation_keys(&candidate.checks);
    let mut introduced = Vec::new();
    for check in &candidate.checks {
        if !check_applicable(baseline, &check.id) {
            continue;
        }
        for finding in &check.findings {
            if finding.kind != "requirement_violation"
                && finding.kind != "independently_confirmed_failure"
            {
                continue;
            }
            let key = (
                check.id.clone(),
                finding.subject.clone(),
                finding.requirement_id.clone(),
            );
            if !base_keys.contains(&key) {
                introduced.push((check.id.clone(), finding.clone()));
            }
        }
    }
    introduced.sort_by(|left, right| {
        (
            &left.0,
            &left.1.subject,
            &left.1.requirement_id,
            left.1.timestamp_ns,
        )
            .cmp(&(
                &right.0,
                &right.1.subject,
                &right.1.requirement_id,
                right.1.timestamp_ns,
            ))
    });
    for (check_id, finding) in &introduced {
        findings.push(Finding {
            kind: finding.kind.clone(),
            severity: finding.severity.clone(),
            timestamp_ns: finding.timestamp_ns,
            subject: finding.subject.clone(),
            requirement_id: finding.requirement_id.clone(),
            summary: format!(
                "{} `{check_id}` / `{}` requirement `{}` is present in the candidate and absent from the baseline",
                finding.kind, finding.subject, finding.requirement_id
            ),
            evidence: json!({
                "check": check_id,
                "subject": finding.subject,
                "requirement_id": finding.requirement_id,
                "timestamp_ns": finding.timestamp_ns,
            }),
        });
    }
    let mut resolved: Vec<_> = base_keys.difference(&cand_keys).cloned().collect();
    resolved.sort();
    for (check_id, subject, requirement_id) in &resolved {
        if !check_applicable(candidate, check_id) {
            continue;
        }
        observations.push(obs(
            subject,
            "violation_absent_in_candidate",
            json!({"check": check_id, "requirement_id": requirement_id}),
        ));
    }
    for check_id in &withheld_checks {
        observations.push(obs(
            check_id,
            "comparison_withheld",
            json!({
                "baseline_applicability": check_applicability(baseline, check_id),
                "candidate_applicability": check_applicability(candidate, check_id),
            }),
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

fn note_unaligned_position(
    observations: &mut Vec<Observation>,
    limitations: &mut Vec<String>,
    subject: &str,
) {
    observations.push(obs(
        subject,
        "position_alignment",
        json!(
            "no candidate sample fell inside the comparison window, so the position delta was not computed"
        ),
    ));
    if !limitations
        .iter()
        .any(|item| item.contains("no candidate sample fell inside"))
    {
        limitations.push(
            "No candidate sample fell inside the comparison window. The position delta was not computed. A missing match is not a zero difference and not a pass.".into(),
        );
    }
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
    let aligned = !config.task_id.is_empty()
        && !config.condition_id.is_empty()
        && !config.compare.requirement_id.is_empty();
    if !aligned {
        limitations.push(
            "Position deltas stay observations until task_id, condition_id, and compare.requirement_id are all set. An empty identity is not an aligned regression.".into(),
        );
        limitations.push(
            "Two recordings of a task are not a software regression by themselves. Normalized-time position differences include ordinary task variation until compare.requirement_id names an engineering-version change.".into(),
        );
    }
    let mut compared = false;
    if !config.topics.joint_state.is_empty() {
        compared = true;
        for topic in &config.topics.joint_state {
            let (_, baseline_untimed) = untimed_position_samples(baseline, topic, config);
            let (_, candidate_untimed) = untimed_position_samples(candidate, topic, config);
            if baseline_untimed > 0 || candidate_untimed > 0 {
                observations.push(obs(
                    topic,
                    "untimed_compare_samples",
                    json!({
                        "clock": config.clock.domain,
                        "baseline_untimed": baseline_untimed,
                        "candidate_untimed": candidate_untimed,
                    }),
                ));
                if !limitations
                    .iter()
                    .any(|item| item.contains("delta was not computed"))
                {
                    limitations.push(
                        "A positioned sample with no usable time on the configured clock was not included in a position comparison. The delta was not computed for that topic. The timed samples are not a complete comparison. This is not a requirement violation.".into(),
                    );
                }
                continue;
            }
            let base = timed_positions(baseline, topic, config);
            let cand = timed_positions(candidate, topic, config);
            if base
                .values()
                .any(|series| series.iter().any(|(_, value)| !value.is_finite()))
                || cand
                    .values()
                    .any(|series| series.iter().any(|(_, value)| !value.is_finite()))
            {
                observations.push(obs(
                    topic,
                    "nonfinite_compare_samples",
                    json!("a position is not finite, so the position delta was not computed"),
                ));
                if !limitations
                    .iter()
                    .any(|item| item.contains("not a finite position difference"))
                {
                    limitations.push(
                        "A non-finite position is not a measured position. The position delta was not computed for that topic. The finite samples are not a complete comparison. This is not a finite position difference and not a requirement violation.".into(),
                    );
                }
                continue;
            }
            let mut names: BTreeSet<_> = base.keys().cloned().collect();
            names.extend(cand.keys().cloned());
            for name in names {
                let subject = format!("{topic}/{name}");
                let (Some(base_series), Some(cand_series)) = (base.get(&name), cand.get(&name))
                else {
                    observations.push(obs(
                        &subject,
                        "joint_presence",
                        json!("present in only one recording"),
                    ));
                    continue;
                };
                let cand_clock: Vec<i64> = cand_series.iter().map(|(time, _)| *time).collect();
                let (base_series, cand_series) = if config.compare.alignment == "normalized_time" {
                    (normalize(base_series), normalize(cand_series))
                } else {
                    (base_series.clone(), cand_series.clone())
                };
                let mut worst = 0.0f64;
                let mut worst_at = None;
                let mut matched = 0u64;
                for ((time, value), clock) in cand_series.iter().zip(&cand_clock) {
                    let Some((other, _)) = nearest(&base_series, *time, window) else {
                        continue;
                    };
                    matched += 1;
                    let delta = (value - other).abs();
                    if worst_at.is_none() || delta > worst {
                        worst = delta;
                        worst_at = Some(*clock);
                    }
                }
                if matched == 0 {
                    note_unaligned_position(&mut observations, &mut limitations, &subject);
                    continue;
                }
                observations.push(obs(
                &subject,
                "max_abs_position_delta",
                json!({"value": worst, "matched": matched, "alignment": config.compare.alignment, "peak_time_ns": worst_at}),
            ));
                if aligned {
                    if let Some(limit) = config.compare.max_position_delta {
                        if worst > limit {
                            findings.push(violation(
                                worst_at,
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
        }
    }
    for topic in &config.topics.pose_array {
        compared = true;
        let baseline_untimed = untimed_pose_samples(baseline, topic, config);
        let candidate_untimed = untimed_pose_samples(candidate, topic, config);
        if baseline_untimed > 0 || candidate_untimed > 0 {
            observations.push(obs(
                topic,
                "untimed_compare_samples",
                json!({
                    "clock": config.clock.domain,
                    "baseline_untimed": baseline_untimed,
                    "candidate_untimed": candidate_untimed,
                }),
            ));
            if !limitations
                .iter()
                .any(|item| item.contains("delta was not computed"))
            {
                limitations.push(
                    "A positioned sample with no usable time on the configured clock was not included in a position comparison. The delta was not computed for that topic. The timed samples are not a complete comparison. This is not a requirement violation.".into(),
                );
            }
            continue;
        }
        let mut indices = BTreeSet::new();
        for sample in baseline
            .poses
            .iter()
            .chain(candidate.poses.iter())
            .filter(|sample| sample.topic == *topic)
        {
            for index in 0..sample.poses.len() {
                indices.insert(index);
            }
        }
        for index in indices {
            for (component, slot) in [("x", 0usize), ("y", 1), ("z", 2)] {
                let subject = format!("{topic}[{index}].{component}");
                let base_series = pose_component_series(baseline, topic, index, slot, config);
                let cand_series = pose_component_series(candidate, topic, index, slot, config);
                if base_series.iter().any(|(_, value)| !value.is_finite())
                    || cand_series.iter().any(|(_, value)| !value.is_finite())
                {
                    observations.push(obs(
                        &subject,
                        "nonfinite_compare_samples",
                        json!("a pose component is not finite, so the position delta was not computed"),
                    ));
                    if !limitations
                        .iter()
                        .any(|item| item.contains("not a finite position difference"))
                    {
                        limitations.push(
                            "A non-finite position is not a measured position. The position delta was not computed for that topic. The finite samples are not a complete comparison. This is not a finite position difference and not a requirement violation.".into(),
                        );
                    }
                    continue;
                }
                if base_series.is_empty() || cand_series.is_empty() {
                    observations.push(obs(
                        &subject,
                        "pose_presence",
                        json!("present in only one recording"),
                    ));
                    continue;
                }
                let cand_clock: Vec<i64> = cand_series.iter().map(|(time, _)| *time).collect();
                let (base_series, cand_series) = if config.compare.alignment == "normalized_time" {
                    (normalize(&base_series), normalize(&cand_series))
                } else {
                    (base_series, cand_series)
                };
                let mut worst = 0.0f64;
                let mut worst_at = None;
                let mut matched = 0u64;
                for ((time, value), clock) in cand_series.iter().zip(&cand_clock) {
                    let Some((other, _)) = nearest(&base_series, *time, window) else {
                        continue;
                    };
                    matched += 1;
                    let delta = (value - other).abs();
                    if worst_at.is_none() || delta > worst {
                        worst = delta;
                        worst_at = Some(*clock);
                    }
                }
                if matched == 0 {
                    note_unaligned_position(&mut observations, &mut limitations, &subject);
                    continue;
                }
                observations.push(obs(
                    &subject,
                    "max_abs_position_delta",
                    json!({"value": worst, "matched": matched, "alignment": config.compare.alignment, "unit": pose_unit(config), "peak_time_ns": worst_at}),
                ));
                if aligned {
                    if let Some(limit) = config.compare.max_position_delta {
                        if worst > limit {
                            findings.push(violation(
                                worst_at,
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
        }
    }
    if compared && config.compare.alignment == "normalized_time" {
        limitations.push(
            "Normalized time subtracts each recording's first sample time on the configured clock. It does not synchronize external clocks.".into(),
        );
    }
    if compared && !config.topics.pose_array.is_empty() {
        limitations.push(
            "Pose deltas compare x, y, and z by array index. The index is not a link name, and the numbers are meters only when units.pose_position is m.".into(),
        );
    }
    (findings, observations, limitations)
}

fn pose_unit(config: &Config) -> &str {
    if config.units.pose_position.is_empty() {
        "unspecified"
    } else {
        config.units.pose_position.as_str()
    }
}

fn untimed_pose_samples(decoded: &DecodedRecording, topic: &str, config: &Config) -> u64 {
    decoded
        .poses
        .iter()
        .filter(|sample| sample.topic == topic && clock_of(config, &sample.time).is_none())
        .count() as u64
}

fn pose_component_series(
    decoded: &DecodedRecording,
    topic: &str,
    index: usize,
    slot: usize,
    config: &Config,
) -> Vec<(i64, f64)> {
    let mut series = Vec::new();
    for sample in decoded.poses.iter().filter(|sample| sample.topic == topic) {
        let Some(pose) = sample.poses.get(index) else {
            continue;
        };
        let Some(time) = clock_of(config, &sample.time) else {
            continue;
        };
        series.push((time, pose.position[slot]));
    }
    series.sort_by_key(|sample| sample.0);
    series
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

fn violation_keys(checks: &[CheckReport]) -> BTreeSet<(String, String, String)> {
    checks
        .iter()
        .flat_map(|check| {
            check.findings.iter().filter_map(|finding| {
                if finding.kind == "requirement_violation"
                    || finding.kind == "independently_confirmed_failure"
                {
                    Some((
                        check.id.clone(),
                        finding.subject.clone(),
                        finding.requirement_id.clone(),
                    ))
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
            hasher.update(value.to_le_bytes());
        }
    }
    hex::encode(hasher.finalize())
}

pub fn pose_array_fingerprint(samples: &[PoseSample]) -> String {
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
        hasher.update(sample.time.frame_id.as_bytes());
        hasher.update([0]);
        for pose in &sample.poses {
            for value in pose.position.iter().chain(pose.orientation_xyzw.iter()) {
                hasher.update(value.to_le_bytes());
            }
        }
    }
    hex::encode(hasher.finalize())
}

fn note_clock_reversals(
    check: &mut CheckReport,
    config: &Config,
    decoded: &DecodedRecording,
    untimed: &BTreeMap<String, u64>,
) {
    if config.clock.domain == "log_time" {
        return;
    }
    let mut rows: BTreeMap<String, Vec<(u64, i64)>> = BTreeMap::new();
    let mut add = |topic: &str, log_time_ns: u64, stamp: Option<i64>| {
        let Some(stamp) = stamp else {
            return;
        };
        rows.entry(topic.to_string())
            .or_default()
            .push((log_time_ns, stamp));
    };
    for sample in &decoded.joints {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.wrenches {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.twists {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.trajectories {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.poses {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.transforms {
        add(
            &sample.topic,
            sample.time.log_time_ns,
            clock_of(config, &sample.time),
        );
    }
    for sample in &decoded.strings {
        let stamp = match config.clock.domain.as_str() {
            "publish_time" => i64::try_from(sample.publish_time_ns).ok(),
            _ => None,
        };
        add(&sample.topic, sample.log_time_ns, stamp);
    }
    let mut reported = false;
    for (topic, mut samples) in rows {
        if untimed.contains_key(&topic) {
            continue;
        }
        samples.sort_by_key(|sample| sample.0);
        let mut count = 0u64;
        let mut at = None;
        for pair in samples.windows(2) {
            if pair[1].1 < pair[0].1 {
                count += 1;
                if at.is_none() {
                    at = Some(pair[1].1);
                }
            }
        }
        if count == 0 {
            continue;
        }
        reported = true;
        check.findings.push(anomaly(
            at,
            &topic,
            format!(
                "{count} timestamp step(s) go backwards on the configured {} clock when the samples are ordered by log time. This is not a proven sensor drop.",
                config.clock.domain
            ),
            json!({"count": count, "ordered_by": "log_time"}),
        ));
    }
    if reported {
        check.limitations.push(
            "A decrease of the configured clock in log-time order is an anomaly. Sorting that clock before the comparison would hide the decrease. It is not a proven sensor drop and not a requirement violation.".into(),
        );
    }
}

fn push_joint_times(
    into: &mut BTreeMap<String, Vec<(i64, u32, u64)>>,
    untimed: &mut BTreeMap<String, u64>,
    samples: &[JointSample],
    config: &Config,
) {
    for sample in samples {
        push_time(into, untimed, &sample.topic, &sample.time, config);
    }
}

fn push_time(
    into: &mut BTreeMap<String, Vec<(i64, u32, u64)>>,
    untimed: &mut BTreeMap<String, u64>,
    topic: &str,
    time: &SampleTime,
    config: &Config,
) {
    if let Some(stamp) = clock_of(config, time) {
        into.entry(topic.to_string())
            .or_default()
            .push((stamp, time.sequence, time.log_time_ns));
    } else {
        *untimed.entry(topic.to_string()).or_default() += 1;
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

fn dataset_suitability(
    config: &Config,
    inspection: &Inspection,
    decoded: &DecodedRecording,
    prior: &[CheckReport],
) -> CheckReport {
    let mut check = blank(
        "dataset_use",
        vec![
            "dataset_use.intended_use".into(),
            "dataset_use.required_topics".into(),
            "dataset_use.required_evidence".into(),
            "decoded channels and samples".into(),
        ],
        "Suitability is relative to the named use. It is not a universal quality score. An all-zero field is not a sensor fault without applicable semantics. A header-log difference is not proven latency. Recorder time on an unread camera payload is not a capture timestamp.",
    );
    check.threshold_source =
        "dataset_use in the config; no numeric quality score is computed".into();
    check.limitations.extend([
        "The source recording is not deleted or modified.".into(),
        "This is not an industrial functional-safety conclusion.".into(),
        "Unusual or imperfect episodes stay in the report when they are useful for evaluation."
            .into(),
    ]);
    let mut rank = 0u8;
    let mut reasons: Vec<String> = Vec::new();
    let bump = |rank: &mut u8, next: u8| {
        if next > *rank {
            *rank = next;
        }
    };
    if config.dataset_use.required_topics.is_empty()
        && config.dataset_use.required_evidence.is_empty()
    {
        bump(&mut rank, 3);
        reasons.push(
            "no required topic or evidence was named, so the episode was not called suitable"
                .into(),
        );
    }
    for topic in &config.dataset_use.required_topics {
        match inspection
            .channels
            .iter()
            .find(|channel| &channel.topic == topic)
        {
            None => {
                bump(&mut rank, 4);
                reasons.push(format!("required topic {topic} is not in the recording"));
            }
            Some(channel) if channel.message_count == Some(0) => {
                bump(&mut rank, 4);
                reasons.push(format!("required topic {topic} has no messages"));
            }
            Some(_) => {}
        }
    }
    for finding in prior.iter().flat_map(|item| item.findings.iter()) {
        if finding.kind == "requirement_violation" {
            bump(&mut rank, 4);
            reasons.push(format!(
                "configured requirement {} on {} is a violation",
                finding.requirement_id, finding.subject
            ));
        }
    }
    let joint_samples: Vec<_> = decoded
        .joints
        .iter()
        .filter(|sample| {
            config.topics.joint_state.is_empty()
                || config
                    .topics
                    .joint_state
                    .iter()
                    .any(|topic| topic == &sample.topic)
        })
        .collect();
    for token in &config.dataset_use.required_evidence {
        match token.as_str() {
            "joint_position" => {
                let finite = joint_samples
                    .iter()
                    .any(|sample| sample.position.iter().any(|value| value.is_finite()));
                if !finite {
                    bump(&mut rank, 3);
                    reasons.push("no finite joint position was decoded for the named use".into());
                }
            }
            "joint_velocity" => judge_velocity(config, &joint_samples, &mut rank, &mut reasons),
            "joint_effort" => {
                judge_effort_evidence(config, &joint_samples, &mut rank, &mut reasons)
            }
            "wrench" => {
                if decoded.wrenches.is_empty() {
                    bump(&mut rank, 3);
                    reasons.push("no wrench samples were decoded".into());
                } else if config.units.wrench_force.trim().is_empty()
                    || config.units.wrench_force == "unspecified"
                    || config.units.wrench_torque.trim().is_empty()
                    || config.units.wrench_torque == "unspecified"
                {
                    bump(&mut rank, 1);
                    reasons.push(
                        "wrench samples were decoded and their unit is unspecified, so no force or torque limit was applied"
                            .into(),
                    );
                }
            }
            "camera_capture_timestamp" => {
                bump(&mut rank, 3);
                reasons.push(
                    "camera payloads were not decoded, so capture timestamps are unavailable. Recorder time is not vision-action alignment."
                        .into(),
                );
            }
            "outcome_label" => {
                bump(&mut rank, 3);
                reasons.push(
                    "no independently documented episode outcome was read from the recording. A task string is not a success or failure label."
                        .into(),
                );
            }
            "header_log_relationship" => {
                judge_header_relationship(decoded, &mut rank, &mut reasons)
            }
            _ => {
                bump(&mut rank, 3);
                reasons.push(format!("evidence token {token} was not evaluated"));
            }
        }
    }
    let verdict = match rank {
        4 => "incompatible",
        3 => "insufficient_evidence",
        2 => "requires_investigation",
        1 => "suitable_with_limitations",
        _ => "suitable",
    };
    if !config.dataset_use.notes.trim().is_empty() {
        reasons.push(config.dataset_use.notes.clone());
    }
    check.observations.push(obs(
        "dataset_use",
        "suitability",
        json!({
            "intended_use": config.dataset_use.intended_use,
            "verdict": verdict,
            "reasons": reasons.clone(),
            "not_a_universal_score": true,
        }),
    ));
    match verdict {
        "incompatible" => {
            check.applicability = "applicable".into();
            check.applicability_reason = format!(
                "the recording was judged against {}",
                config.dataset_use.intended_use
            );
            check.findings.push(violation(
                None,
                &config.dataset_use.intended_use,
                &config.dataset_use.intended_use,
                format!(
                    "the recording is incompatible with {}",
                    config.dataset_use.intended_use
                ),
                json!({"verdict": verdict, "reasons": reasons}),
            ));
        }
        "insufficient_evidence" | "requires_investigation" => {
            check.applicability = "inconclusive".into();
            check.applicability_reason = format!(
                "{verdict} for {}; this is not a completed suitability pass and not, by itself, a requirement violation",
                config.dataset_use.intended_use
            );
        }
        _ => {
            check.applicability = "applicable".into();
            check.applicability_reason =
                format!("{verdict} for {}", config.dataset_use.intended_use);
        }
    }
    check
}

fn judge_velocity(
    config: &Config,
    samples: &[&realityos_ros2::native::JointSample],
    rank: &mut u8,
    reasons: &mut Vec<String>,
) {
    let bump = |rank: &mut u8, next: u8| {
        if next > *rank {
            *rank = next;
        }
    };
    if samples.is_empty() {
        bump(rank, 3);
        reasons.push("no joint samples were decoded, so velocity was not assessed".into());
        return;
    }
    let mut absent = 0u64;
    let mut zero = 0u64;
    let mut nonzero = 0u64;
    let mut misaligned = 0u64;
    let mut nonfinite = 0u64;
    for sample in samples {
        if sample.velocity.is_empty() {
            absent += sample.name.len().max(1) as u64;
            continue;
        }
        if sample.velocity.len() != sample.name.len() {
            misaligned += 1;
            continue;
        }
        for value in &sample.velocity {
            if !value.is_finite() {
                nonfinite += 1;
            } else if value.abs() == 0.0 {
                zero += 1;
            } else {
                nonzero += 1;
            }
        }
    }
    if misaligned > 0 || nonfinite > 0 {
        bump(rank, 2);
        reasons.push(format!(
            "{misaligned} joint message(s) have a velocity array that does not match the names, and {nonfinite} velocity value(s) are not finite. That is not a confirmed sensor fault."
        ));
    }
    if nonzero == 0 && zero == 0 {
        bump(rank, 3);
        reasons.push("the velocity field is absent, so it was not used as a speed".into());
        return;
    }
    let unit = config.units.joint_velocity.trim();
    if nonzero == 0 {
        bump(rank, 2);
        reasons.push(format!(
            "every decoded velocity value is 0 ({zero} values, {absent} absent). An all-zero field is not classified as a sensor fault. The configured velocity unit is '{}'.",
            if unit.is_empty() { "unset" } else { unit }
        ));
    }
    if unit.is_empty() || unit == "unspecified" {
        bump(rank, 2);
        reasons.push(
            "the velocity unit is unspecified, so the field was not treated as a measured joint speed"
                .into(),
        );
    }
}

fn judge_effort_evidence(
    config: &Config,
    samples: &[&realityos_ros2::native::JointSample],
    rank: &mut u8,
    reasons: &mut Vec<String>,
) {
    let bump = |rank: &mut u8, next: u8| {
        if next > *rank {
            *rank = next;
        }
    };
    let semantics_known = config
        .joints
        .iter()
        .any(|joint| joint.effort_semantics == "torque" || joint.effort_semantics == "force");
    if !semantics_known {
        bump(rank, 3);
        reasons.push(
            "effort semantics are unavailable, so the effort field was not classified as torque, force, or a sensor fault"
                .into(),
        );
        return;
    }
    let mut nonzero = 0u64;
    let mut present = 0u64;
    for sample in samples {
        if sample.effort.len() != sample.name.len() {
            continue;
        }
        for value in &sample.effort {
            if value.is_finite() {
                present += 1;
                if value.abs() > 0.0 {
                    nonzero += 1;
                }
            }
        }
    }
    if present == 0 {
        bump(rank, 3);
        reasons.push("no finite effort value was aligned with a joint name".into());
    } else if nonzero == 0 {
        bump(rank, 2);
        reasons.push(
            "every aligned effort value is 0. That is not, by itself, a confirmed sensor failure."
                .into(),
        );
    }
}

fn judge_header_relationship(decoded: &DecodedRecording, rank: &mut u8, reasons: &mut Vec<String>) {
    let bump = |rank: &mut u8, next: u8| {
        if next > *rank {
            *rank = next;
        }
    };
    let mut by_topic: BTreeMap<String, Vec<i64>> = BTreeMap::new();
    let mut absorb = |topic: &str, time: &SampleTime| {
        let Some(header) = time.header_ns else {
            return;
        };
        let Ok(log) = i64::try_from(time.log_time_ns) else {
            return;
        };
        by_topic
            .entry(topic.to_string())
            .or_default()
            .push(header.saturating_sub(log));
    };
    for sample in &decoded.joints {
        absorb(&sample.topic, &sample.time);
    }
    for sample in &decoded.wrenches {
        absorb(&sample.topic, &sample.time);
    }
    for sample in &decoded.poses {
        absorb(&sample.topic, &sample.time);
    }
    if by_topic.is_empty() {
        bump(rank, 3);
        reasons
            .push("no header stamps were decoded, so clock relationship was not assessed".into());
        return;
    }
    for (topic, deltas) in &mut by_topic {
        let Some(median) = median_i64(deltas) else {
            continue;
        };
        if median.abs() > 20_000_000.0 {
            bump(rank, 2);
            reasons.push(format!(
                "{topic} median header-minus-log is {median} ns. That offset is not a proven sensor latency and not vision-action desynchronization."
            ));
        } else if median.abs() > 1_000_000.0 {
            bump(rank, 1);
            reasons.push(format!(
                "{topic} median header-minus-log is {median} ns. The clocks were not corrected."
            ));
        }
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
        ChannelInspection, JointSample, PoseSample, PoseValue, SampleTime, StringSample,
        TrajectoryPoint, TrajectorySample, TransformSample, TwistSample, WrenchSample,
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
            poses: Vec::new(),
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
            dataset_use: super::super::DatasetUseConfig::default(),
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
            header_clocks: Vec::new(),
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
    fn a_recorder_sequence_follows_log_order_not_the_clock_sort() {
        let mut cfg = config();
        cfg.integrity.expected_topics.clear();
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 5, 0.0, vec![]),
                joint("/joint_states", 1_000, 1, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        let decrease = report
            .findings
            .iter()
            .find(|item| item.summary.contains("sequence step(s) decrease"))
            .expect("decrease");
        assert_eq!(decrease.kind, "anomaly");
        assert_eq!(decrease.timestamp_ns, Some(1_000));
        cfg.clock.domain = "header_stamp".into();
        let mut early = joint("/joint_states", 1_000, 1, 0.0, vec![]);
        early.time.header_ns = Some(5_000);
        let mut later = joint("/joint_states", 2_000, 2, 0.0, vec![]);
        later.time.header_ns = Some(1_000);
        let reversed = integrity(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &DecodedRecording {
                joints: vec![early, later],
                ..DecodedRecording::default()
            },
        );
        assert!(reversed
            .findings
            .iter()
            .all(|item| !item.summary.contains("sequence step(s) decrease")));
        assert!(reversed
            .findings
            .iter()
            .any(|item| item.summary.contains("backwards")));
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
        assert_eq!(jump.timestamp_ns, Some(20_000_000));
    }

    #[test]
    fn an_untimed_sample_is_not_a_zero_position_delta() {
        let mut cfg = config();
        cfg.compare.alignment = "normalized_time".into();
        cfg.compare.align_window_ns = Some(20_000_000);
        cfg.compare.max_position_delta = Some(0.1);
        cfg.compare.requirement_id = "synthetic_position_delta".into();
        let baseline = DecodedRecording {
            joints: vec![joint("/joint_states", 1_000_000_000, 1, 0.0, vec![])],
            ..DecodedRecording::default()
        };
        let mut hidden = joint("/joint_states", 1_010_000_000, 2, 5.0, vec![]);
        hidden.time.header_ns = None;
        let candidate = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000_000_000, 1, 0.0, vec![]),
                hidden,
            ],
            ..DecodedRecording::default()
        };
        let (on_log, _, _) = position_deltas(&cfg, &baseline, &candidate);
        assert!(on_log
            .iter()
            .any(|finding| finding.kind == "requirement_violation"));
        cfg.clock.domain = "header_stamp".into();
        let (on_header, observations, limits) = position_deltas(&cfg, &baseline, &candidate);
        assert!(on_header.is_empty());
        assert!(!observations.iter().any(|item| {
            item.subject == "/joint_states/j1" && item.name == "max_abs_position_delta"
        }));
        assert!(observations
            .iter()
            .any(|item| item.name == "untimed_compare_samples"));
        assert!(limits
            .iter()
            .any(|item| item.contains("delta was not computed")));
    }

    #[test]
    fn an_untimed_sample_does_not_leave_a_clean_sequence() {
        let mut middle = joint("/joint_states", 10_000_000, 5, 0.0, vec![]);
        middle.time.header_ns = None;
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                middle,
                joint("/joint_states", 20_000_000, 2, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let inspection =
            inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]);
        let on_log = integrity(&config(), &inspection, &decoded);
        assert!(on_log
            .findings
            .iter()
            .any(|finding| finding.summary.contains("recorder sequence")));
        let mut cfg = config();
        cfg.clock.domain = "header_stamp".into();
        let on_header = integrity(&cfg, &inspection, &decoded);
        let field = on_header
            .observations
            .iter()
            .find(|item| item.name == "untimed_clock_samples")
            .expect("untimed clock");
        assert_eq!(on_header.applicability, "inconclusive");
        assert!(on_header
            .applicability_reason
            .contains("gap and sequence series"));
        assert_eq!(field.value["timed"], json!(2));
        assert_eq!(field.value["untimed"], json!(1));
        assert!(!on_header
            .findings
            .iter()
            .any(|finding| finding.summary.contains("recorder sequence")));
        assert!(!on_header
            .observations
            .iter()
            .any(|item| item.name == "median_interval_ns"));
    }

    #[test]
    fn a_recorder_sequence_starting_at_zero_still_reports_a_jump() {
        let started = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 0, 0.0, vec![]),
                joint("/joint_states", 10_000_000, 2, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &config(),
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &started,
        );
        let jump = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("recorder sequence jump"))
            .expect("jump from 0");
        assert_eq!(jump.kind, "anomaly");
        assert_eq!(jump.timestamp_ns, Some(10_000_000));
        assert!(jump.summary.contains("not proof"));
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "proven_sensor_drop" && item.value == "unavailable"));
        let restart = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 5, 0.0, vec![]),
                joint("/joint_states", 10_000_000, 1, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let decreased = integrity(
            &config(),
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &restart,
        );
        let step = decreased
            .findings
            .iter()
            .find(|finding| finding.summary.contains("sequence step(s) decrease"))
            .expect("decreasing sequence");
        assert_eq!(step.timestamp_ns, Some(10_000_000));
        assert!(step.summary.contains("not proof"));
        let unused = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 0, 0.0, vec![]),
                joint("/joint_states", 10_000_000, 0, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let quiet = integrity(
            &config(),
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &unused,
        );
        assert!(!quiet
            .findings
            .iter()
            .any(|finding| finding.summary.contains("recorder sequence")));
    }

    #[test]
    fn a_transform_gap_is_not_a_proven_sensor_drop() {
        let mut early = tf(0, [0.0, 0.0, 0.0, 1.0]);
        early.time.sequence = 1;
        let mut late = tf(80_000_000, [0.0, 0.0, 0.0, 1.0]);
        late.time.sequence = 2;
        let decoded = DecodedRecording {
            transforms: vec![early, late],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &config(),
            &inspection(&[("/tf", "tf2_msgs/msg/TFMessage", "decodable")]),
            &decoded,
        );
        let gap = report
            .findings
            .iter()
            .find(|finding| finding.subject == "/tf" && finding.summary.contains("recording gap"))
            .expect("transform gap");
        assert_eq!(gap.kind, "anomaly");
        assert_eq!(gap.timestamp_ns, Some(80_000_000));
        assert!(gap.summary.contains("not a proven dropped sensor message"));
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "proven_sensor_drop" && item.value == "unavailable"));
    }

    #[test]
    fn a_stale_transform_header_is_not_a_joint_only_check() {
        let mut cfg = config();
        cfg.clock.compare_header_and_log = true;
        cfg.integrity.stale_ns = Some(1_000);
        let mut transform = tf(5_000_000, [0.0, 0.0, 0.0, 1.0]);
        transform.time.header_ns = Some(0);
        let wrench = WrenchSample {
            topic: "/ft".into(),
            time: SampleTime {
                log_time_ns: 5_000_000,
                publish_time_ns: 5_000_000,
                header_ns: None,
                frame_id: "tool".into(),
                sequence: 1,
            },
            force: [0.0; 3],
            torque: [0.0; 3],
        };
        let report = integrity(
            &cfg,
            &inspection(&[]),
            &DecodedRecording {
                transforms: vec![transform],
                wrenches: vec![wrench],
                ..DecodedRecording::default()
            },
        );
        let stale = report
            .findings
            .iter()
            .find(|finding| finding.subject == "header_vs_log")
            .expect("stale header");
        assert_eq!(stale.kind, "anomaly");
        assert_eq!(stale.timestamp_ns, Some(5_000_000));
        assert!(stale
            .summary
            .contains("not a proven dropped sensor message"));
        assert!(!stale.summary.contains("joint sample"));
        assert!(report
            .observations
            .iter()
            .any(|item| { item.name == "header_absent" && item.value == json!(1) }));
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
    fn a_skipped_interval_is_not_a_zero_derivative() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.integrity.max_gap_ns = Some(1);
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 1_000_000_000, 2, 1.0, vec![]),
                joint("/joint_states", 2_000_000_000, 3, 2.0, vec![]),
                joint("/joint_states", 3_000_000_000, 4, 3.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        assert!(report
            .observations
            .iter()
            .all(|item| item.name != "estimated_accel_abs_max"
                && item.name != "estimated_jerk_abs_max"));
        assert!(report.observations.iter().any(|item| {
            item.name == "derivative"
                && item.value["reason"]
                    .as_str()
                    .unwrap_or("")
                    .contains("not computed")
        }));
        assert!(report
            .limitations
            .iter()
            .any(|item| item.contains("not a zero acceleration")));
        assert!(report.findings.iter().all(|item| {
            !item.summary.contains("acceleration") && !item.summary.contains("jerk")
        }));
        cfg.topics.joint_state = vec!["/joint_states".into()];
        cfg.numeric.jerk_abs_max = Some(1.0);
        let bounded = motion(&cfg, &decoded);
        assert_eq!(bounded.applicability, "inconclusive");
        assert!(bounded.applicability_reason.contains("not evaluated"));
        assert!(bounded
            .findings
            .iter()
            .all(|item| !item.summary.contains("jerk")));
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
        assert_eq!(stats.min_positive_dt_ns, Some(100_000_000));
        assert_eq!(stats.peak_accel_dt_ns, Some(100_000_000));
        assert_eq!(stats.peak_jerk_dt_ns, Some(100_000_000));
    }

    #[test]
    fn an_unaligned_tracking_residual_is_not_zero() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.command_observation = Some(crate::regression::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        cfg.tracking.align_window_ns = Some(1_000);
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_cmd", 1_000, 1, 0.1, vec![]),
                joint("/joint_states", 1_000_000_000, 1, 5.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        assert!(report
            .observations
            .iter()
            .all(|item| item.name != "tracking_abs_max"));
        assert!(report.observations.iter().any(|item| {
            item.subject == "/joint_states/j1"
                && item.name == "tracking"
                && item
                    .value
                    .as_str()
                    .unwrap_or("")
                    .contains("residual was not computed")
        }));
        assert!(report
            .limitations
            .iter()
            .any(|item| item.contains("not a zero residual")));
        assert!(
            report
                .findings
                .iter()
                .all(|item| item.kind != "requirement_violation"
                    || !item.summary.contains("residual"))
        );
    }

    #[test]
    fn an_unmatched_command_violation_uses_the_first_missed_time() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.command_observation = Some(crate::regression::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        cfg.tracking.align_window_ns = Some(1_000);
        cfg.tracking.require_match = true;
        cfg.tracking.requirement_id = "track_match".into();
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_cmd", 1_000, 1, 0.1, vec![]),
                joint("/joint_cmd", 5_000, 2, 0.2, vec![]),
                joint("/joint_states", 5_000, 1, 0.2, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let finding = report
            .findings
            .iter()
            .find(|item| item.summary.contains("no observation"))
            .expect("unmatched");
        assert_eq!(finding.kind, "requirement_violation");
        assert_eq!(finding.timestamp_ns, Some(1_000));
        assert_eq!(finding.requirement_id, "track_match");
    }

    #[test]
    fn a_tracking_peak_is_timed_and_an_unspecified_velocity_is_not_an_envelope() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.command_observation = Some(crate::regression::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        cfg.tracking.align_window_ns = Some(1_000_000);
        cfg.tracking.position_residual_max = Some(0.1);
        cfg.tracking.requirement_id = "track_j1".into();
        let mut observed = joint("/joint_states", 1_000, 1, 0.4, vec![]);
        observed.velocity = vec![3.0];
        let decoded = DecodedRecording {
            joints: vec![joint("/joint_cmd", 1_000, 1, 0.1, vec![]), observed],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let residual = report
            .observations
            .iter()
            .find(|item| item.name == "tracking_abs_max")
            .expect("residual");
        assert!((residual.value["value"].as_f64().unwrap() - 0.3).abs() < 1e-9);
        assert_eq!(residual.value["peak_time_ns"], 1_000);
        let velocity = report
            .observations
            .iter()
            .find(|item| {
                item.subject == "/joint_states/j1" && item.name == "velocity_field_abs_max"
            })
            .expect("velocity");
        assert_eq!(velocity.value["unit"], "unspecified");
        assert_eq!(velocity.value["envelope"], "not applied");
        assert_eq!(velocity.value["series"], "observation");
        assert_eq!(velocity.value["confirmed_measurement"], false);
        assert_eq!(velocity.value["value"], 3.0);
        let command_derivative = report
            .observations
            .iter()
            .find(|item| item.subject == "/joint_cmd/j1" && item.name == "derivative")
            .expect("command derivative");
        assert_eq!(command_derivative.value["series"], "command");
        assert_eq!(command_derivative.value["reason"], "insufficient samples");
        assert!(report
            .findings
            .iter()
            .all(|finding| !finding.summary.contains("velocity")));
        let finding = report
            .findings
            .iter()
            .find(|item| item.summary.contains("residual"))
            .expect("residual bound");
        assert_eq!(finding.requirement_id, "track_j1");
        assert_eq!(finding.timestamp_ns, Some(1_000));
        assert_eq!(finding.kind, "requirement_violation");
    }

    #[test]
    fn a_one_nanosecond_step_names_the_interval_on_the_jerk_estimate() {
        let mut cfg = config();
        cfg.topics.joint_state = vec!["/joint_states".into()];
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 1, 2, 0.0, vec![]),
                joint("/joint_states", 2, 3, 0.0, vec![]),
                joint("/joint_states", 3, 4, 1.0, vec![]),
                joint("/joint_states", 4, 5, 1.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let jerk = report
            .observations
            .iter()
            .find(|item| item.name == "estimated_jerk_abs_max")
            .expect("jerk estimate");
        assert_eq!(jerk.value["min_positive_dt_ns"], 1);
        assert_eq!(jerk.value["peak_dt_ns"], 1);
        assert_eq!(jerk.value["peak_time_ns"], 4);
        assert!(jerk.value["value"].as_f64().unwrap_or(0.0) > 1.0e15);
        assert!(report.findings.is_empty());
    }

    #[test]
    fn the_peak_jerk_interval_is_not_the_shortest_interval() {
        let mut cfg = config();
        cfg.topics.joint_state = vec!["/joint_states".into()];
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 1_000_000, 2, 0.0, vec![]),
                joint("/joint_states", 11_000_000, 3, 0.0, vec![]),
                joint("/joint_states", 21_000_000, 4, 0.0, vec![]),
                joint("/joint_states", 31_000_000, 5, 5.0, vec![]),
                joint("/joint_states", 41_000_000, 6, 10.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let jerk = report
            .observations
            .iter()
            .find(|item| item.name == "estimated_jerk_abs_max")
            .expect("jerk estimate");
        assert_eq!(jerk.value["min_positive_dt_ns"], 1_000_000);
        assert_eq!(jerk.value["peak_dt_ns"], 10_000_000);
        assert_eq!(jerk.value["peak_time_ns"], 31_000_000);
        cfg.numeric.jerk_abs_max = Some(1.0);
        let bounded = motion(&cfg, &decoded);
        let finding = bounded
            .findings
            .iter()
            .find(|item| item.summary.contains("jerk"))
            .expect("jerk bound");
        assert_eq!(finding.timestamp_ns, Some(31_000_000));
        assert_eq!(finding.kind, "requirement_violation");
        assert!(finding.summary.contains("recorded series"));
        assert!(finding.summary.contains("not an independently confirmed"));
        assert_eq!(finding.evidence["peak_dt_ns"], 10_000_000);
        assert_eq!(finding.evidence["min_positive_dt_ns"], 1_000_000);
    }

    #[test]
    fn a_command_jerk_bound_is_not_an_observed_joint_measurement() {
        let mut cfg = config();
        cfg.topics.joint_state = vec!["/joint_cmd".into()];
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.command_observation = Some(super::super::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "unit test".into(),
        });
        cfg.tracking.align_window_ns = Some(1_000_000);
        cfg.numeric.jerk_abs_max = Some(1.0);
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_cmd", 0, 1, 0.0, vec![]),
                joint("/joint_cmd", 1_000_000, 2, 0.0, vec![]),
                joint("/joint_cmd", 2_000_000, 3, 0.0, vec![]),
                joint("/joint_cmd", 3_000_000, 4, 0.0, vec![]),
                joint("/joint_cmd", 4_000_000, 5, 1.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let finding = report
            .findings
            .iter()
            .find(|item| item.summary.contains("jerk"))
            .expect("command jerk bound");
        assert_eq!(finding.kind, "requirement_violation");
        assert_eq!(finding.subject, "/joint_cmd/j1");
        assert!(finding.summary.contains("command series"));
        assert!(finding.summary.contains("not an independently confirmed"));
        assert_eq!(finding.evidence["series"], "command");
        assert_eq!(finding.evidence["peak_dt_ns"], 1_000_000);
        assert_eq!(finding.evidence["min_positive_dt_ns"], 1_000_000);
        assert!(!report
            .findings
            .iter()
            .any(|item| item.kind == "independently_confirmed_failure"));
    }

    #[test]
    fn a_later_smaller_wrench_does_not_replace_the_peak_time() {
        let mut cfg = config();
        cfg.wrenches.push(super::super::WrenchConfig {
            topic: "/ft".into(),
            frame_id: "wrist".into(),
            measurement: "wrist_wrench".into(),
            qualified_contact_model: false,
            force_abs_max: Some(1.0),
            torque_abs_max: Some(1.0),
            requirement_id: "ft_bound".into(),
        });
        let sample = |time: u64, force: f64, torque: f64| WrenchSample {
            topic: "/ft".into(),
            time: SampleTime {
                log_time_ns: time,
                publish_time_ns: time,
                header_ns: Some(i64::try_from(time).unwrap()),
                frame_id: "wrist".into(),
                sequence: u32::try_from(time).unwrap_or(1),
            },
            force: [force, 0.0, 0.0],
            torque: [0.0, torque, 0.0],
        };
        let decoded = DecodedRecording {
            wrenches: vec![sample(1_000, 5.0, 4.0), sample(2_000, 2.0, 4.0)],
            ..DecodedRecording::default()
        };
        let report = contact(&cfg, &decoded, Path::new("unused"));
        let force = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("force component"))
            .expect("force");
        let torque = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("torque component"))
            .expect("torque");
        assert_eq!(force.timestamp_ns, Some(1_000));
        assert_eq!(torque.timestamp_ns, Some(1_000));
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

    fn tf(time: u64, rotation: [f64; 4]) -> TransformSample {
        TransformSample {
            topic: "/tf".into(),
            time: SampleTime {
                log_time_ns: time,
                publish_time_ns: time,
                header_ns: Some(i64::try_from(time).unwrap()),
                frame_id: "base".into(),
                sequence: 1,
            },
            child_frame_id: "tool".into(),
            translation: [0.0; 3],
            rotation_xyzw: rotation,
        }
    }

    #[test]
    fn a_repeated_transform_is_resolved_at_the_wrench_time() {
        let mut cfg = config();
        cfg.gravity = Some(super::super::GravityConfig {
            frame_id: "base".into(),
            direction: [0.0, 1.0, 0.0],
            source: "unit test".into(),
        });
        cfg.wrenches.push(super::super::WrenchConfig {
            topic: "/ft".into(),
            frame_id: "tool".into(),
            measurement: "wrist_wrench".into(),
            qualified_contact_model: false,
            force_abs_max: None,
            torque_abs_max: None,
            requirement_id: String::new(),
        });
        let quarter = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        let decoded = DecodedRecording {
            wrenches: vec![WrenchSample {
                topic: "/ft".into(),
                time: SampleTime {
                    log_time_ns: 100,
                    publish_time_ns: 100,
                    header_ns: Some(100),
                    frame_id: "tool".into(),
                    sequence: 1,
                },
                force: [1.0, 0.0, 0.0],
                torque: [0.0; 3],
            }],
            transforms: vec![
                tf(10, quarter),
                tf(40, quarter),
                tf(200, [0.0, 0.0, 0.0, 1.0]),
            ],
            ..DecodedRecording::default()
        };
        let report = contact(&cfg, &decoded, Path::new("unused"));
        let along = report
            .observations
            .iter()
            .find(|item| item.name == "force_along_configured_gravity")
            .expect("gravity component");
        let value = along.value["value"].as_f64().expect("value");
        assert!((value - 1.0).abs() < 1e-9, "{value}");
        assert_eq!(along.value["timestamp_ns"], 100);
        assert!(!report.observations.iter().any(|item| {
            item.name == "gravity_component"
                && item
                    .value
                    .as_str()
                    .map(|text| text.contains("more than one"))
                    .unwrap_or(false)
        }));
    }

    #[test]
    fn an_untimed_transform_is_not_a_resolved_gravity_component() {
        let mut cfg = config();
        cfg.gravity = Some(super::super::GravityConfig {
            frame_id: "base".into(),
            direction: [0.0, 1.0, 0.0],
            source: "unit test".into(),
        });
        cfg.wrenches.push(super::super::WrenchConfig {
            topic: "/ft".into(),
            frame_id: "tool".into(),
            measurement: "wrist_wrench".into(),
            qualified_contact_model: false,
            force_abs_max: None,
            torque_abs_max: None,
            requirement_id: String::new(),
        });
        let quarter = [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ];
        let mut newer = tf(40, quarter);
        newer.time.header_ns = None;
        let decoded = DecodedRecording {
            wrenches: vec![WrenchSample {
                topic: "/ft".into(),
                time: SampleTime {
                    log_time_ns: 100,
                    publish_time_ns: 100,
                    header_ns: Some(100),
                    frame_id: "tool".into(),
                    sequence: 1,
                },
                force: [1.0, 0.0, 0.0],
                torque: [0.0; 3],
            }],
            transforms: vec![tf(10, [0.0, 0.0, 0.0, 1.0]), newer],
            ..DecodedRecording::default()
        };
        let on_log = contact(&cfg, &decoded, Path::new("unused"));
        let along = on_log
            .observations
            .iter()
            .find(|item| item.name == "force_along_configured_gravity")
            .expect("log-time gravity");
        let value = along.value["value"].as_f64().expect("value");
        assert!((value - 1.0).abs() < 1e-9, "{value}");
        cfg.clock.domain = "header_stamp".into();
        let on_header = contact(&cfg, &decoded, Path::new("unused"));
        assert!(!on_header
            .observations
            .iter()
            .any(|item| item.name == "force_along_configured_gravity"));
        assert!(on_header.observations.iter().any(|item| {
            item.name == "gravity_component"
                && item
                    .value
                    .as_str()
                    .is_some_and(|text| text.contains("no usable time"))
        }));
    }

    #[test]
    fn a_trajectory_without_time_from_start_is_not_a_passed_order_check() {
        let cfg = config();
        let point = |time: Option<i64>| TrajectoryPoint {
            positions: vec![0.0],
            velocities: Vec::new(),
            accelerations: Vec::new(),
            effort: Vec::new(),
            time_from_start_ns: time,
        };
        let sample = |points: Vec<TrajectoryPoint>| TrajectorySample {
            topic: "/traj".into(),
            time: SampleTime {
                log_time_ns: 1,
                publish_time_ns: 1,
                header_ns: Some(1),
                frame_id: String::new(),
                sequence: 1,
            },
            joint_names: vec!["j1".into()],
            points,
        };
        let missing = DecodedRecording {
            trajectories: vec![sample(vec![point(None), point(None)])],
            ..DecodedRecording::default()
        };
        let report = command(&cfg, &missing);
        assert_eq!(report.applicability, "inconclusive");
        assert_eq!(
            crate::regression::exit_status(std::slice::from_ref(&report), true),
            5
        );
        assert!(report.observations.iter().any(|item| {
            item.name == "trajectory_order"
                && item
                    .value
                    .as_str()
                    .map(|text| text.contains("inconclusive"))
                    .unwrap_or(false)
        }));
        assert!(report.findings.is_empty());
        let mixed = DecodedRecording {
            trajectories: vec![sample(vec![
                point(Some(0)),
                point(None),
                point(Some(5_000_000)),
            ])],
            ..DecodedRecording::default()
        };
        let partial = command(&cfg, &mixed);
        assert_eq!(
            partial
                .observations
                .iter()
                .find(|item| item.name == "time_from_start_absent")
                .expect("absent count")
                .value,
            json!(1)
        );
        assert!(partial.findings.is_empty());
        let backwards = DecodedRecording {
            trajectories: vec![sample(vec![point(Some(5)), point(Some(1))])],
            ..DecodedRecording::default()
        };
        let ordered = command(&cfg, &backwards);
        assert!(ordered
            .findings
            .iter()
            .any(|finding| finding.kind == "anomaly" && finding.summary.contains("earlier")));
        let mut configured = config();
        configured
            .topics
            .joint_trajectory
            .push("/arm_controller/joint_trajectory".into());
        let absent = command(&configured, &DecodedRecording::default());
        assert_eq!(absent.applicability, "inconclusive");
        assert!(absent
            .applicability_reason
            .contains("no trajectory message was decoded"));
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
        assert_eq!(report.applicability, "unavailable");
        assert!(report
            .applicability_reason
            .contains("no trajectory and no command-id topic"));
    }

    #[test]
    fn a_recorded_string_is_not_a_unit_or_a_joint_name() {
        let mut cfg = config();
        cfg.integrity.expected_topics.clear();
        let decoded = DecodedRecording {
            strings: vec![StringSample {
                topic: "io_teleop/robot_info".into(),
                log_time_ns: 10,
                publish_time_ns: 10,
                sequence: 1,
                data: "radians".into(),
            }],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &cfg,
            &inspection(&[("io_teleop/robot_info", "std_msgs/msg/String", "decodable")]),
            &decoded,
        );
        let field = report
            .observations
            .iter()
            .find(|item| item.name == "string_field")
            .expect("string");
        assert_eq!(field.value["first_text"], "radians");
        assert_eq!(field.value["interpreted_as_units"], false);
        assert_eq!(field.value["configured_as_command_id"], false);
        assert!(report
            .limitations
            .iter()
            .any(|item| item.contains("not read as a unit")));
        assert!(report.findings.is_empty());
        cfg.integrity.expected_topics = vec!["io_teleop/robot_info".into()];
        assert!(requested_topics(&cfg).contains("io_teleop/robot_info"));
    }

    #[test]
    fn a_header_stamp_clock_does_not_treat_a_string_gap_as_computed() {
        let mut cfg = config();
        cfg.clock.domain = "header_stamp".into();
        cfg.integrity.expected_topics.clear();
        cfg.integrity.max_gap_ns = Some(1);
        let decoded = DecodedRecording {
            strings: vec![
                StringSample {
                    topic: "/info".into(),
                    log_time_ns: 1,
                    publish_time_ns: 1,
                    sequence: 1,
                    data: "a".into(),
                },
                StringSample {
                    topic: "/info".into(),
                    log_time_ns: 1_000_000_000,
                    publish_time_ns: 1_000_000_000,
                    sequence: 2,
                    data: "b".into(),
                },
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &cfg,
            &inspection(&[("/info", "std_msgs/msg/String", "decodable")]),
            &decoded,
        );
        assert_eq!(report.applicability, "inconclusive");
        assert!(report.findings.is_empty());
        let untimed = report
            .observations
            .iter()
            .find(|item| item.name == "untimed_clock_samples")
            .expect("withheld");
        assert_eq!(untimed.value["timed"], 0);
        assert_eq!(untimed.value["untimed"], 2);
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "string_field"));
    }

    #[test]
    fn a_header_that_moves_backward_in_log_order_is_an_anomaly() {
        let mut cfg = config();
        cfg.clock.domain = "header_stamp".into();
        cfg.integrity.expected_topics.clear();
        cfg.integrity.max_gap_ns = None;
        let mut first = joint("/joint_states", 1_000_000, 1, 0.0, vec![]);
        first.time.header_ns = Some(5_000);
        let mut second = joint("/joint_states", 2_000_000, 2, 0.0, vec![]);
        second.time.header_ns = Some(1_000);
        let decoded = DecodedRecording {
            joints: vec![first, second],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        let finding = report
            .findings
            .iter()
            .find(|item| item.summary.contains("backwards"))
            .expect("reversal");
        assert_eq!(finding.kind, "anomaly");
        assert_eq!(finding.timestamp_ns, Some(1_000));
        assert!(finding.summary.contains("not a proven sensor drop"));
        assert_ne!(finding.kind, "requirement_violation");
        cfg.clock.domain = "log_time".into();
        let on_log = integrity(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        assert!(on_log
            .findings
            .iter()
            .all(|item| !item.summary.contains("backwards")));
    }

    #[test]
    fn a_header_log_difference_without_a_bound_is_not_a_violation() {
        let mut cfg = config();
        cfg.integrity.expected_topics.clear();
        cfg.clock.compare_header_and_log = false;
        cfg.integrity.stale_ns = None;
        let mut near = joint("/joint_states", 1_000_000_000, 1, 0.0, vec![]);
        near.time.header_ns = Some(1_000_000_000 - 100);
        let mut middle = joint("/joint_states", 1_010_000_000, 2, 0.0, vec![]);
        middle.time.header_ns = Some(1_010_000_000 - 724_000_000);
        let mut far = joint("/joint_states", 1_020_000_000, 3, 0.0, vec![]);
        far.time.header_ns = Some(1_020_000_000 - 732_910_148);
        let decoded = DecodedRecording {
            joints: vec![near, middle, far],
            ..DecodedRecording::default()
        };
        let report = integrity(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/msg/JointState", "decodable")]),
            &decoded,
        );
        assert!(report.findings.is_empty());
        let field = report
            .observations
            .iter()
            .find(|item| item.name == "header_vs_log")
            .expect("header log");
        assert_eq!(field.value["header_minus_log_ns"], -732_910_148);
        assert_eq!(field.value["max_abs_delta_ns"], 732_910_148);
        assert_eq!(field.value["median_header_minus_log_ns"], -724_000_000.0);
        assert_eq!(field.value["min_header_minus_log_ns"], -732_910_148);
        assert_eq!(field.value["max_header_minus_log_ns"], -100);
        assert_eq!(field.value["bound_applied"], false);
        assert_eq!(field.value["header_absent"], 0);
    }

    #[test]
    fn a_header_offset_larger_than_the_alignment_window_is_not_a_tracking_match() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.integrity.expected_topics.clear();
        cfg.command_observation = Some(crate::regression::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        cfg.tracking.align_window_ns = Some(20_000_000);
        let mut command = joint("/joint_cmd", 1_000_000_000, 1, 0.1, vec![]);
        command.time.header_ns = Some(1_000_000_000 - 100);
        let mut observed = joint("/joint_states", 1_000_000_000, 1, 0.4, vec![]);
        observed.time.header_ns = Some(1_000_000_000 - 724_000_000);
        let decoded = DecodedRecording {
            joints: vec![command, observed],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        let field = report
            .observations
            .iter()
            .find(|item| item.name == "header_offset_vs_alignment")
            .expect("offset");
        assert_eq!(field.value["header_alignment"], "not used");
        assert!(
            field.value["command_minus_observation_ns"]
                .as_f64()
                .unwrap()
                > 20_000_000.0
        );
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        assert!(!report
            .findings
            .iter()
            .any(|item| item.kind == "requirement_violation"));
        cfg.clock.domain = "header_stamp".into();
        let on_header = motion(&cfg, &decoded);
        let withheld = on_header
            .observations
            .iter()
            .find(|item| item.name == "header_offset_vs_alignment")
            .expect("header clock");
        assert_eq!(on_header.applicability, "inconclusive");
        assert!(on_header
            .applicability_reason
            .contains("residuals were not computed"));
        assert_eq!(withheld.value["header_alignment"], "not computed");
        assert!(!on_header
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        assert!(on_header
            .limitations
            .iter()
            .any(|item| item.contains("not a log-time match")));
        assert!(!on_header
            .findings
            .iter()
            .any(|item| item.kind == "requirement_violation"));
        cfg.clock.domain = "publish_time".into();
        let on_publish = motion(&cfg, &decoded);
        assert!(on_publish
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        assert_eq!(
            on_publish
                .observations
                .iter()
                .find(|item| item.name == "header_offset_vs_alignment")
                .expect("header note")
                .value["header_alignment"],
            "not used"
        );
        let mut shifted = decoded.clone();
        shifted.joints[1].time.publish_time_ns = shifted.joints[1].time.log_time_ns + 724_000_000;
        for sample in &mut shifted.joints {
            sample.time.header_ns = Some(sample.time.log_time_ns as i64);
        }
        let withheld_publish = motion(&cfg, &shifted);
        let publish_field = withheld_publish
            .observations
            .iter()
            .find(|item| item.name == "publish_offset_vs_alignment")
            .expect("publish clock");
        assert_eq!(withheld_publish.applicability, "inconclusive");
        assert!(withheld_publish
            .applicability_reason
            .contains("publish_time"));
        assert!(withheld_publish
            .applicability_reason
            .contains("residuals were not computed"));
        assert_eq!(publish_field.value["publish_alignment"], "not computed");
        assert!(!withheld_publish
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        assert!(withheld_publish
            .limitations
            .iter()
            .any(|item| item.contains("not a log-time match")));
        assert!(!withheld_publish
            .findings
            .iter()
            .any(|item| item.kind == "requirement_violation"));
        cfg.clock.domain = "log_time".into();
        let mut same = decoded;
        for sample in &mut same.joints {
            sample.time.header_ns = Some(sample.time.log_time_ns as i64 - 100);
        }
        let aligned = motion(&cfg, &same);
        assert!(!aligned
            .observations
            .iter()
            .any(|item| item.name == "header_offset_vs_alignment"));
    }

    #[test]
    fn a_missing_header_on_a_header_clock_is_not_a_partial_residual() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = None;
        cfg.integrity.expected_topics.clear();
        cfg.command_observation = Some(crate::regression::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "test".into(),
        });
        cfg.tracking.align_window_ns = Some(20_000_000);
        let mut command = joint("/joint_cmd", 1_000_000_000, 1, 0.1, vec![]);
        command.time.header_ns = None;
        let observed = joint("/joint_states", 1_000_000_000, 1, 0.4, vec![]);
        let decoded = DecodedRecording {
            joints: vec![command, observed],
            ..DecodedRecording::default()
        };
        let on_log = motion(&cfg, &decoded);
        assert!(on_log
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        cfg.clock.domain = "header_stamp".into();
        let on_header = motion(&cfg, &decoded);
        let field = on_header
            .observations
            .iter()
            .find(|item| item.name == "untimed_samples")
            .expect("untimed");
        assert_eq!(on_header.applicability, "inconclusive");
        assert!(on_header.applicability_reason.contains("no usable time"));
        assert_eq!(field.value["command_untimed"], json!(1));
        assert_eq!(field.value["observation_untimed"], json!(0));
        assert!(!on_header
            .observations
            .iter()
            .any(|item| item.name == "tracking_abs_max"));
        assert!(!on_header
            .findings
            .iter()
            .any(|item| item.kind == "requirement_violation"));
    }

    #[test]
    fn a_nonfinite_position_is_not_a_finite_envelope() {
        let mut cfg = config();
        cfg.joints[0].position_min = None;
        cfg.joints[0].position_max = Some(0.1);
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, f64::NAN, vec![]),
                joint("/joint_states", 2_000, 2, 0.5, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = motion(&cfg, &decoded);
        assert_eq!(report.applicability, "inconclusive");
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "nonfinite_motion_samples"));
        assert!(!report
            .observations
            .iter()
            .any(|item| item.name == "position_range"));
        assert!(!report.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.subject == "/joint_states/j1"
        }));
        cfg.compare.alignment = "recorded_time".into();
        cfg.compare.align_window_ns = Some(10_000);
        cfg.compare.max_position_delta = Some(0.01);
        cfg.compare.requirement_id = "position_delta".into();
        let baseline = DecodedRecording {
            joints: vec![joint("/joint_states", 1_000, 1, 0.0, vec![])],
            ..DecodedRecording::default()
        };
        let (findings, observations, limits) = position_deltas(&cfg, &baseline, &decoded);
        assert!(findings.is_empty());
        assert!(observations
            .iter()
            .all(|item| item.name != "max_abs_position_delta"));
        assert!(observations
            .iter()
            .any(|item| item.name == "nonfinite_compare_samples"));
        assert!(limits
            .iter()
            .any(|item| item.contains("not a finite position difference")));
    }

    #[test]
    fn an_untimed_sample_is_not_omitted_from_the_position_envelope() {
        let mut cfg = config();
        cfg.integrity.expected_topics.clear();
        cfg.joints[0].position_min = Some(-1.0);
        cfg.joints[0].position_max = Some(1.0);
        let mut outside = joint("/joint_states", 1_000_000_000, 1, 5.0, vec![]);
        outside.time.header_ns = None;
        let inside = joint("/joint_states", 1_010_000_000, 2, 0.1, vec![]);
        let command = joint("/joint_cmd", 1_000_000_000, 1, 0.1, vec![]);
        let decoded = DecodedRecording {
            joints: vec![outside, inside, command],
            ..DecodedRecording::default()
        };
        let on_log = motion(&cfg, &decoded);
        assert!(on_log.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.subject == "/joint_states/j1"
        }));
        cfg.clock.domain = "header_stamp".into();
        let on_header = motion(&cfg, &decoded);
        let field = on_header
            .observations
            .iter()
            .find(|item| item.name == "untimed_motion_samples")
            .expect("untimed motion");
        assert_eq!(on_header.applicability, "inconclusive");
        assert!(on_header
            .applicability_reason
            .contains("envelope and derivative were not computed"));
        assert_eq!(field.value["untimed"], json!(1));
        assert_eq!(field.value["timed"], json!(1));
        assert!(!on_header.findings.iter().any(|finding| {
            finding.kind == "requirement_violation" && finding.subject == "/joint_states/j1"
        }));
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
        assert_eq!(finding.timestamp_ns, Some(2));
    }

    #[test]
    fn a_repeated_command_id_uses_the_publish_clock_when_that_clock_is_configured() {
        let mut cfg = config();
        cfg.clock.domain = "publish_time".into();
        cfg.command_ids = Some(super::super::CommandIdConfig {
            topic: "/command_id".into(),
            duplicate_is_requirement: false,
        });
        let decoded = DecodedRecording {
            strings: vec![
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 10,
                    publish_time_ns: 30,
                    sequence: 1,
                    data: "same".into(),
                },
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 20,
                    publish_time_ns: 15,
                    sequence: 2,
                    data: "same".into(),
                },
            ],
            ..DecodedRecording::default()
        };
        let report = command(&cfg, &decoded);
        let finding = report
            .findings
            .iter()
            .find(|finding| finding.summary.contains("replayed command_id"))
            .expect("repeat");
        assert_eq!(finding.timestamp_ns, Some(30));
    }

    #[test]
    fn a_header_stamp_clock_does_not_order_command_ids_by_log_time() {
        let mut cfg = config();
        cfg.clock.domain = "header_stamp".into();
        cfg.command_ids = Some(super::super::CommandIdConfig {
            topic: "/command_id".into(),
            duplicate_is_requirement: true,
        });
        let decoded = DecodedRecording {
            strings: vec![
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 10,
                    publish_time_ns: 10,
                    sequence: 1,
                    data: "same".into(),
                },
                StringSample {
                    topic: "/command_id".into(),
                    log_time_ns: 20,
                    publish_time_ns: 20,
                    sequence: 2,
                    data: "same".into(),
                },
            ],
            ..DecodedRecording::default()
        };
        let report = command(&cfg, &decoded);
        assert!(report.findings.is_empty());
        assert_eq!(report.applicability, "inconclusive");
        assert!(report
            .observations
            .iter()
            .any(|item| item.name == "command_ids"
                && item
                    .value
                    .as_str()
                    .unwrap_or("")
                    .contains("no header stamp")));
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
            applicability_note: "synthetic actuator identity only".into(),
            rights_permitted_use: rights.into(),
            source_id: "fixture-policy:actuator-limit".into(),
            source_revision: "v1".into(),
            evidence_sha256: "cd".repeat(32),
            original_evidence_sha256: "ab".repeat(32),
            applicable,
            original_evidence_path: String::new(),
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
        cfg.task_id.clear();
        let (unaligned, _, limits) = position_deltas(&cfg, &baseline, &shifted);
        assert!(unaligned.is_empty());
        assert!(limits.iter().any(|item| item.contains("empty identity")));
    }

    #[test]
    fn a_position_delta_violation_uses_the_candidate_peak_time() {
        let mut cfg = config();
        cfg.compare.alignment = "recorded_time".into();
        cfg.compare.align_window_ns = Some(1_000);
        cfg.compare.max_position_delta = Some(0.1);
        cfg.compare.requirement_id = "position_delta".into();
        let baseline = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, 0.0, vec![]),
                joint("/joint_states", 2_000, 2, 0.0, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let larger_later = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, 0.2, vec![]),
                joint("/joint_states", 2_000, 2, 0.5, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let (findings, _, _) = position_deltas(&cfg, &baseline, &larger_later);
        let finding = findings
            .iter()
            .find(|item| item.subject == "/joint_states/j1")
            .expect("delta");
        assert_eq!(finding.timestamp_ns, Some(2_000));
        let equal = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, 0.5, vec![]),
                joint("/joint_states", 2_000, 2, 0.5, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let (equal_findings, _, _) = position_deltas(&cfg, &baseline, &equal);
        let equal_finding = equal_findings
            .iter()
            .find(|item| item.subject == "/joint_states/j1")
            .expect("equal delta");
        assert_eq!(equal_finding.timestamp_ns, Some(1_000));
        cfg.compare.alignment = "normalized_time".into();
        let (normalized, _, _) = position_deltas(
            &cfg,
            &DecodedRecording {
                joints: vec![
                    joint("/joint_states", 10_000, 1, 0.0, vec![]),
                    joint("/joint_states", 11_000, 2, 0.0, vec![]),
                ],
                ..DecodedRecording::default()
            },
            &DecodedRecording {
                joints: vec![
                    joint("/joint_states", 50_000, 1, 0.2, vec![]),
                    joint("/joint_states", 51_000, 2, 0.5, vec![]),
                ],
                ..DecodedRecording::default()
            },
        );
        let normalized_finding = normalized
            .iter()
            .find(|item| item.subject == "/joint_states/j1")
            .expect("normalized delta");
        assert_eq!(normalized_finding.timestamp_ns, Some(51_000));
    }

    #[test]
    fn an_unaligned_position_is_not_a_zero_delta() {
        let mut cfg = config();
        cfg.compare.alignment = "recorded_time".into();
        cfg.compare.align_window_ns = Some(1_000);
        cfg.compare.max_position_delta = Some(0.01);
        cfg.compare.requirement_id = "position_delta".into();
        let baseline = DecodedRecording {
            joints: vec![joint("/joint_states", 1_000, 1, 0.1, vec![])],
            ..DecodedRecording::default()
        };
        let candidate = DecodedRecording {
            joints: vec![joint("/joint_states", 1_000_000_000, 1, 5.0, vec![])],
            ..DecodedRecording::default()
        };
        let (findings, observations, limits) = position_deltas(&cfg, &baseline, &candidate);
        assert!(findings.is_empty());
        assert!(observations
            .iter()
            .all(|item| item.name != "max_abs_position_delta"));
        assert!(observations.iter().any(|item| {
            item.subject == "/joint_states/j1" && item.name == "position_alignment"
        }));
        assert!(limits
            .iter()
            .any(|item| item.contains("not a zero difference")));
        cfg.topics.joint_state.clear();
        cfg.topics.pose_array = vec!["/ee".into()];
        let mut far = pose_sample(5.0, 1.0);
        far.time.log_time_ns = 1_000_000_000;
        far.time.publish_time_ns = 1_000_000_000;
        far.time.header_ns = Some(1_000_000_000);
        let (pose_findings, pose_observations, _) = position_deltas(
            &cfg,
            &DecodedRecording {
                poses: vec![pose_sample(0.1, 1.0)],
                ..DecodedRecording::default()
            },
            &DecodedRecording {
                poses: vec![far],
                ..DecodedRecording::default()
            },
        );
        assert!(pose_findings.is_empty());
        assert!(pose_observations
            .iter()
            .all(|item| item.name != "max_abs_position_delta"));
        assert!(pose_observations
            .iter()
            .any(|item| item.subject == "/ee[0].x" && item.name == "position_alignment"));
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
    fn a_nonfinite_twist_or_wrench_is_not_a_bound_from_the_other_samples() {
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
        let mut later = twist_sample([5.0, 0.0, 0.0]);
        later.time.log_time_ns = 2_000;
        later.time.publish_time_ns = 2_000;
        later.time.header_ns = Some(2_000);
        let twist_report = motion(
            &cfg,
            &DecodedRecording {
                twists: vec![twist_sample([f64::NAN, 0.0, 0.0]), later],
                ..DecodedRecording::default()
            },
        );
        assert_eq!(twist_report.applicability, "inconclusive");
        assert!(twist_report
            .observations
            .iter()
            .any(|item| item.name == "nonfinite_twist_samples"));
        assert!(twist_report.findings.is_empty());
        cfg.wrenches.push(super::super::WrenchConfig {
            topic: "/ft".into(),
            frame_id: "wrist".into(),
            measurement: "wrist_wrench".into(),
            qualified_contact_model: false,
            force_abs_max: Some(1.0),
            torque_abs_max: None,
            requirement_id: "ft_bound".into(),
        });
        let wrench = |time: u64, force: f64| WrenchSample {
            topic: "/ft".into(),
            time: SampleTime {
                log_time_ns: time,
                publish_time_ns: time,
                header_ns: Some(i64::try_from(time).unwrap()),
                frame_id: "wrist".into(),
                sequence: u32::try_from(time).unwrap_or(1),
            },
            force: [force, 0.0, 0.0],
            torque: [0.0; 3],
        };
        let wrench_report = contact(
            &cfg,
            &DecodedRecording {
                wrenches: vec![wrench(1_000, f64::NAN), wrench(2_000, 5.0)],
                ..DecodedRecording::default()
            },
            Path::new("unused"),
        );
        assert_eq!(wrench_report.applicability, "inconclusive");
        assert!(wrench_report
            .observations
            .iter()
            .any(|item| item.name == "nonfinite_wrench_samples"));
        assert!(wrench_report
            .observations
            .iter()
            .all(|item| item.name != "wrench_component_abs_max"));
        assert!(wrench_report.findings.is_empty());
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

    #[test]
    fn a_configured_topic_with_no_samples_is_inconclusive() {
        let mut cfg = config();
        cfg.joints.clear();
        cfg.topics.joint_state = vec!["/joint_states".into()];
        let joints = motion(&cfg, &DecodedRecording::default());
        assert_eq!(joints.applicability, "inconclusive");
        assert!(joints.applicability_reason.contains("/joint_states"));
        assert_eq!(
            crate::regression::exit_status(std::slice::from_ref(&joints), true),
            5
        );
        cfg.topics.joint_state.clear();
        cfg.topics.twist = vec!["/cmd_vel".into()];
        let twist = motion(&cfg, &DecodedRecording::default());
        assert_eq!(twist.applicability, "inconclusive");
        assert!(twist.applicability_reason.contains("twist topic"));
        assert_eq!(
            crate::regression::exit_status(std::slice::from_ref(&twist), true),
            5
        );
    }

    fn named_joint(names: &[&str], positions: &[f64], effort: &[f64], topic: &str) -> JointSample {
        JointSample {
            topic: topic.into(),
            time: SampleTime {
                log_time_ns: 1000,
                publish_time_ns: 1000,
                header_ns: Some(1000),
                frame_id: "base".into(),
                sequence: 1,
            },
            name: names.iter().map(|name| (*name).to_string()).collect(),
            position: positions.to_vec(),
            velocity: Vec::new(),
            effort: effort.to_vec(),
        }
    }

    #[test]
    fn effort_saturation_beside_a_tracking_violation_is_a_suspected_cause() {
        let mut cfg = config();
        cfg.topics.joint_state = vec!["/joint_states".into(), "/joint_cmd".into()];
        cfg.joints[0].effort_abs_max = Some(1.0);
        cfg.joints[0].effort_semantics = "torque".into();
        cfg.joints.push(super::super::JointConfig {
            name: "nj1".into(),
            identity: "fixture/nj1".into(),
            joint_type: "revolute".into(),
            position_unit: "rad".into(),
            position_min: Some(-1.0),
            position_max: Some(1.0),
            velocity_unit: String::new(),
            velocity_abs_max: None,
            effort_abs_max: Some(1.0),
            effort_semantics: "torque".into(),
            requirement_id: "nj1_effort".into(),
            topics: Vec::new(),
            effort_claim: None,
        });
        cfg.command_observation = Some(super::super::CommandLink {
            command_topic: "/joint_cmd".into(),
            observation_topic: "/joint_states".into(),
            relationship: "same_joint_names_position".into(),
            source: "unit test".into(),
        });
        cfg.tracking.position_residual_max = Some(0.1);
        cfg.tracking.align_window_ns = Some(20_000_000);
        cfg.tracking.requirement_id = "track_j1".into();
        let command = named_joint(&["j1", "nj1"], &[0.0, 0.0], &[0.0, 0.0], "/joint_cmd");
        let separated = motion(
            &cfg,
            &DecodedRecording {
                joints: vec![
                    command.clone(),
                    named_joint(&["j1", "nj1"], &[0.4, 0.0], &[0.2, 5.0], "/joint_states"),
                ],
                ..DecodedRecording::default()
            },
        );
        assert!(separated
            .findings
            .iter()
            .any(|finding| finding.kind == "requirement_violation"
                && finding.subject.ends_with("/j1")));
        assert!(!separated
            .findings
            .iter()
            .any(|finding| finding.kind == "suspected_cause"));
        let associated = motion(
            &cfg,
            &DecodedRecording {
                joints: vec![
                    command,
                    named_joint(&["j1", "nj1"], &[0.4, 0.0], &[5.0, 0.0], "/joint_states"),
                ],
                ..DecodedRecording::default()
            },
        );
        let cause = associated
            .findings
            .iter()
            .find(|finding| finding.kind == "suspected_cause")
            .expect("suspected association");
        assert_eq!(cause.subject, "/joint_states/j1");
        assert_eq!(cause.timestamp_ns, Some(1000));
        assert!(cause
            .summary
            .contains("not an independently confirmed cause"));
        assert!(!associated
            .findings
            .iter()
            .any(|finding| finding.kind == "independently_confirmed_failure"));
        assert_eq!(
            associated
                .findings
                .iter()
                .filter(|finding| finding.kind == "suspected_cause")
                .count(),
            1
        );
    }

    fn pose_sample(z: f64, orientation_w: f64) -> PoseSample {
        PoseSample {
            topic: "/ee".into(),
            time: SampleTime {
                log_time_ns: 1_000,
                publish_time_ns: 1_000,
                header_ns: Some(1_000),
                frame_id: "base".into(),
                sequence: 1,
            },
            poses: vec![PoseValue {
                position: [0.0, 0.0, z],
                orientation_xyzw: [0.0, 0.0, 0.0, orientation_w],
            }],
        }
    }

    #[test]
    fn a_pose_bound_requires_a_meter_unit_and_an_index_is_not_a_link_name() {
        let mut cfg = config();
        cfg.topics.pose_array = vec!["/ee".into()];
        cfg.units.pose_position = "unspecified".into();
        let decoded = DecodedRecording {
            poses: vec![pose_sample(0.5, 1.0)],
            ..DecodedRecording::default()
        };
        let unnamed = end_effector_pose(&cfg, &decoded);
        assert!(unnamed.findings.is_empty());
        assert_eq!(unnamed.applicability, "applicable");
        assert!(unnamed
            .observations
            .iter()
            .any(|item| { item.name == "frame_ids" && item.value == json!(["base"]) }));
        let mut empty_frame = pose_sample(0.1, 1.0);
        empty_frame.time.frame_id.clear();
        let empty_report = end_effector_pose(
            &cfg,
            &DecodedRecording {
                poses: vec![empty_frame],
                ..DecodedRecording::default()
            },
        );
        assert!(empty_report.observations.iter().any(|item| {
            item.name == "frame_id"
                && item.value == json!("absent on every decoded message; no frame was inferred")
        }));
        assert!(unnamed.observations.iter().any(|item| {
            item.name == "pose_envelope"
                && item.value
                    == json!("no bound configured; the topic name was not used as a position limit")
        }));
        let mut split = pose_sample(0.2, 1.0);
        split.time.frame_id.clear();
        split.poses.push(PoseValue {
            position: [0.9, 0.0, 0.1],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        });
        let split_report = end_effector_pose(
            &cfg,
            &DecodedRecording {
                poses: vec![split],
                ..DecodedRecording::default()
            },
        );
        let index0 = split_report
            .observations
            .iter()
            .find(|item| item.subject == "/ee[0]" && item.name == "position_abs_max")
            .expect("index 0");
        let index1 = split_report
            .observations
            .iter()
            .find(|item| item.subject == "/ee[1]" && item.name == "position_abs_max")
            .expect("index 1");
        assert_eq!(index0.value["z"], 0.2);
        assert_eq!(index1.value["x"], 0.9);
        assert!(split_report.observations.iter().any(|item| {
            item.name == "frame_id"
                && item.value == json!("absent on every decoded message; no frame was inferred")
        }));
        cfg.poses.push(super::super::PoseLimit {
            topic: "/ee".into(),
            index: Some(0),
            component: "z".into(),
            unit: "m".into(),
            abs_max: 0.1,
            requirement_id: "ee_z".into(),
        });
        let withheld = end_effector_pose(&cfg, &decoded);
        assert!(withheld.findings.is_empty());
        assert!(withheld
            .observations
            .iter()
            .any(|item| { item.subject == "/ee[0].z" && item.name == "pose_envelope" }));
        cfg.units.pose_position = "m".into();
        let limited = end_effector_pose(&cfg, &decoded);
        let finding = limited
            .findings
            .iter()
            .find(|finding| finding.requirement_id == "ee_z")
            .expect("z bound");
        assert_eq!(finding.subject, "/ee[0].z");
        assert_eq!(finding.kind, "requirement_violation");
        cfg.poses[0].component = "quaternion_norm_error".into();
        cfg.poses[0].unit = "1".into();
        cfg.poses[0].abs_max = 1.0e-6;
        cfg.poses[0].requirement_id = "quat_norm".into();
        let unit_quat = end_effector_pose(&cfg, &decoded);
        assert!(unit_quat
            .findings
            .iter()
            .all(|finding| finding.requirement_id != "quat_norm"));
        let tilted = DecodedRecording {
            poses: vec![pose_sample(0.0, 0.5)],
            ..DecodedRecording::default()
        };
        let bad_quat = end_effector_pose(&cfg, &tilted);
        assert!(bad_quat.findings.iter().any(|finding| {
            finding.requirement_id == "quat_norm"
                && finding.subject == "/ee[0].quaternion_norm_error"
        }));
    }

    #[test]
    fn a_pose_component_shift_keeps_the_comparison_requirement() {
        let mut cfg = config();
        cfg.topics.joint_state.clear();
        cfg.topics.pose_array = vec!["/ee".into()];
        cfg.compare.alignment = "normalized_time".into();
        cfg.compare.align_window_ns = Some(1_000_000);
        cfg.compare.max_position_delta = Some(0.1);
        cfg.compare.requirement_id = "synthetic_pose_delta".into();
        let baseline = DecodedRecording {
            poses: vec![pose_sample(0.0, 1.0)],
            ..DecodedRecording::default()
        };
        let mut shifted = pose_sample(0.25, 1.0);
        shifted.time.log_time_ns = 9_000;
        shifted.time.publish_time_ns = 9_000;
        shifted.time.header_ns = Some(9_000);
        let candidate = DecodedRecording {
            poses: vec![shifted],
            ..DecodedRecording::default()
        };
        let (findings, observations, _) = position_deltas(&cfg, &baseline, &candidate);
        let finding = findings
            .iter()
            .find(|finding| finding.subject == "/ee[0].z")
            .expect("z delta");
        assert_eq!(finding.requirement_id, "synthetic_pose_delta");
        assert!(findings.iter().all(|finding| finding.subject != "/ee[0].x"));
        assert!(observations
            .iter()
            .any(|item| item.subject == "/ee[0].x" && item.name == "max_abs_position_delta"));
    }

    fn report_with(check_id: &str, findings: Vec<Finding>) -> Report {
        Report {
            schema: super::super::REPORT_SCHEMA.into(),
            classification: "test".into(),
            tool_confirmed_physical_measurement: false,
            robot_id: "fixture".into(),
            task_id: "fold".into(),
            condition_id: "same-table".into(),
            recording_class: "synthetic".into(),
            recording_sha256: "aa".into(),
            config_sha256: "bb".into(),
            evidence_sha256: "cc".into(),
            fingerprint_scope: super::super::report_fingerprint_scope(),
            exit_class: "completed_no_requirement_violation".into(),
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
            checks: vec![CheckReport {
                id: check_id.into(),
                inputs: Vec::new(),
                assumptions: Vec::new(),
                applicability: "applicable".into(),
                applicability_reason: "test".into(),
                threshold_source: "test".into(),
                findings,
                observations: Vec::new(),
                limitations: Vec::new(),
                reproduction: "test".into(),
            }],
            timing: super::super::Timing {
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
        }
    }

    #[test]
    fn an_introduced_violation_keeps_its_requirement_identity() {
        let baseline = report_with(
            "actuator_motion",
            vec![violation(
                Some(10),
                "/joint_states/j1",
                "shared_limit",
                "already present".into(),
                json!({}),
            )],
        );
        let candidate = report_with(
            "actuator_motion",
            vec![
                violation(
                    Some(10),
                    "/joint_states/j1",
                    "shared_limit",
                    "already present".into(),
                    json!({}),
                ),
                Finding {
                    kind: "requirement_violation".into(),
                    severity: "fail".into(),
                    timestamp_ns: Some(50),
                    subject: "/joint_states/j1".into(),
                    requirement_id: "new_limit".into(),
                    summary: "new".into(),
                    evidence: json!({}),
                },
                Finding {
                    kind: "independently_confirmed_failure".into(),
                    severity: "fail".into(),
                    timestamp_ns: Some(80),
                    subject: "/joint_states/j1".into(),
                    requirement_id: "measured_miss".into(),
                    summary: "confirmed".into(),
                    evidence: json!({}),
                },
                Finding {
                    kind: "suspected_cause".into(),
                    severity: "warning".into(),
                    timestamp_ns: Some(90),
                    subject: "/joint_states/j1".into(),
                    requirement_id: "guess".into(),
                    summary: "not a regression finding".into(),
                    evidence: json!({}),
                },
            ],
        );
        let (findings, observations, _) = compare_reports(&config(), &baseline, &candidate);
        let introduced = findings
            .iter()
            .find(|finding| finding.requirement_id == "new_limit")
            .expect("new requirement");
        assert_eq!(introduced.kind, "requirement_violation");
        assert_eq!(introduced.timestamp_ns, Some(50));
        assert_eq!(introduced.subject, "/joint_states/j1");
        let confirmed = findings
            .iter()
            .find(|finding| finding.requirement_id == "measured_miss")
            .expect("confirmed failure");
        assert_eq!(confirmed.kind, "independently_confirmed_failure");
        assert_eq!(confirmed.timestamp_ns, Some(80));
        assert!(findings
            .iter()
            .all(|finding| finding.requirement_id != "shared_limit"));
        assert!(findings
            .iter()
            .all(|finding| finding.requirement_id != "guess"));
        assert!(observations
            .iter()
            .all(|item| item.name != "violation_absent_in_candidate"));
    }

    #[test]
    fn an_inconclusive_check_is_not_a_clean_regression() {
        let baseline = report_with(
            "actuator_motion",
            vec![violation(
                Some(10),
                "/joint_states/j1",
                "shared_limit",
                "already present".into(),
                json!({}),
            )],
        );
        let mut candidate = report_with("actuator_motion", vec![]);
        candidate.checks[0].applicability = "inconclusive".into();
        let (findings, observations, limits) = compare_reports(&config(), &baseline, &candidate);
        assert!(findings.is_empty());
        assert!(observations
            .iter()
            .all(|item| item.name != "violation_absent_in_candidate"));
        assert!(observations
            .iter()
            .any(|item| item.name == "comparison_withheld"));
        assert!(limits
            .iter()
            .any(|item| item.contains("not a complete regression result")));
        let mut baseline_open = report_with("actuator_motion", vec![]);
        baseline_open.checks[0].applicability = "inconclusive".into();
        let candidate_hit = report_with(
            "actuator_motion",
            vec![violation(
                Some(50),
                "/joint_states/j1",
                "new_limit",
                "new".into(),
                json!({}),
            )],
        );
        let (withheld, withheld_observations, _) =
            compare_reports(&config(), &baseline_open, &candidate_hit);
        assert!(withheld.is_empty());
        assert!(withheld_observations
            .iter()
            .any(|item| item.name == "comparison_withheld"));
        let mut candidate_partial = report_with(
            "actuator_motion",
            vec![violation(
                Some(50),
                "/joint_states/j1",
                "computed_limit",
                "computed while the check is inconclusive".into(),
                json!({}),
            )],
        );
        candidate_partial.checks[0].applicability = "inconclusive".into();
        let baseline_clear = report_with("actuator_motion", vec![]);
        let (kept, kept_observations, _) =
            compare_reports(&config(), &baseline_clear, &candidate_partial);
        assert!(kept
            .iter()
            .any(|finding| finding.requirement_id == "computed_limit"));
        assert!(kept_observations
            .iter()
            .any(|item| item.name == "comparison_withheld"));
    }

    #[test]
    fn an_unconfigured_check_is_not_an_incomplete_regression() {
        let mut baseline = report_with("contact_grasp", vec![]);
        baseline.checks[0].applicability = "unavailable".into();
        let mut candidate = report_with("contact_grasp", vec![]);
        candidate.checks[0].applicability = "unavailable".into();
        let (findings, observations, limits) = compare_reports(&config(), &baseline, &candidate);
        assert!(findings.is_empty());
        assert!(observations
            .iter()
            .any(|item| item.name == "comparison_withheld"));
        assert!(limits
            .iter()
            .any(|item| item.contains("was not configured")));
        assert!(limits
            .iter()
            .all(|item| !item.contains("not a complete regression result")));
        assert!(limits.iter().all(|item| !item.contains("inconclusive")));
    }

    #[test]
    fn a_bag_publish_time_is_the_check_clock() {
        use realityos_ros2::cdr_msgs::{encode_joint_state, Header, JointStateMsg};
        use realityos_ros2::native::{
            read_bytes, write_bag, BagCompression, OutgoingMessage, JOINT_STATE_SCHEMA,
        };
        use std::collections::BTreeSet;
        let payload = encode_joint_state(&JointStateMsg {
            header: Header {
                sec: 7,
                nanosec: 0,
                frame_id: "base".into(),
            },
            name: vec!["j1".into()],
            position: vec![2.0],
            velocity: vec![],
            effort: vec![],
        })
        .expect("encode");
        let bytes = write_bag(
            &[OutgoingMessage {
                topic: "/joint_states".into(),
                schema_name: "sensor_msgs/msg/JointState".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: JOINT_STATE_SCHEMA.into(),
                log_time_ns: 1_000_000_000,
                publish_time_ns: Some(9_000_000_000),
                sequence: 1,
                payload,
            }],
            BagCompression::Zstd,
            true,
            Some(1024),
        )
        .expect("write");
        let mut topics = BTreeSet::new();
        topics.insert("/joint_states".into());
        let read = read_bytes(&bytes, &topics).expect("read");
        let mut cfg = config();
        cfg.clock.domain = "publish_time".into();
        cfg.topics.joint_state = vec!["/joint_states".into()];
        let checks = run_checks(
            &cfg,
            &read.inspection,
            &read.decoded,
            std::path::Path::new("bag"),
        );
        let motion = checks
            .iter()
            .find(|check| check.id == "actuator_motion")
            .expect("motion");
        let finding = motion
            .findings
            .iter()
            .find(|finding| finding.kind == "requirement_violation")
            .expect("position bound");
        assert_eq!(finding.timestamp_ns, Some(9_000_000_000));
        assert_ne!(finding.timestamp_ns, Some(1_000_000_000));
        assert_ne!(finding.timestamp_ns, Some(7_000_000_000));
    }

    #[test]
    fn an_equal_position_exceedance_keeps_the_earlier_time() {
        let mut cfg = config();
        cfg.topics.joint_state = vec!["/joint_states".into()];
        cfg.joints[0].position_max = Some(0.1);
        let decoded = DecodedRecording {
            joints: vec![
                joint("/joint_states", 1_000, 1, 0.5, Vec::new()),
                joint("/joint_states", 2_000, 2, 0.5, Vec::new()),
            ],
            ..DecodedRecording::default()
        };
        let checks = run_checks(
            &cfg,
            &inspection(&[("/joint_states", "sensor_msgs/JointState", "decodable")]),
            &decoded,
            std::path::Path::new("tie"),
        );
        let motion = checks
            .iter()
            .find(|check| check.id == "actuator_motion")
            .expect("motion");
        let finding = motion
            .findings
            .iter()
            .find(|finding| finding.summary.contains("position envelope"))
            .expect("envelope");
        assert_eq!(finding.timestamp_ns, Some(1_000));
    }

    #[test]
    fn dataset_use_is_relative_and_does_not_invent_a_score() {
        let decoded = DecodedRecording {
            joints: vec![joint("/joint_states", 0, 1, 0.2, vec![0.0])],
            ..DecodedRecording::default()
        };
        let inspection = inspection(&[("/joint_states", "sensor_msgs/JointState", "decodable")]);
        let mut cfg = config();
        let plain = run_checks(&cfg, &inspection, &decoded, std::path::Path::new("plain"));
        assert!(plain.iter().all(|check| check.id != "dataset_use"));
        cfg.dataset_use.intended_use = "review_joint_position".into();
        cfg.dataset_use.required_topics = vec!["/joint_states".into()];
        cfg.dataset_use.required_evidence = vec!["joint_position".into()];
        let suitable = run_checks(&cfg, &inspection, &decoded, std::path::Path::new("use"));
        let check = suitable
            .iter()
            .find(|item| item.id == "dataset_use")
            .expect("dataset use");
        assert_eq!(check.applicability, "applicable");
        assert_eq!(check.observations[0].value["verdict"], "suitable");
        assert!(check.findings.is_empty());
        cfg.dataset_use.required_topics = vec!["/missing".into()];
        let incompatible = run_checks(&cfg, &inspection, &decoded, std::path::Path::new("missing"));
        let rejected = incompatible
            .iter()
            .find(|item| item.id == "dataset_use")
            .expect("rejected use");
        assert_eq!(rejected.observations[0].value["verdict"], "incompatible");
        assert!(rejected
            .findings
            .iter()
            .any(|finding| finding.kind == "requirement_violation"));
        cfg.dataset_use.required_topics = vec!["/joint_states".into()];
        cfg.dataset_use.required_evidence = vec![
            "joint_position".into(),
            "joint_velocity".into(),
            "camera_capture_timestamp".into(),
        ];
        let mut zero_velocity = joint("/joint_states", 0, 1, 0.2, vec![0.0]);
        zero_velocity.velocity = vec![0.0];
        let decoded = DecodedRecording {
            joints: vec![zero_velocity],
            ..DecodedRecording::default()
        };
        let investigated = run_checks(&cfg, &inspection, &decoded, std::path::Path::new("camera"));
        let open = investigated
            .iter()
            .find(|item| item.id == "dataset_use")
            .expect("open use");
        assert_eq!(
            open.observations[0].value["verdict"],
            "insufficient_evidence"
        );
        assert_eq!(open.applicability, "inconclusive");
        assert!(open.findings.is_empty());
        let text = open.observations[0].value["reasons"].to_string();
        assert!(text.contains("not vision-action alignment"));
        assert!(text.contains("not classified as a sensor fault"));
        assert_eq!(super::super::exit_status(&investigated, true), 5);
        assert_eq!(super::super::exit_status(&investigated, false), 0);
    }

    #[test]
    fn a_file_backed_effort_limit_changes_only_the_named_actuator() {
        let dir = std::env::temp_dir().join("realityos-festo-limit-test");
        let _ = std::fs::create_dir_all(&dir);
        let evidence = dir.join("drive-torque.txt");
        std::fs::write(
            &evidence,
            "Max. drive torque 2 Nm\nPart number: 8022568\nAmbient temperature 0 C to 60 C\nDuty cycle 100%\n",
        )
        .expect("evidence");
        let file_hash = super::super::sha256_file(&evidence).expect("hash evidence");
        let mut claim = effort_claim("festo/8022568/drive", true, "local_engineering_use");
        claim.value = 2.0;
        claim.source_id = "festo-datasheet:8022568".into();
        claim.source_revision = "sheet-text-2026-11-28".into();
        claim.uncertainty_note =
            "datasheet states 2 Nm; no separate uncertainty interval is printed".into();
        claim.applicability_note =
            "ESBF-BS-32-400-10P drive torque at the stated ambient range; not a DualArx joint"
                .into();
        claim.original_evidence_sha256 = file_hash;
        claim.original_evidence_path = evidence.display().to_string();
        claim.evidence_sha256 =
            super::super::local_limit_import_sha256(&claim).expect("import hash");
        claim.applicable = false;
        let decoded = DecodedRecording {
            joints: vec![joint("/joint_states", 0, 1, 0.0, vec![3.0])],
            ..DecodedRecording::default()
        };
        let mut named = config();
        named.joints[0].identity = "festo/8022568/drive".into();
        named.joints[0].effort_semantics = "unavailable".into();
        named.joints[0].effort_claim = Some(claim.clone());
        let applied = motion(&named, &decoded);
        assert!(applied.findings.iter().any(|finding| {
            finding.kind == "requirement_violation"
                && finding.summary.contains("festo-datasheet:8022568")
                && finding.summary.contains("original-file-checked")
        }));
        let mut other = config();
        other.joints[0].effort_claim = Some(claim.clone());
        let withheld = motion(&other, &decoded);
        assert!(withheld.observations.iter().any(|item| {
            item.name == "effort_claim"
                && item.value.as_str().unwrap_or("").contains("does not match")
        }));
        claim.evidence_sha256 = "cd".repeat(32);
        named.joints[0].effort_claim = Some(claim);
        let untrusted = motion(&named, &decoded);
        assert!(untrusted.observations.iter().any(|item| {
            item.name == "effort_claim"
                && item
                    .value
                    .as_str()
                    .unwrap_or("")
                    .contains("were not trusted")
        }));
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn festo_drive_torque_import_hash_matches_the_datasheet_claim() {
        let mut claim = effort_claim("festo/8022568/drive", false, "local_engineering_use");
        claim.value = 2.0;
        claim.source_id =
            "https://ftp.festo.com/public/PNEUMATIC/SOFTWARE_SERVICE/DataSheet/EN_GB/8022568.pdf"
                .into();
        claim.source_revision = "datasheet-text-extracted-2026-11-28".into();
        claim.uncertainty_note =
            "The sheet prints Max. drive torque 2 Nm and does not print a separate uncertainty interval."
                .into();
        claim.applicability_note =
            "ESBF-BS-32-400-10P max drive torque at ambient 0 C to 60 C and duty cycle 100%. Not a limit for any other robot."
                .into();
        claim.original_evidence_sha256 =
            "623a39059e0e27a58dd0e8fb606516657ccc111cbbe6d6ecc91c6df263acf27b".into();
        claim.evidence_sha256 =
            super::super::local_limit_import_sha256(&claim).expect("import hash");
        assert_eq!(
            claim.evidence_sha256,
            "8464238a84543bb35a67922b24a5c7a8d7d1927bf31e8dc60a4d3371f20b5307"
        );
    }

    #[test]
    fn cross_stream_coverage_is_the_clock_intersection_and_not_a_sensor_result() {
        let cfg = config();
        let inspection = inspection(&[
            ("/joint_states", "sensor_msgs/JointState", "decodable"),
            ("/joint_cmd", "sensor_msgs/JointState", "decodable"),
        ]);
        let overlapping = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 30_000_000, 2, 0.1, vec![]),
                joint("/joint_cmd", 10_000_000, 1, 0.0, vec![]),
                joint("/joint_cmd", 20_000_000, 2, 0.1, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let report = integrity(&cfg, &inspection, &overlapping);
        let coverage = report
            .observations
            .iter()
            .find(|item| item.name == "cross_stream_coverage")
            .expect("coverage");
        assert_eq!(coverage.value["overlap_ns"], 10_000_000);
        assert_eq!(coverage.value["overlap_empty"], false);
        assert!(report.findings.is_empty());
        let mut with_singleton = overlapping.clone();
        with_singleton
            .joints
            .push(joint("/robot_info", 0, 1, 0.0, vec![]));
        let kept = integrity(&cfg, &inspection, &with_singleton);
        let still = kept
            .observations
            .iter()
            .find(|item| item.name == "cross_stream_coverage")
            .expect("coverage with a one-sample topic");
        assert_eq!(still.value["overlap_ns"], 10_000_000);
        assert_eq!(still.value["single_sample_topics_excluded"], true);
        let separated = DecodedRecording {
            joints: vec![
                joint("/joint_states", 0, 1, 0.0, vec![]),
                joint("/joint_states", 5_000_000, 2, 0.1, vec![]),
                joint("/joint_cmd", 10_000_000, 1, 0.0, vec![]),
                joint("/joint_cmd", 20_000_000, 2, 0.1, vec![]),
            ],
            ..DecodedRecording::default()
        };
        let apart = integrity(&cfg, &inspection, &separated);
        let empty = apart
            .observations
            .iter()
            .find(|item| item.name == "cross_stream_coverage")
            .expect("empty coverage");
        assert_eq!(empty.value["overlap_empty"], true);
        assert!(empty.value["overlap_ns"].is_null());
        assert!(apart.findings.is_empty());
    }
}
