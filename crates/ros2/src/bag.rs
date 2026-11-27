//! ROS 2 MCAP recording of one post-close grasp sample.
//!
//! Profile `ros2`, message encoding `cdr`, schema encoding `ros2msg`.
//! Hardware writes stay off. Reading a bag does not authorize a command.

use std::collections::BTreeMap;
use std::fmt;
use std::io::{Cursor, Write};

use mcap::records::MessageHeader;
use mcap::{read, Attachment, Compression, MessageStream, WriteOptions, Writer};

use crate::cdr::{
    decode_float64, decode_wrench_stamped, encode_float64, encode_wrench_stamped, WrenchStamped,
};

const PROFILE: &str = "ros2";
const LIBRARY: &str = "realityos-ros2-shadow-hold/v1";
const PROVENANCE_NAME: &str = "provenance.json";
const QOS: &str = "\
- history: keep_last
  depth: 10
  reliability: reliable
  durability: volatile
  deadline:
    sec: 0
    nsec: 0
  lifespan:
    sec: 0
    nsec: 0
  liveliness: automatic
  liveliness_lease_duration:
    sec: 0
    nsec: 0
  avoid_ros_namespace_conventions: false
";

const FLOAT64_SCHEMA: &str = "float64 data\n";
const WRENCH_SCHEMA: &str = "\
std_msgs/Header header
geometry_msgs/Wrench wrench
================================================================================
MSG: std_msgs/msg/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/msg/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/msg/Wrench
geometry_msgs/Vector3 force
geometry_msgs/Vector3 torque
================================================================================
MSG: geometry_msgs/msg/Vector3
float64 x
float64 y
float64 z
";

#[derive(Debug)]
pub enum BagError {
    Cdr(&'static str),
    Mcap(String),
    Contract(String),
}

impl fmt::Display for BagError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Cdr(msg) => write!(f, "cdr: {msg}"),
            Self::Mcap(msg) => write!(f, "mcap: {msg}"),
            Self::Contract(msg) => write!(f, "bag contract: {msg}"),
        }
    }
}

impl std::error::Error for BagError {}

impl From<crate::cdr::CdrError> for BagError {
    fn from(value: crate::cdr::CdrError) -> Self {
        Self::Cdr(value.0)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ContactSample {
    pub force_n: [f64; 3],
    pub torque_nm: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct FingerSample {
    pub finger: String,
    pub normal_force_n: f64,
    pub actuator_effort_n: Vec<f64>,
    pub contacts: Vec<ContactSample>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GraspRecording {
    pub fingers: Vec<FingerSample>,
    pub provenance_json: Vec<u8>,
    pub ignored_topics: Vec<String>,
}

pub fn write_grasp_recording(recording: &GraspRecording) -> Result<Vec<u8>, BagError> {
    if recording.fingers.is_empty() {
        return Err(BagError::Contract("recording has no fingers".into()));
    }
    if serde_json_object(&recording.provenance_json).is_err() {
        return Err(BagError::Contract(
            "provenance attachment must be a JSON object".into(),
        ));
    }
    let options = WriteOptions::new()
        .profile(PROFILE)
        .library(LIBRARY)
        .compression(None::<Compression>)
        .use_chunks(false);
    let mut writer = Writer::with_options(Cursor::new(Vec::<u8>::new()), options)
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    let float_schema = writer
        .add_schema("std_msgs/msg/Float64", "ros2msg", FLOAT64_SCHEMA.as_bytes())
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    let wrench_schema = writer
        .add_schema(
            "geometry_msgs/msg/WrenchStamped",
            "ros2msg",
            WRENCH_SCHEMA.as_bytes(),
        )
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    let qos = channel_metadata();
    let mut sequence = 1u32;
    let mut log_time = 1_000_000_000u64;
    for finger in &recording.fingers {
        validate_finger(&finger.finger)?;
        if !finger.normal_force_n.is_finite() {
            return Err(BagError::Contract(format!(
                "{} normal force is non-finite",
                finger.finger
            )));
        }
        let normal_topic = topic(&finger.finger, "normal_force");
        let normal_id = writer
            .add_channel(float_schema, &normal_topic, "cdr", &qos)
            .map_err(|err| BagError::Mcap(err.to_string()))?;
        write_msg(
            &mut writer,
            normal_id,
            &mut sequence,
            &mut log_time,
            &encode_float64(finger.normal_force_n)?,
        )?;
        if finger.actuator_effort_n.is_empty() {
            return Err(BagError::Contract(format!(
                "{} has no actuator effort",
                finger.finger
            )));
        }
        let effort_topic = topic(&finger.finger, "actuator_effort");
        let effort_id = writer
            .add_channel(float_schema, &effort_topic, "cdr", &qos)
            .map_err(|err| BagError::Mcap(err.to_string()))?;
        for effort in &finger.actuator_effort_n {
            if !effort.is_finite() {
                return Err(BagError::Contract(format!(
                    "{} actuator effort is non-finite",
                    finger.finger
                )));
            }
            write_msg(
                &mut writer,
                effort_id,
                &mut sequence,
                &mut log_time,
                &encode_float64(*effort)?,
            )?;
        }
        if finger.contacts.is_empty() {
            return Err(BagError::Contract(format!(
                "{} has no contact wrench",
                finger.finger
            )));
        }
        let wrench_topic = topic(&finger.finger, "contact_wrench");
        let wrench_id = writer
            .add_channel(wrench_schema, &wrench_topic, "cdr", &qos)
            .map_err(|err| BagError::Mcap(err.to_string()))?;
        for contact in &finger.contacts {
            let (sec, nanosec) = stamp(log_time);
            let encoded = encode_wrench_stamped(&WrenchStamped {
                sec,
                nanosec,
                frame_id: finger.finger.clone(),
                force_n: contact.force_n,
                torque_nm: contact.torque_nm,
            })?;
            write_msg(
                &mut writer,
                wrench_id,
                &mut sequence,
                &mut log_time,
                &encoded,
            )?;
        }
    }
    writer
        .attach(&Attachment {
            log_time: 0,
            create_time: 0,
            name: PROVENANCE_NAME.into(),
            media_type: "application/json".into(),
            data: recording.provenance_json.clone().into(),
        })
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    writer
        .finish()
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    let cursor = writer.into_inner();
    Ok(cursor.into_inner())
}

pub fn read_grasp_recording(bytes: &[u8]) -> Result<GraspRecording, BagError> {
    let summary = read::Summary::read(bytes)
        .map_err(|err| BagError::Mcap(err.to_string()))?
        .ok_or_else(|| BagError::Contract("mcap summary is missing".into()))?;
    let mut provenance = None;
    for index in &summary.attachment_indexes {
        let attachment =
            read::attachment(bytes, index).map_err(|err| BagError::Mcap(err.to_string()))?;
        if attachment.name != PROVENANCE_NAME {
            continue;
        }
        if provenance.is_some() {
            return Err(BagError::Contract("duplicate provenance attachment".into()));
        }
        provenance = Some(attachment.data.into_owned());
    }
    let provenance_json = provenance
        .ok_or_else(|| BagError::Contract("provenance.json attachment is missing".into()))?;
    serde_json_object(&provenance_json)?;

    let mut fingers: Vec<PartialFinger> = Vec::new();
    let mut ignored = BTreeMap::<String, ()>::new();
    for message in MessageStream::new(bytes).map_err(|err| BagError::Mcap(err.to_string()))? {
        let message = message.map_err(|err| BagError::Mcap(err.to_string()))?;
        let topic = message.channel.topic.clone();
        let Some((finger, kind)) = split_topic(&topic) else {
            ignored.insert(topic, ());
            continue;
        };
        let schema = message
            .channel
            .schema
            .as_ref()
            .ok_or_else(|| BagError::Contract(format!("{topic} has no schema")))?;
        if message.channel.message_encoding != "cdr" {
            return Err(BagError::Contract(format!("{topic} is not cdr")));
        }
        if fingers.iter().all(|item| item.finger != finger) {
            fingers.push(PartialFinger {
                finger: finger.clone(),
                normal_force_n: None,
                actuator_effort_n: Vec::new(),
                contacts: Vec::new(),
            });
        }
        let slot = fingers
            .iter_mut()
            .find(|item| item.finger == finger)
            .expect("finger inserted");
        match kind {
            "normal_force" => {
                expect_schema(
                    schema.name.as_str(),
                    schema.encoding.as_str(),
                    "std_msgs/msg/Float64",
                )?;
                if slot.normal_force_n.is_some() {
                    return Err(BagError::Contract(format!(
                        "{finger} has more than one normal force"
                    )));
                }
                slot.normal_force_n = Some(decode_float64(&message.data)?);
            }
            "actuator_effort" => {
                expect_schema(
                    schema.name.as_str(),
                    schema.encoding.as_str(),
                    "std_msgs/msg/Float64",
                )?;
                slot.actuator_effort_n.push(decode_float64(&message.data)?);
            }
            "contact_wrench" => {
                expect_schema(
                    schema.name.as_str(),
                    schema.encoding.as_str(),
                    "geometry_msgs/msg/WrenchStamped",
                )?;
                let wrench = decode_wrench_stamped(&message.data)?;
                if wrench.frame_id != finger {
                    return Err(BagError::Contract(format!(
                        "{topic} frame_id {} does not match the finger",
                        wrench.frame_id
                    )));
                }
                slot.contacts.push(ContactSample {
                    force_n: wrench.force_n,
                    torque_nm: wrench.torque_nm,
                });
            }
            other => {
                return Err(BagError::Contract(format!("unknown suffix {other}")));
            }
        }
    }
    if fingers.is_empty() {
        return Err(BagError::Contract(
            "no /grasp/post_close/<finger>/(normal_force|actuator_effort|contact_wrench) topics"
                .into(),
        ));
    }
    let mut samples = Vec::with_capacity(fingers.len());
    for finger in fingers {
        let normal = finger.normal_force_n.ok_or_else(|| {
            BagError::Contract(format!("{} is missing normal_force", finger.finger))
        })?;
        if finger.actuator_effort_n.is_empty() {
            return Err(BagError::Contract(format!(
                "{} is missing actuator_effort",
                finger.finger
            )));
        }
        if finger.contacts.is_empty() {
            return Err(BagError::Contract(format!(
                "{} is missing contact_wrench",
                finger.finger
            )));
        }
        samples.push(FingerSample {
            finger: finger.finger,
            normal_force_n: normal,
            actuator_effort_n: finger.actuator_effort_n,
            contacts: finger.contacts,
        });
    }
    Ok(GraspRecording {
        fingers: samples,
        provenance_json,
        ignored_topics: ignored.into_keys().collect(),
    })
}

struct PartialFinger {
    finger: String,
    normal_force_n: Option<f64>,
    actuator_effort_n: Vec<f64>,
    contacts: Vec<ContactSample>,
}

fn channel_metadata() -> BTreeMap<String, String> {
    let mut metadata = BTreeMap::new();
    metadata.insert("offered_qos_profiles".into(), QOS.into());
    metadata
}

fn validate_finger(finger: &str) -> Result<(), BagError> {
    if finger.is_empty()
        || !finger
            .chars()
            .all(|ch| ch.is_ascii_alphanumeric() || ch == '_')
    {
        return Err(BagError::Contract(format!(
            "finger name {finger:?} is not a single ROS topic token"
        )));
    }
    Ok(())
}

fn topic(finger: &str, suffix: &str) -> String {
    format!("/grasp/post_close/{finger}/{suffix}")
}

fn split_topic(topic: &str) -> Option<(String, &str)> {
    let rest = topic.strip_prefix("/grasp/post_close/")?;
    let (finger, suffix) = rest.split_once('/')?;
    if suffix.contains('/') {
        return None;
    }
    validate_finger(finger).ok()?;
    if !matches!(
        suffix,
        "normal_force" | "actuator_effort" | "contact_wrench"
    ) {
        return None;
    }
    Some((finger.to_string(), suffix))
}

fn expect_schema(name: &str, encoding: &str, expected: &str) -> Result<(), BagError> {
    if name != expected || encoding != "ros2msg" {
        return Err(BagError::Contract(format!(
            "expected {expected} ros2msg, found {name} {encoding}"
        )));
    }
    Ok(())
}

fn stamp(log_time_ns: u64) -> (i32, u32) {
    let sec = i32::try_from(log_time_ns / 1_000_000_000).unwrap_or(i32::MAX);
    let nanosec = (log_time_ns % 1_000_000_000) as u32;
    (sec, nanosec)
}

fn write_msg<W: Write + std::io::Seek>(
    writer: &mut Writer<W>,
    channel_id: u16,
    sequence: &mut u32,
    log_time: &mut u64,
    data: &[u8],
) -> Result<(), BagError> {
    writer
        .write_to_known_channel(
            &MessageHeader {
                channel_id,
                sequence: *sequence,
                log_time: *log_time,
                publish_time: *log_time,
            },
            data,
        )
        .map_err(|err| BagError::Mcap(err.to_string()))?;
    *sequence = sequence.saturating_add(1);
    *log_time = log_time.saturating_add(1_000_000);
    Ok(())
}

fn serde_json_object(bytes: &[u8]) -> Result<(), BagError> {
    let value: serde_json::Value = serde_json::from_slice(bytes)
        .map_err(|err| BagError::Contract(format!("provenance is not json: {err}")))?;
    if !value.is_object() {
        return Err(BagError::Contract(
            "provenance attachment must be a JSON object".into(),
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ros2_mcap_roundtrip_preserves_post_close_sample() {
        let recording = GraspRecording {
            fingers: vec![
                FingerSample {
                    finger: "finger_l".into(),
                    normal_force_n: 1.25,
                    actuator_effort_n: vec![0.1, -1.95],
                    contacts: vec![ContactSample {
                        force_n: [0.0, 1.0, -0.0004],
                        torque_nm: [0.01, 0.02, 0.0],
                    }],
                },
                FingerSample {
                    finger: "finger_r".into(),
                    normal_force_n: 1.5,
                    actuator_effort_n: vec![0.2],
                    contacts: vec![ContactSample {
                        force_n: [0.2, -0.3, 0.4],
                        torque_nm: [0.0, 0.0, 0.001],
                    }],
                },
            ],
            provenance_json: br#"{"recording_class":"synthetic_fixture","trial_id":"synthetic"}"#
                .to_vec(),
            ignored_topics: Vec::new(),
        };
        let bytes = write_grasp_recording(&recording).expect("write");
        assert!(bytes.windows(4).any(|window| window == b"MCAP"));
        let read_back = read_grasp_recording(&bytes).expect("read");
        assert_eq!(read_back.fingers, recording.fingers);
        assert_eq!(read_back.provenance_json, recording.provenance_json);
    }
}
