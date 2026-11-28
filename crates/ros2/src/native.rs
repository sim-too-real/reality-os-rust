//! Indexed ROS 2 MCAP reader.
//!
//! Chunks that the summary says do not contain a requested decodable topic are
//! not read. Camera, point-cloud, and laser schemas are not decoded and their
//! payloads are not retained. A chunk that mixes a requested topic with a
//! camera stream is still decompressed, then the camera payload is dropped.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::{Cursor, Read, Seek, SeekFrom};
use std::path::Path;

use serde::{Deserialize, Serialize};

use mcap::read::parse_record;
use mcap::records::{self, op, MessageHeader, Record};
use mcap::sans_io::indexed_reader::{IndexedReadEvent, IndexedReader, IndexedReaderOptions};
use mcap::sans_io::linear_reader::{LinearReadEvent, LinearReader, LinearReaderOptions};
use mcap::sans_io::summary_reader::{SummaryReadEvent, SummaryReader, SummaryReaderOptions};
use mcap::{Compression, Summary, WriteOptions, Writer};

use crate::cdr::{decode_wrench_stamped, CdrError};
use crate::cdr_msgs::{
    decode_joint_state, decode_joint_trajectory, decode_leading_header, decode_pose_array,
    decode_ros_string, decode_tf_message, decode_transform_stamped, decode_twist,
    decode_twist_stamped, stamp_to_ns,
};

pub const MAX_RECORD_BYTES: usize = 64 * 1024 * 1024;

#[derive(Debug)]
pub enum NativeError {
    Io(std::io::Error),
    Mcap(String),
    Contract(String),
}

impl std::fmt::Display for NativeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(err) => write!(f, "io: {err}"),
            Self::Mcap(err) => write!(f, "mcap: {err}"),
            Self::Contract(err) => write!(f, "{err}"),
        }
    }
}

impl std::error::Error for NativeError {}

impl From<std::io::Error> for NativeError {
    fn from(value: std::io::Error) -> Self {
        Self::Io(value)
    }
}

impl From<mcap::McapError> for NativeError {
    fn from(value: mcap::McapError) -> Self {
        Self::Mcap(value.to_string())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChannelSupport {
    pub status: String,
    pub kind: Option<String>,
    pub unsupported_fields: Vec<String>,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChannelInspection {
    pub id: u16,
    pub topic: String,
    pub schema_name: String,
    pub schema_encoding: String,
    pub message_encoding: String,
    pub message_count: Option<u64>,
    pub schema_text_bytes: usize,
    pub support: ChannelSupport,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Inspection {
    pub profile: String,
    pub library: String,
    pub summary_present: bool,
    pub start_time_ns: Option<u64>,
    pub end_time_ns: Option<u64>,
    pub duration_ns: Option<u64>,
    pub message_count: Option<u64>,
    pub chunk_count: usize,
    pub compression: Vec<String>,
    pub max_uncompressed_chunk_bytes: u64,
    pub max_compressed_chunk_bytes: u64,
    pub channels: Vec<ChannelInspection>,
    pub notes: Vec<String>,
    /// Header stamp minus recorder log time. The header is not a verified capture clock.
    #[serde(default)]
    pub header_clocks: Vec<HeaderClockSummary>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HeaderClockSummary {
    pub topic: String,
    pub schema_name: String,
    pub header_reads: u64,
    pub header_unreadable: u64,
    pub frame_id: String,
    pub min_header_minus_log_ns: Option<i64>,
    pub median_header_minus_log_ns: Option<i64>,
    pub max_header_minus_log_ns: Option<i64>,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SampleTime {
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub header_ns: Option<i64>,
    pub frame_id: String,
    pub sequence: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointSample {
    pub topic: String,
    pub time: SampleTime,
    pub name: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WrenchSample {
    pub topic: String,
    pub time: SampleTime,
    pub force: [f64; 3],
    pub torque: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TwistSample {
    pub topic: String,
    pub time: SampleTime,
    pub linear: [f64; 3],
    pub angular: [f64; 3],
    pub stamped: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrajectoryPoint {
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub accelerations: Vec<f64>,
    pub effort: Vec<f64>,
    pub time_from_start_ns: Option<i64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrajectorySample {
    pub topic: String,
    pub time: SampleTime,
    pub joint_names: Vec<String>,
    pub points: Vec<TrajectoryPoint>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransformSample {
    pub topic: String,
    pub time: SampleTime,
    pub child_frame_id: String,
    pub translation: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct PoseValue {
    pub position: [f64; 3],
    pub orientation_xyzw: [f64; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct PoseSample {
    pub topic: String,
    pub time: SampleTime,
    pub poses: Vec<PoseValue>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StringSample {
    pub topic: String,
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub sequence: u32,
    pub data: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DecodeIssue {
    pub topic: String,
    pub log_time_ns: u64,
    pub sequence: u32,
    pub reason: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DecodedRecording {
    pub joints: Vec<JointSample>,
    pub wrenches: Vec<WrenchSample>,
    pub twists: Vec<TwistSample>,
    pub trajectories: Vec<TrajectorySample>,
    pub transforms: Vec<TransformSample>,
    pub strings: Vec<StringSample>,
    pub poses: Vec<PoseSample>,
    pub decode_issues: Vec<DecodeIssue>,
    pub decode_issue_count: u64,
}

impl Default for DecodedRecording {
    fn default() -> Self {
        Self {
            joints: Vec::new(),
            wrenches: Vec::new(),
            twists: Vec::new(),
            trajectories: Vec::new(),
            transforms: Vec::new(),
            strings: Vec::new(),
            poses: Vec::new(),
            decode_issues: Vec::new(),
            decode_issue_count: 0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadStats {
    pub bytes_read: u64,
    pub max_chunk_request_bytes: usize,
    pub chunks_read: u64,
    pub chunks_skipped: u64,
    pub chunk_filter_used: bool,
    pub messages_decoded: u64,
    pub messages_dropped_unselected: u64,
    pub bulk_messages_not_retained: u64,
    pub max_read_chunk_uncompressed_bytes: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RecordingRead {
    pub inspection: Inspection,
    pub decoded: DecodedRecording,
    pub stats: ReadStats,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MsgKind {
    JointState,
    WrenchStamped,
    Twist,
    TwistStamped,
    JointTrajectory,
    TransformStamped,
    TfMessage,
    RosString,
    PoseArray,
}

impl MsgKind {
    fn as_str(self) -> &'static str {
        match self {
            Self::JointState => "sensor_msgs/JointState",
            Self::WrenchStamped => "geometry_msgs/WrenchStamped",
            Self::Twist => "geometry_msgs/Twist",
            Self::TwistStamped => "geometry_msgs/TwistStamped",
            Self::JointTrajectory => "trajectory_msgs/JointTrajectory",
            Self::TransformStamped => "geometry_msgs/TransformStamped",
            Self::TfMessage => "tf2_msgs/TFMessage",
            Self::RosString => "std_msgs/String",
            Self::PoseArray => "geometry_msgs/PoseArray",
        }
    }

    fn fields(self) -> &'static [&'static str] {
        match self {
            Self::JointState => &[
                "header header",
                "string[] name",
                "float64[] position",
                "float64[] velocity",
                "float64[] effort",
            ],
            Self::WrenchStamped => &["header header", "wrench wrench"],
            Self::Twist => &["vector3 linear", "vector3 angular"],
            Self::TwistStamped => &["header header", "twist twist"],
            Self::JointTrajectory => &[
                "header header",
                "string[] joint_names",
                "joint_trajectory_point[] points",
            ],
            Self::TransformStamped => &[
                "header header",
                "string child_frame_id",
                "transform transform",
            ],
            Self::TfMessage => &["transform_stamped[] transforms"],
            Self::RosString => &["string data"],
            Self::PoseArray => &["header header", "pose[] poses"],
        }
    }
}

fn kind_from_name(name: &str) -> Option<MsgKind> {
    match name {
        "sensor_msgs/msg/JointState" | "sensor_msgs/JointState" => Some(MsgKind::JointState),
        "geometry_msgs/msg/WrenchStamped" | "geometry_msgs/WrenchStamped" => {
            Some(MsgKind::WrenchStamped)
        }
        "geometry_msgs/msg/Twist" | "geometry_msgs/Twist" => Some(MsgKind::Twist),
        "geometry_msgs/msg/TwistStamped" | "geometry_msgs/TwistStamped" => {
            Some(MsgKind::TwistStamped)
        }
        "trajectory_msgs/msg/JointTrajectory" | "trajectory_msgs/JointTrajectory" => {
            Some(MsgKind::JointTrajectory)
        }
        "geometry_msgs/msg/TransformStamped" | "geometry_msgs/TransformStamped" => {
            Some(MsgKind::TransformStamped)
        }
        "tf2_msgs/msg/TFMessage" | "tf2_msgs/TFMessage" => Some(MsgKind::TfMessage),
        "std_msgs/msg/String" | "std_msgs/String" => Some(MsgKind::RosString),
        "geometry_msgs/msg/PoseArray" | "geometry_msgs/PoseArray" => Some(MsgKind::PoseArray),
        _ => None,
    }
}

fn is_bulk_schema(name: &str) -> bool {
    matches!(
        name,
        "sensor_msgs/msg/Image"
            | "sensor_msgs/Image"
            | "sensor_msgs/msg/CompressedImage"
            | "sensor_msgs/CompressedImage"
            | "sensor_msgs/msg/PointCloud2"
            | "sensor_msgs/PointCloud2"
            | "sensor_msgs/msg/LaserScan"
            | "sensor_msgs/LaserScan"
            | "sensor_msgs/msg/CameraInfo"
            | "sensor_msgs/CameraInfo"
    )
}

pub fn classify_channel(
    schema_name: &str,
    schema_encoding: &str,
    schema_text: &str,
    message_encoding: &str,
) -> ChannelSupport {
    if is_bulk_schema(schema_name) {
        return ChannelSupport {
            status: "bulk_skipped".into(),
            kind: None,
            unsupported_fields: Vec::new(),
            notes: vec![
                "payload is not decoded and is not retained; the schema is an image, cloud, scan, or camera info"
                    .into(),
            ],
        };
    }
    let Some(kind) = kind_from_name(schema_name) else {
        return ChannelSupport {
            status: "unsupported".into(),
            kind: None,
            unsupported_fields: Vec::new(),
            notes: vec![format!("schema {schema_name} is not a decoded message")],
        };
    };
    if !message_encoding.is_empty() && message_encoding != "cdr" {
        return ChannelSupport {
            status: "unsupported".into(),
            kind: Some(kind.as_str().into()),
            unsupported_fields: Vec::new(),
            notes: vec![format!("message encoding {message_encoding} is not cdr")],
        };
    }
    if !schema_encoding.is_empty() && schema_encoding != "ros2msg" {
        return ChannelSupport {
            status: "unsupported".into(),
            kind: Some(kind.as_str().into()),
            unsupported_fields: Vec::new(),
            notes: vec![format!("schema encoding {schema_encoding} is not ros2msg")],
        };
    }
    if schema_text.trim().is_empty() {
        return ChannelSupport {
            status: "decodable_schema_text_absent".into(),
            kind: Some(kind.as_str().into()),
            unsupported_fields: Vec::new(),
            notes: vec![
                "schema text is absent, so field compatibility was not confirmed from the bag"
                    .into(),
            ],
        };
    }
    let actual = top_fields(schema_text);
    let expected = kind.fields();
    if actual
        .iter()
        .map(String::as_str)
        .eq(expected.iter().copied())
    {
        return ChannelSupport {
            status: "decodable".into(),
            kind: Some(kind.as_str().into()),
            unsupported_fields: Vec::new(),
            notes: Vec::new(),
        };
    }
    let mut unsupported = Vec::new();
    for field in &actual {
        if !expected.contains(&field.as_str()) {
            unsupported.push(field.clone());
        }
    }
    for field in expected {
        if !actual.iter().any(|item| item == field) {
            unsupported.push(format!("missing {field}"));
        }
    }
    if unsupported.is_empty() {
        unsupported.push("field order does not match the implemented message".into());
    }
    ChannelSupport {
        status: "unsupported".into(),
        kind: Some(kind.as_str().into()),
        unsupported_fields: unsupported,
        notes: vec![
            "schema fields are not the implemented message; the payload was not decoded".into(),
        ],
    }
}

fn top_fields(text: &str) -> Vec<String> {
    let mut fields = Vec::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with('=') {
            break;
        }
        let mut parts = line.split_whitespace();
        let Some(ty) = parts.next() else {
            continue;
        };
        let Some(name) = parts.next() else {
            fields.push(norm_type(ty));
            continue;
        };
        if parts.next().is_some() {
            fields.push(format!("unsupported-token {line}"));
            continue;
        }
        fields.push(format!("{} {name}", norm_type(ty)));
    }
    fields
}

fn norm_type(ty: &str) -> String {
    let (base, suffix) = if let Some(base) = ty.strip_suffix("[]") {
        (base, "[]")
    } else if let Some(inner) = ty
        .strip_prefix("sequence<")
        .and_then(|s| s.strip_suffix('>'))
    {
        (inner, "[]")
    } else {
        (ty, "")
    };
    let base = match base {
        "std_msgs/Header" | "std_msgs/msg/Header" => "header",
        "builtin_interfaces/Duration" | "builtin_interfaces/msg/Duration" => "duration",
        "builtin_interfaces/Time" | "builtin_interfaces/msg/Time" => "time",
        "geometry_msgs/Vector3" | "geometry_msgs/msg/Vector3" => "vector3",
        "geometry_msgs/Wrench" | "geometry_msgs/msg/Wrench" => "wrench",
        "geometry_msgs/Twist" | "geometry_msgs/msg/Twist" => "twist",
        "geometry_msgs/Quaternion" | "geometry_msgs/msg/Quaternion" => "quaternion",
        "Pose" | "geometry_msgs/Pose" | "geometry_msgs/msg/Pose" => "pose",
        "geometry_msgs/Transform" | "geometry_msgs/msg/Transform" => "transform",
        "geometry_msgs/TransformStamped" | "geometry_msgs/msg/TransformStamped" => {
            "transform_stamped"
        }
        "trajectory_msgs/JointTrajectoryPoint" | "trajectory_msgs/msg/JointTrajectoryPoint" => {
            "joint_trajectory_point"
        }
        other => other,
    };
    format!("{base}{suffix}")
}

#[derive(Clone)]
struct CatalogChannel {
    id: u16,
    topic: String,
    message_encoding: String,
    schema_name: String,
    schema_encoding: String,
    schema_text_bytes: usize,
    support: ChannelSupport,
    message_count: Option<u64>,
}

fn decodable(support: &ChannelSupport) -> bool {
    support.status == "decodable" || support.status == "decodable_schema_text_absent"
}

fn header_clock_schema(name: &str) -> bool {
    matches!(
        name,
        "sensor_msgs/msg/CompressedImage"
            | "sensor_msgs/CompressedImage"
            | "sensor_msgs/msg/Imu"
            | "sensor_msgs/Imu"
            | "sensor_msgs/msg/MagneticField"
            | "sensor_msgs/MagneticField"
    )
}

pub fn read_path(path: &Path, topics: &BTreeSet<String>) -> Result<RecordingRead, NativeError> {
    let mut file = File::open(path)?;
    let len = file.metadata()?.len();
    read_reader(&mut file, len, topics)
}

pub fn read_bytes(bytes: &[u8], topics: &BTreeSet<String>) -> Result<RecordingRead, NativeError> {
    let mut cursor = Cursor::new(bytes);
    read_reader(&mut cursor, bytes.len() as u64, topics)
}

pub fn read_reader<R: Read + Seek>(
    reader: &mut R,
    file_len: u64,
    topics: &BTreeSet<String>,
) -> Result<RecordingRead, NativeError> {
    let (profile, library) = read_profile(reader)?;
    let summary = load_summary(reader, file_len)?;
    let mut notes = Vec::new();
    let (channels, stats_view) = match &summary {
        Some(summary) => catalog_from_summary(summary),
        None => {
            notes.push("mcap summary is absent; channel discovery uses a linear scan".into());
            (Vec::new(), StatsView::default())
        }
    };
    let mut inspection = inspection_from(
        profile,
        library,
        summary.is_some(),
        &stats_view,
        &channels,
        notes,
    );
    let selected: Vec<CatalogChannel> = channels
        .iter()
        .filter(|channel| {
            let header = header_clock_schema(&channel.schema_name);
            if topics.is_empty() {
                header
            } else {
                topics.contains(&channel.topic) && (decodable(&channel.support) || header)
            }
        })
        .cloned()
        .collect();
    let selected_ids: BTreeSet<u16> = selected.iter().map(|channel| channel.id).collect();
    let mut header_clocks: BTreeMap<u16, HeaderClockAcc> = BTreeMap::new();
    let mut decoded = DecodedRecording::default();
    let mut read_stats = ReadStats {
        bytes_read: 0,
        max_chunk_request_bytes: 0,
        chunks_read: 0,
        chunks_skipped: 0,
        chunk_filter_used: false,
        messages_decoded: 0,
        messages_dropped_unselected: 0,
        bulk_messages_not_retained: 0,
        max_read_chunk_uncompressed_bytes: 0,
    };
    if let Some(summary) = &summary {
        if summary.chunk_indexes.is_empty() {
            inspection
                .notes
                .push("no chunk index; messages are scanned linearly and unselected payloads are not retained".into());
            linear_scan(
                reader,
                &channels,
                &selected_ids,
                &mut decoded,
                &mut read_stats,
                &mut header_clocks,
            )?;
        } else if selected.is_empty() {
            read_stats.chunks_skipped = summary.chunk_indexes.len() as u64;
            read_stats.chunk_filter_used = summary
                .chunk_indexes
                .iter()
                .all(|chunk| !chunk.message_index_offsets.is_empty());
            inspection
                .notes
                .push("no requested decodable topic; chunk payloads were not read".into());
        } else {
            let indexed_chunks = summary
                .chunk_indexes
                .iter()
                .filter(|chunk| !chunk.message_index_offsets.is_empty())
                .count();
            read_stats.chunk_filter_used = indexed_chunks > 0;
            for chunk in &summary.chunk_indexes {
                let needed = chunk_needed(chunk, &selected_ids);
                if !needed {
                    read_stats.chunks_skipped += 1;
                    continue;
                }
                let compressed = usize::try_from(chunk.compressed_size).unwrap_or(usize::MAX);
                let uncompressed = usize::try_from(chunk.uncompressed_size).unwrap_or(usize::MAX);
                read_stats.max_read_chunk_uncompressed_bytes = read_stats
                    .max_read_chunk_uncompressed_bytes
                    .max(chunk.uncompressed_size);
                if compressed > MAX_RECORD_BYTES || uncompressed > MAX_RECORD_BYTES {
                    return Err(NativeError::Contract(format!(
                        "chunk at offset {} is {} compressed / {} uncompressed bytes, above the {} byte bound",
                        chunk.chunk_start_offset,
                        chunk.compressed_size,
                        chunk.uncompressed_size,
                        MAX_RECORD_BYTES
                    )));
                }
            }
            indexed_scan(
                reader,
                summary,
                &selected,
                &mut decoded,
                &mut read_stats,
                &mut header_clocks,
            )?;
        }
    } else {
        linear_scan(
            reader,
            &channels,
            &selected_ids,
            &mut decoded,
            &mut read_stats,
            &mut header_clocks,
        )?;
    }
    inspection.header_clocks = finish_header_clocks(&header_clocks);
    if !inspection.header_clocks.is_empty() {
        inspection.notes.push(
            "header stamps were read without decoding image or field payloads; a header stamp is not a verified camera capture timestamp"
                .into(),
        );
    }
    Ok(RecordingRead {
        inspection,
        decoded,
        stats: read_stats,
    })
}

#[derive(Default)]
struct StatsView {
    start: Option<u64>,
    end: Option<u64>,
    message_count: Option<u64>,
    compression: Vec<String>,
    max_uncompressed: u64,
    max_compressed: u64,
    chunk_count: usize,
}

fn catalog_from_summary(summary: &Summary) -> (Vec<CatalogChannel>, StatsView) {
    let counts = summary
        .stats
        .as_ref()
        .map(|stats| stats.channel_message_counts.clone())
        .unwrap_or_default();
    let mut channels = Vec::new();
    for channel in summary.channels.values() {
        let schema = channel.schema.as_ref();
        let schema_name = schema.map(|item| item.name.clone()).unwrap_or_default();
        let schema_encoding = schema.map(|item| item.encoding.clone()).unwrap_or_default();
        let schema_text = schema
            .map(|item| String::from_utf8_lossy(&item.data).into_owned())
            .unwrap_or_default();
        let support = classify_channel(
            &schema_name,
            &schema_encoding,
            &schema_text,
            &channel.message_encoding,
        );
        channels.push(CatalogChannel {
            id: channel.id,
            topic: channel.topic.clone(),
            message_encoding: channel.message_encoding.clone(),
            schema_name,
            schema_encoding,
            schema_text_bytes: schema_text.len(),
            support,
            message_count: counts.get(&channel.id).copied(),
        });
    }
    channels.sort_by(|left, right| left.topic.cmp(&right.topic).then(left.id.cmp(&right.id)));
    let mut compression = BTreeSet::new();
    let mut max_uncompressed = 0u64;
    let mut max_compressed = 0u64;
    for chunk in &summary.chunk_indexes {
        let name = if chunk.compression.is_empty() {
            "none".to_string()
        } else {
            chunk.compression.clone()
        };
        compression.insert(name);
        max_uncompressed = max_uncompressed.max(chunk.uncompressed_size);
        max_compressed = max_compressed.max(chunk.compressed_size);
    }
    let (start, end, message_count) = summary
        .stats
        .as_ref()
        .map(|stats| {
            (
                Some(stats.message_start_time),
                Some(stats.message_end_time),
                Some(stats.message_count),
            )
        })
        .unwrap_or((None, None, None));
    (
        channels,
        StatsView {
            start,
            end,
            message_count,
            compression: compression.into_iter().collect(),
            max_uncompressed,
            max_compressed,
            chunk_count: summary.chunk_indexes.len(),
        },
    )
}

fn inspection_from(
    profile: String,
    library: String,
    summary_present: bool,
    stats: &StatsView,
    channels: &[CatalogChannel],
    notes: Vec<String>,
) -> Inspection {
    let duration_ns = match (stats.start, stats.end) {
        (Some(start), Some(end)) if end >= start => Some(end - start),
        _ => None,
    };
    Inspection {
        profile,
        library,
        summary_present,
        start_time_ns: stats.start,
        end_time_ns: stats.end,
        duration_ns,
        message_count: stats.message_count,
        chunk_count: stats.chunk_count,
        compression: stats.compression.clone(),
        max_uncompressed_chunk_bytes: stats.max_uncompressed,
        max_compressed_chunk_bytes: stats.max_compressed,
        channels: channels
            .iter()
            .map(|channel| ChannelInspection {
                id: channel.id,
                topic: channel.topic.clone(),
                schema_name: channel.schema_name.clone(),
                schema_encoding: channel.schema_encoding.clone(),
                message_encoding: channel.message_encoding.clone(),
                message_count: channel.message_count,
                schema_text_bytes: channel.schema_text_bytes,
                support: channel.support.clone(),
            })
            .collect(),
        notes,
        header_clocks: Vec::new(),
    }
}

fn chunk_needed(chunk: &records::ChunkIndex, selected_ids: &BTreeSet<u16>) -> bool {
    if chunk.message_index_offsets.is_empty() {
        return true;
    }
    chunk
        .message_index_offsets
        .keys()
        .any(|id| selected_ids.contains(id))
}

fn load_summary<R: Read + Seek>(
    reader: &mut R,
    file_len: u64,
) -> Result<Option<Summary>, NativeError> {
    let mut summary_reader = SummaryReader::new_with_options(
        SummaryReaderOptions::default()
            .with_file_size(file_len)
            .with_record_length_limit(16 * 1024 * 1024),
    );
    while let Some(event) = summary_reader.next_event() {
        match event? {
            SummaryReadEvent::ReadRequest(need) => {
                let buf = summary_reader.insert(need);
                let n = reader.read(buf)?;
                summary_reader.notify_read(n);
            }
            SummaryReadEvent::SeekRequest(to) => {
                let pos = reader.seek(to)?;
                summary_reader.notify_seeked(pos);
            }
        }
    }
    Ok(summary_reader.finish())
}

fn read_profile<R: Read + Seek>(reader: &mut R) -> Result<(String, String), NativeError> {
    reader.seek(SeekFrom::Start(0))?;
    let mut prefix = [0u8; 17];
    reader.read_exact(&mut prefix)?;
    if &prefix[..8] != mcap::MAGIC {
        return Err(NativeError::Contract("mcap magic is missing".into()));
    }
    if prefix[8] != op::HEADER {
        return Err(NativeError::Contract(
            "first record is not the mcap header".into(),
        ));
    }
    let len = u64::from_le_bytes(prefix[9..17].try_into().expect("8 bytes")) as usize;
    if len > 1_048_576 {
        return Err(NativeError::Contract("header record exceeds bound".into()));
    }
    let mut body = vec![0u8; len];
    reader.read_exact(&mut body)?;
    match parse_record(op::HEADER, &body)? {
        Record::Header(header) => Ok((header.profile, header.library)),
        _ => Err(NativeError::Contract("header record did not parse".into())),
    }
}

fn indexed_scan<R: Read + Seek>(
    reader: &mut R,
    summary: &Summary,
    selected: &[CatalogChannel],
    decoded: &mut DecodedRecording,
    stats: &mut ReadStats,
    clocks: &mut BTreeMap<u16, HeaderClockAcc>,
) -> Result<(), NativeError> {
    let topics: BTreeSet<String> = selected
        .iter()
        .map(|channel| channel.topic.clone())
        .collect();
    let mut indexed = IndexedReader::new_with_options(
        summary,
        IndexedReaderOptions::new()
            .include_topics(topics)
            .with_record_length_limit(MAX_RECORD_BYTES),
    )?;
    let by_id: BTreeMap<u16, CatalogChannel> = selected
        .iter()
        .cloned()
        .map(|channel| (channel.id, channel))
        .collect();
    let mut buffer = Vec::new();
    let mut finished = false;
    for _ in 0..50_000_000 {
        let pending = match indexed.next_event() {
            None => {
                finished = true;
                break;
            }
            Some(Err(err)) => return Err(err.into()),
            Some(Ok(IndexedReadEvent::ReadChunkRequest { offset, length })) => {
                Pending::Chunk { offset, length }
            }
            Some(Ok(IndexedReadEvent::Message { header, data })) => Pending::Message {
                header,
                data: data.to_vec(),
            },
        };
        match pending {
            Pending::Chunk { offset, length } => {
                stats.bytes_read += length as u64;
                stats.max_chunk_request_bytes = stats.max_chunk_request_bytes.max(length);
                stats.chunks_read += 1;
                reader.seek(SeekFrom::Start(offset))?;
                buffer.resize(length, 0);
                reader.read_exact(&mut buffer)?;
                indexed.insert_chunk_record_data(offset, &buffer)?;
            }
            Pending::Message { header, data } => {
                let Some(channel) = by_id.get(&header.channel_id) else {
                    stats.messages_dropped_unselected += 1;
                    continue;
                };
                accept_payload(channel, &header, &data, decoded, stats, clocks);
            }
        }
    }
    if !finished {
        return Err(NativeError::Contract(
            "indexed scan stopped at 50000000 events before the reader finished".into(),
        ));
    }
    Ok(())
}

enum Pending {
    Chunk {
        offset: u64,
        length: usize,
    },
    Message {
        header: MessageHeader,
        data: Vec<u8>,
    },
}

fn linear_scan<R: Read + Seek>(
    reader: &mut R,
    known: &[CatalogChannel],
    selected_ids: &BTreeSet<u16>,
    decoded: &mut DecodedRecording,
    stats: &mut ReadStats,
    clocks: &mut BTreeMap<u16, HeaderClockAcc>,
) -> Result<(), NativeError> {
    reader.seek(SeekFrom::Start(0))?;
    let mut linear = LinearReader::new_with_options(
        LinearReaderOptions::default().with_record_length_limit(MAX_RECORD_BYTES),
    );
    let mut by_id: BTreeMap<u16, CatalogChannel> = known
        .iter()
        .cloned()
        .map(|channel| (channel.id, channel))
        .collect();
    let mut schemas: BTreeMap<u16, (String, String, String)> = BTreeMap::new();
    let mut finished = false;
    for _ in 0..50_000_000 {
        let event = match linear.next_event() {
            None => {
                finished = true;
                break;
            }
            Some(Err(err)) => return Err(err.into()),
            Some(Ok(event)) => event,
        };
        match event {
            LinearReadEvent::ReadRequest(need) => {
                let buf = linear.insert(need);
                let n = reader.read(buf)?;
                stats.bytes_read += n as u64;
                stats.max_chunk_request_bytes = stats.max_chunk_request_bytes.max(n);
                linear.notify_read(n);
            }
            LinearReadEvent::Record { data, opcode } => {
                if opcode == op::MESSAGE {
                    if data.len() < 22 {
                        return Err(NativeError::Contract(
                            "message record is shorter than its header".into(),
                        ));
                    }
                    let channel_id = u16::from_le_bytes([data[0], data[1]]);
                    if !selected_ids.is_empty() && !selected_ids.contains(&channel_id) {
                        if by_id
                            .get(&channel_id)
                            .is_some_and(|channel| channel.support.status == "bulk_skipped")
                        {
                            stats.bulk_messages_not_retained += 1;
                        } else {
                            stats.messages_dropped_unselected += 1;
                        }
                        continue;
                    }
                }
                let owned = data.to_vec();
                match parse_record(opcode, &owned)? {
                    Record::Schema { header, data } => {
                        schemas.insert(
                            header.id,
                            (
                                header.name,
                                header.encoding,
                                String::from_utf8_lossy(&data).into_owned(),
                            ),
                        );
                    }
                    Record::Channel(channel) => {
                        let (schema_name, schema_encoding, schema_text) =
                            schemas.get(&channel.schema_id).cloned().unwrap_or_default();
                        let support = classify_channel(
                            &schema_name,
                            &schema_encoding,
                            &schema_text,
                            &channel.message_encoding,
                        );
                        by_id.insert(
                            channel.id,
                            CatalogChannel {
                                id: channel.id,
                                topic: channel.topic,
                                message_encoding: channel.message_encoding,
                                schema_name,
                                schema_encoding,
                                schema_text_bytes: schema_text.len(),
                                support,
                                message_count: None,
                            },
                        );
                    }
                    Record::Message { header, data } => {
                        let Some(channel) = by_id.get(&header.channel_id) else {
                            stats.messages_dropped_unselected += 1;
                            continue;
                        };
                        if selected_ids.contains(&header.channel_id)
                            && (decodable(&channel.support)
                                || header_clock_schema(&channel.schema_name))
                        {
                            accept_payload(channel, &header, data.as_ref(), decoded, stats, clocks);
                            continue;
                        }
                        if channel.support.status == "bulk_skipped" {
                            stats.bulk_messages_not_retained += 1;
                        } else {
                            stats.messages_dropped_unselected += 1;
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    if !finished {
        return Err(NativeError::Contract(
            "linear scan stopped at 50000000 events before the reader finished".into(),
        ));
    }
    Ok(())
}

struct HeaderClockAcc {
    topic: String,
    schema_name: String,
    frame_id: String,
    mixed_frame: bool,
    offsets: Vec<i64>,
    unreadable: u64,
}

fn observe_header_clock(
    clocks: &mut BTreeMap<u16, HeaderClockAcc>,
    channel: &CatalogChannel,
    header: &MessageHeader,
    data: &[u8],
) {
    let entry = clocks
        .entry(header.channel_id)
        .or_insert_with(|| HeaderClockAcc {
            topic: channel.topic.clone(),
            schema_name: channel.schema_name.clone(),
            frame_id: String::new(),
            mixed_frame: false,
            offsets: Vec::new(),
            unreadable: 0,
        });
    let Ok(parsed) = decode_leading_header(data) else {
        entry.unreadable += 1;
        return;
    };
    if entry.frame_id.is_empty() {
        entry.frame_id.clone_from(&parsed.frame_id);
    } else if entry.frame_id != parsed.frame_id {
        entry.mixed_frame = true;
    }
    let Some(stamp) = stamp_to_ns(parsed.sec, parsed.nanosec) else {
        entry.unreadable += 1;
        return;
    };
    let Ok(log_time) = i64::try_from(header.log_time) else {
        entry.unreadable += 1;
        return;
    };
    let Some(offset) = stamp.checked_sub(log_time) else {
        entry.unreadable += 1;
        return;
    };
    entry.offsets.push(offset);
}

fn finish_header_clocks(clocks: &BTreeMap<u16, HeaderClockAcc>) -> Vec<HeaderClockSummary> {
    let mut summaries: Vec<HeaderClockSummary> = clocks
        .values()
        .map(|entry| {
            let mut offsets = entry.offsets.clone();
            offsets.sort_unstable();
            HeaderClockSummary {
                topic: entry.topic.clone(),
                schema_name: entry.schema_name.clone(),
                header_reads: entry.offsets.len() as u64,
                header_unreadable: entry.unreadable,
                frame_id: if entry.mixed_frame {
                    "mixed".into()
                } else {
                    entry.frame_id.clone()
                },
                min_header_minus_log_ns: offsets.first().copied(),
                median_header_minus_log_ns: offsets.get(offsets.len().saturating_sub(1) / 2).copied(),
                max_header_minus_log_ns: offsets.last().copied(),
                note: "header stamp minus log time; the ROS header is not identified as a camera capture timestamp, and the image or field payload was not decoded".into(),
            }
        })
        .collect();
    summaries.sort_by(|left, right| left.topic.cmp(&right.topic));
    summaries
}

fn accept_payload(
    channel: &CatalogChannel,
    header: &MessageHeader,
    data: &[u8],
    decoded: &mut DecodedRecording,
    stats: &mut ReadStats,
    clocks: &mut BTreeMap<u16, HeaderClockAcc>,
) {
    if header_clock_schema(&channel.schema_name) && !decodable(&channel.support) {
        observe_header_clock(clocks, channel, header, data);
        stats.bulk_messages_not_retained += 1;
        return;
    }
    let kind = match channel.support.kind.as_deref() {
        Some("sensor_msgs/JointState") => MsgKind::JointState,
        Some("geometry_msgs/WrenchStamped") => MsgKind::WrenchStamped,
        Some("geometry_msgs/Twist") => MsgKind::Twist,
        Some("geometry_msgs/TwistStamped") => MsgKind::TwistStamped,
        Some("trajectory_msgs/JointTrajectory") => MsgKind::JointTrajectory,
        Some("geometry_msgs/TransformStamped") => MsgKind::TransformStamped,
        Some("tf2_msgs/TFMessage") => MsgKind::TfMessage,
        Some("std_msgs/String") => MsgKind::RosString,
        Some("geometry_msgs/PoseArray") => MsgKind::PoseArray,
        _ => {
            push_issue(
                decoded,
                &channel.topic,
                header,
                "channel is not a decoded kind",
            );
            return;
        }
    };
    match decode_kind(kind, data) {
        Ok(message) => {
            stats.messages_decoded += 1;
            push_message(&channel.topic, header, message, decoded);
        }
        Err(err) => push_issue(decoded, &channel.topic, header, err.0),
    }
}

enum DecodedMsg {
    Joint(crate::cdr_msgs::JointStateMsg),
    Wrench(crate::cdr::WrenchStamped),
    Twist {
        linear: [f64; 3],
        angular: [f64; 3],
        stamped: bool,
        header: Option<(i32, u32, String)>,
    },
    Trajectory(crate::cdr_msgs::JointTrajectoryMsg),
    Transform(Vec<crate::cdr_msgs::TransformStampedMsg>),
    Text(String),
    Pose(crate::cdr_msgs::PoseArrayMsg),
}

fn decode_kind(kind: MsgKind, data: &[u8]) -> Result<DecodedMsg, CdrError> {
    match kind {
        MsgKind::JointState => Ok(DecodedMsg::Joint(decode_joint_state(data)?)),
        MsgKind::WrenchStamped => Ok(DecodedMsg::Wrench(decode_wrench_stamped(data)?)),
        MsgKind::Twist => {
            let twist = decode_twist(data)?;
            Ok(DecodedMsg::Twist {
                linear: twist.linear,
                angular: twist.angular,
                stamped: false,
                header: None,
            })
        }
        MsgKind::TwistStamped => {
            let stamped = decode_twist_stamped(data)?;
            Ok(DecodedMsg::Twist {
                linear: stamped.twist.linear,
                angular: stamped.twist.angular,
                stamped: true,
                header: Some((
                    stamped.header.sec,
                    stamped.header.nanosec,
                    stamped.header.frame_id,
                )),
            })
        }
        MsgKind::JointTrajectory => Ok(DecodedMsg::Trajectory(decode_joint_trajectory(data)?)),
        MsgKind::TransformStamped => {
            Ok(DecodedMsg::Transform(vec![decode_transform_stamped(data)?]))
        }
        MsgKind::TfMessage => Ok(DecodedMsg::Transform(decode_tf_message(data)?.transforms)),
        MsgKind::RosString => Ok(DecodedMsg::Text(decode_ros_string(data)?)),
        MsgKind::PoseArray => Ok(DecodedMsg::Pose(decode_pose_array(data)?)),
    }
}

fn sample_time(header: &MessageHeader, stamp: Option<(i32, u32, String)>) -> SampleTime {
    let (header_ns, frame_id) = match stamp {
        Some((sec, nanosec, frame_id)) => (stamp_to_ns(sec, nanosec), frame_id),
        None => (None, String::new()),
    };
    SampleTime {
        log_time_ns: header.log_time,
        publish_time_ns: header.publish_time,
        header_ns,
        frame_id,
        sequence: header.sequence,
    }
}

fn push_message(
    topic: &str,
    header: &MessageHeader,
    message: DecodedMsg,
    decoded: &mut DecodedRecording,
) {
    match message {
        DecodedMsg::Joint(msg) => decoded.joints.push(JointSample {
            topic: topic.into(),
            time: sample_time(
                header,
                Some((msg.header.sec, msg.header.nanosec, msg.header.frame_id)),
            ),
            name: msg.name,
            position: msg.position,
            velocity: msg.velocity,
            effort: msg.effort,
        }),
        DecodedMsg::Wrench(msg) => decoded.wrenches.push(WrenchSample {
            topic: topic.into(),
            time: sample_time(header, Some((msg.sec, msg.nanosec, msg.frame_id))),
            force: msg.force_n,
            torque: msg.torque_nm,
        }),
        DecodedMsg::Twist {
            linear,
            angular,
            stamped,
            header: stamp,
        } => decoded.twists.push(TwistSample {
            topic: topic.into(),
            time: sample_time(header, stamp),
            linear,
            angular,
            stamped,
        }),
        DecodedMsg::Trajectory(msg) => decoded.trajectories.push(TrajectorySample {
            topic: topic.into(),
            time: sample_time(
                header,
                Some((msg.header.sec, msg.header.nanosec, msg.header.frame_id)),
            ),
            joint_names: msg.joint_names,
            points: msg
                .points
                .into_iter()
                .map(|point| TrajectoryPoint {
                    positions: point.positions,
                    velocities: point.velocities,
                    accelerations: point.accelerations,
                    effort: point.effort,
                    time_from_start_ns: stamp_to_ns(
                        point.time_from_start_sec,
                        point.time_from_start_nanosec,
                    ),
                })
                .collect(),
        }),
        DecodedMsg::Transform(transforms) => {
            for transform in transforms {
                decoded.transforms.push(TransformSample {
                    topic: topic.into(),
                    time: sample_time(
                        header,
                        Some((
                            transform.header.sec,
                            transform.header.nanosec,
                            transform.header.frame_id,
                        )),
                    ),
                    child_frame_id: transform.child_frame_id,
                    translation: transform.transform.translation,
                    rotation_xyzw: transform.transform.rotation_xyzw,
                });
            }
        }
        DecodedMsg::Text(data) => decoded.strings.push(StringSample {
            topic: topic.into(),
            log_time_ns: header.log_time,
            publish_time_ns: header.publish_time,
            sequence: header.sequence,
            data,
        }),
        DecodedMsg::Pose(msg) => decoded.poses.push(PoseSample {
            topic: topic.into(),
            time: sample_time(
                header,
                Some((msg.header.sec, msg.header.nanosec, msg.header.frame_id)),
            ),
            poses: msg
                .poses
                .into_iter()
                .map(|pose| PoseValue {
                    position: pose.position,
                    orientation_xyzw: pose.orientation_xyzw,
                })
                .collect(),
        }),
    }
}

fn push_issue(decoded: &mut DecodedRecording, topic: &str, header: &MessageHeader, reason: &str) {
    decoded.decode_issue_count += 1;
    if decoded.decode_issues.len() < 32 {
        decoded.decode_issues.push(DecodeIssue {
            topic: topic.into(),
            log_time_ns: header.log_time,
            sequence: header.sequence,
            reason: reason.into(),
        });
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BagCompression {
    None,
    Zstd,
    Lz4,
}

#[derive(Debug, Clone)]
pub struct OutgoingMessage {
    pub topic: String,
    pub schema_name: String,
    pub schema_encoding: String,
    pub schema_text: String,
    pub log_time_ns: u64,
    pub publish_time_ns: Option<u64>,
    pub sequence: u32,
    pub payload: Vec<u8>,
}

pub fn write_bag(
    messages: &[OutgoingMessage],
    compression: BagCompression,
    use_chunks: bool,
    chunk_size: Option<u64>,
) -> Result<Vec<u8>, NativeError> {
    let compression = match compression {
        BagCompression::None => None,
        BagCompression::Zstd => Some(Compression::Zstd),
        BagCompression::Lz4 => Some(Compression::Lz4),
    };
    let mut options = WriteOptions::new()
        .profile("ros2")
        .library("realityos-ros2-native/v1")
        .compression(compression)
        .use_chunks(use_chunks);
    if let Some(size) = chunk_size {
        options = options.chunk_size(Some(size));
    }
    let mut writer = Writer::with_options(Cursor::new(Vec::<u8>::new()), options)?;
    let mut schemas: BTreeMap<String, u16> = BTreeMap::new();
    let mut channels: BTreeMap<String, u16> = BTreeMap::new();
    let metadata = BTreeMap::new();
    for message in messages {
        let schema_id = if let Some(id) = schemas.get(&message.schema_name) {
            *id
        } else {
            let id = writer.add_schema(
                &message.schema_name,
                &message.schema_encoding,
                message.schema_text.as_bytes(),
            )?;
            schemas.insert(message.schema_name.clone(), id);
            id
        };
        let channel_id = if let Some(id) = channels.get(&message.topic) {
            *id
        } else {
            let id = writer.add_channel(schema_id, &message.topic, "cdr", &metadata)?;
            channels.insert(message.topic.clone(), id);
            id
        };
        writer.write_to_known_channel(
            &MessageHeader {
                channel_id,
                sequence: message.sequence,
                log_time: message.log_time_ns,
                publish_time: message.publish_time_ns.unwrap_or(message.log_time_ns),
            },
            &message.payload,
        )?;
    }
    writer.finish()?;
    Ok(writer.into_inner().into_inner())
}

pub const JOINT_STATE_SCHEMA: &str = "\
std_msgs/msg/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
================================================================================
MSG: std_msgs/msg/Header
builtin_interfaces/msg/Time stamp
string frame_id
";

pub const COMPRESSED_IMAGE_SCHEMA: &str = "\
std_msgs/msg/Header header
string format
uint8[] data
";

pub const POSE_ARRAY_SCHEMA: &str = "\
# An array of poses with a header for global reference.

std_msgs/Header header

Pose[] poses
";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cdr_msgs::{encode_joint_state, Header, JointStateMsg};

    fn joint_message(topic: &str, position: f64, time: u64, sequence: u32) -> OutgoingMessage {
        let payload = encode_joint_state(&JointStateMsg {
            header: Header {
                sec: (time / 1_000_000_000) as i32,
                nanosec: (time % 1_000_000_000) as u32,
                frame_id: "base".into(),
            },
            name: vec!["j1".into()],
            position: vec![position],
            velocity: vec![0.0],
            effort: vec![],
        })
        .expect("encode");
        OutgoingMessage {
            topic: topic.into(),
            schema_name: "sensor_msgs/msg/JointState".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: JOINT_STATE_SCHEMA.into(),
            log_time_ns: time,
            publish_time_ns: None,
            sequence,
            payload,
        }
    }

    #[test]
    fn commented_ros2_joint_state_schema_is_decodable() {
        let text = "\
# The header specifies the time at which the joint states were recorded.
std_msgs/Header header

string[] name
float64[] position
float64[] velocity
float64[] effort
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
";
        let support = classify_channel("sensor_msgs/JointState", "ros2msg", text, "cdr");
        assert_eq!(support.status, "decodable");
        assert!(support.unsupported_fields.is_empty());
    }

    #[test]
    fn schema_mismatch_is_not_decoded() {
        let support = classify_channel(
            "sensor_msgs/msg/JointState",
            "ros2msg",
            "std_msgs/msg/Header header\nstring[] name\nfloat64[] position\nfloat64 temperature\n",
            "cdr",
        );
        assert_eq!(support.status, "unsupported");
        assert!(support
            .unsupported_fields
            .iter()
            .any(|field| field.contains("temperature") || field.contains("missing")));
    }

    #[test]
    fn zstd_chunk_skips_a_camera_only_chunk() {
        let camera = OutgoingMessage {
            topic: "/cam/image/compressed".into(),
            schema_name: "sensor_msgs/msg/CompressedImage".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: COMPRESSED_IMAGE_SCHEMA.into(),
            log_time_ns: 1_000,
            publish_time_ns: None,
            sequence: 1,
            payload: vec![0x5A; 8_192],
        };
        let joint = joint_message("/joint_states", 0.5, 2_000, 1);
        let bytes =
            write_bag(&[camera, joint], BagCompression::Zstd, true, Some(128)).expect("write");
        let mut topics = BTreeSet::new();
        topics.insert("/joint_states".into());
        let read = read_bytes(&bytes, &topics).expect("read");
        let mut cursor = Cursor::new(bytes.as_slice());
        let summary = load_summary(&mut cursor, bytes.len() as u64)
            .expect("summary")
            .expect("summary present");
        let described = summary
            .chunk_indexes
            .iter()
            .map(|chunk| {
                format!(
                    "comp={} channels={:?}",
                    chunk.compressed_size,
                    chunk.message_index_offsets.keys().collect::<Vec<_>>()
                )
            })
            .collect::<Vec<_>>()
            .join(" | ");
        assert!(
            read.stats.chunks_skipped >= 1,
            "{:?} chunks={described}",
            read.stats
        );
        assert!(read.stats.bytes_read < bytes.len() as u64);
        assert_eq!(read.decoded.joints.len(), 1);
        assert_eq!(read.decoded.joints[0].position, vec![0.5]);
        assert!(read
            .inspection
            .channels
            .iter()
            .any(|channel| channel.support.status == "bulk_skipped"));
        assert!(read.stats.bulk_messages_not_retained == 0);
    }

    #[test]
    fn lz4_and_unchunked_joint_state_roundtrip() {
        let message = joint_message("/joint_states", -0.25, 5_000, 7);
        for (compression, chunks) in [(BagCompression::Lz4, true), (BagCompression::None, false)] {
            let bytes = write_bag(
                std::slice::from_ref(&message),
                compression,
                chunks,
                Some(1024),
            )
            .expect("write");
            let mut topics = BTreeSet::new();
            topics.insert("/joint_states".into());
            let read = read_bytes(&bytes, &topics).expect("read");
            assert_eq!(read.decoded.joints.len(), 1);
            assert_eq!(read.decoded.joints[0].position[0], -0.25);
            assert_eq!(read.decoded.joints[0].time.sequence, 7);
            assert_eq!(read.inspection.profile, "ros2");
        }
    }

    #[test]
    fn pose_array_schema_from_a_recording_is_decodable() {
        let support = classify_channel(
            "geometry_msgs/PoseArray",
            "ros2msg",
            POSE_ARRAY_SCHEMA,
            "cdr",
        );
        assert_eq!(support.status, "decodable");
        assert_eq!(support.kind.as_deref(), Some("geometry_msgs/PoseArray"));
    }

    #[test]
    fn pose_array_roundtrip_keeps_index_order() {
        use crate::cdr_msgs::{encode_pose_array, PoseArrayMsg, PoseMsg};
        let payload = encode_pose_array(&PoseArrayMsg {
            header: Header {
                sec: 4,
                nanosec: 5,
                frame_id: "base".into(),
            },
            poses: vec![
                PoseMsg {
                    position: [0.2, 0.0, 0.4],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
                PoseMsg {
                    position: [-0.2, 0.1, 0.4],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
            ],
        })
        .expect("encode");
        let message = OutgoingMessage {
            topic: "/target_ee_poses".into(),
            schema_name: "geometry_msgs/PoseArray".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: POSE_ARRAY_SCHEMA.into(),
            log_time_ns: 8_000,
            publish_time_ns: None,
            sequence: 3,
            payload,
        };
        let bytes = write_bag(&[message], BagCompression::Zstd, true, Some(1024)).expect("write");
        let mut topics = BTreeSet::new();
        topics.insert("/target_ee_poses".into());
        let read = read_bytes(&bytes, &topics).expect("read");
        assert_eq!(read.decoded.poses.len(), 1);
        assert_eq!(read.decoded.poses[0].time.frame_id, "base");
        assert_eq!(read.decoded.poses[0].time.sequence, 3);
        assert_eq!(read.decoded.poses[0].poses[0].position, [0.2, 0.0, 0.4]);
        assert_eq!(read.decoded.poses[0].poses[1].position, [-0.2, 0.1, 0.4]);
        assert!(read.decoded.joints.is_empty());
    }

    #[test]
    fn native_wrench_twist_trajectory_and_tf_roundtrip() {
        use crate::cdr::{encode_wrench_stamped, WrenchStamped};
        use crate::cdr_msgs::{
            encode_joint_trajectory, encode_tf_message, encode_twist, encode_twist_stamped, Header,
            JointTrajectoryMsg, JointTrajectoryPointMsg, TfMessage, TransformMsg,
            TransformStampedMsg, TwistMsg, TwistStampedMsg,
        };
        let header = Header {
            sec: 3,
            nanosec: 4,
            frame_id: "base".into(),
        };
        let messages = vec![
            OutgoingMessage {
                topic: "/ft".into(),
                schema_name: "geometry_msgs/WrenchStamped".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: "std_msgs/msg/Header header\ngeometry_msgs/msg/Wrench wrench\n".into(),
                log_time_ns: 10,
                publish_time_ns: Some(80),
                sequence: 1,
                payload: encode_wrench_stamped(&WrenchStamped {
                    sec: 3,
                    nanosec: 4,
                    frame_id: "tool".into(),
                    force_n: [1.0, 0.0, 0.0],
                    torque_nm: [0.0, 2.0, 0.0],
                })
                .expect("wrench"),
            },
            OutgoingMessage {
                topic: "/cmd_vel".into(),
                schema_name: "geometry_msgs/Twist".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: "geometry_msgs/msg/Vector3 linear\ngeometry_msgs/msg/Vector3 angular\n"
                    .into(),
                log_time_ns: 20,
                publish_time_ns: None,
                sequence: 2,
                payload: encode_twist(&TwistMsg {
                    linear: [0.3, 0.0, 0.0],
                    angular: [0.0, 0.0, 0.1],
                })
                .expect("twist"),
            },
            OutgoingMessage {
                topic: "/cmd_vel_stamped".into(),
                schema_name: "geometry_msgs/TwistStamped".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: "std_msgs/msg/Header header\ngeometry_msgs/msg/Twist twist\n".into(),
                log_time_ns: 30,
                publish_time_ns: None,
                sequence: 3,
                payload: encode_twist_stamped(&TwistStampedMsg {
                    header: header.clone(),
                    twist: TwistMsg {
                        linear: [0.3, 0.0, 0.0],
                        angular: [0.0, 0.0, 0.1],
                    },
                })
                .expect("twist stamped"),
            },
            OutgoingMessage {
                topic: "/arm".into(),
                schema_name: "trajectory_msgs/JointTrajectory".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: "std_msgs/msg/Header header\nstring[] joint_names\ntrajectory_msgs/msg/JointTrajectoryPoint[] points\n".into(),
                log_time_ns: 40,
                publish_time_ns: None,
                sequence: 4,
                payload: encode_joint_trajectory(&JointTrajectoryMsg {
                    header: header.clone(),
                    joint_names: vec!["j1".into()],
                    points: vec![JointTrajectoryPointMsg {
                        positions: vec![0.5],
                        velocities: vec![],
                        accelerations: vec![],
                        effort: vec![],
                        time_from_start_sec: 1,
                        time_from_start_nanosec: 0,
                    }],
                })
                .expect("trajectory"),
            },
            OutgoingMessage {
                topic: "/tf".into(),
                schema_name: "tf2_msgs/TFMessage".into(),
                schema_encoding: "ros2msg".into(),
                schema_text: "geometry_msgs/msg/TransformStamped[] transforms\n".into(),
                log_time_ns: 50,
                publish_time_ns: None,
                sequence: 5,
                payload: encode_tf_message(&TfMessage {
                    transforms: vec![TransformStampedMsg {
                        header,
                        child_frame_id: "tool".into(),
                        transform: TransformMsg {
                            translation: [0.1, 0.0, 0.2],
                            rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
                        },
                    }],
                })
                .expect("tf"),
            },
        ];
        let bytes = write_bag(&messages, BagCompression::Zstd, true, Some(1024)).expect("write");
        let topics = messages
            .iter()
            .map(|message| message.topic.clone())
            .collect();
        let read = read_bytes(&bytes, &topics).expect("read");
        assert!(
            read.inspection
                .channels
                .iter()
                .all(|channel| channel.support.status == "decodable"),
            "{:?}",
            read.inspection.channels
        );
        assert!(
            read.decoded.decode_issues.is_empty(),
            "{:?}",
            read.decoded.decode_issues
        );
        assert_eq!(read.decoded.wrenches.len(), 1);
        assert_eq!(read.decoded.wrenches[0].force, [1.0, 0.0, 0.0]);
        assert_eq!(read.decoded.wrenches[0].torque, [0.0, 2.0, 0.0]);
        assert_eq!(read.decoded.wrenches[0].time.frame_id, "tool");
        assert_eq!(read.decoded.wrenches[0].time.log_time_ns, 10);
        assert_eq!(read.decoded.wrenches[0].time.publish_time_ns, 80);
        assert_eq!(read.decoded.wrenches[0].time.header_ns, Some(3_000_000_004));
        assert_eq!(read.decoded.twists.len(), 2);
        assert!(!read.decoded.twists[0].stamped);
        assert_eq!(read.decoded.twists[0].linear, [0.3, 0.0, 0.0]);
        assert_eq!(read.decoded.twists[0].time.log_time_ns, 20);
        assert_eq!(read.decoded.twists[0].time.publish_time_ns, 20);
        assert_eq!(read.decoded.twists[0].time.header_ns, None);
        assert!(read.decoded.twists[1].stamped);
        assert_eq!(read.decoded.twists[1].time.frame_id, "base");
        assert_eq!(read.decoded.twists[1].time.header_ns, Some(3_000_000_004));
        assert_eq!(read.decoded.trajectories.len(), 1);
        assert_eq!(
            read.decoded.trajectories[0].joint_names,
            vec!["j1".to_string()]
        );
        assert_eq!(
            read.decoded.trajectories[0].points[0].time_from_start_ns,
            Some(1_000_000_000)
        );
        assert_eq!(
            read.decoded.trajectories[0].time.header_ns,
            Some(3_000_000_004)
        );
        assert_eq!(read.decoded.transforms.len(), 1);
        assert_eq!(read.decoded.transforms[0].child_frame_id, "tool");
        assert_eq!(read.decoded.transforms[0].translation, [0.1, 0.0, 0.2]);
        assert_eq!(read.decoded.transforms[0].time.log_time_ns, 50);
        assert_eq!(
            read.decoded.transforms[0].time.header_ns,
            Some(3_000_000_004)
        );
    }

    #[test]
    fn extra_field_channel_is_left_undecoded() {
        let mut message = joint_message("/joint_states", 1.0, 10, 1);
        message.schema_text = "std_msgs/msg/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\nfloat64 temperature\n".into();
        let bytes = write_bag(&[message], BagCompression::None, true, Some(1024)).expect("write");
        let mut topics = BTreeSet::new();
        topics.insert("/joint_states".into());
        let read = read_bytes(&bytes, &topics).expect("read");
        assert!(read.decoded.joints.is_empty());
        assert_eq!(read.inspection.channels[0].support.status, "unsupported");
    }

    #[test]
    fn compressed_image_header_is_compared_with_log_time_without_decoding_the_image() {
        let mut payload = crate::cdr_msgs::encode_leading_header(3, 4, "cam").expect("header");
        payload.extend_from_slice(&[9u8; 32]);
        let camera = OutgoingMessage {
            topic: "/cam/image/compressed".into(),
            schema_name: "sensor_msgs/msg/CompressedImage".into(),
            schema_encoding: "ros2msg".into(),
            schema_text: COMPRESSED_IMAGE_SCHEMA.into(),
            log_time_ns: 2_000_000_000,
            publish_time_ns: Some(2_000_000_000),
            sequence: 1,
            payload,
        };
        let bytes = write_bag(&[camera], BagCompression::None, true, Some(1024)).expect("write");
        let read = read_bytes(&bytes, &BTreeSet::new()).expect("read");
        assert_eq!(read.stats.messages_decoded, 0);
        assert_eq!(read.stats.bulk_messages_not_retained, 1);
        assert_eq!(read.inspection.header_clocks.len(), 1);
        let clock = &read.inspection.header_clocks[0];
        assert_eq!(clock.topic, "/cam/image/compressed");
        assert_eq!(clock.frame_id, "cam");
        assert_eq!(clock.header_reads, 1);
        assert_eq!(clock.header_unreadable, 0);
        assert_eq!(clock.median_header_minus_log_ns, Some(1_000_000_004));
        assert!(clock
            .note
            .contains("not identified as a camera capture timestamp"));
    }
}
