//! XCDR1 decoders for the native ROS 2 messages the regression checks read.
//!
//! Units are not decided here. A decoded number is the message field, and a
//! later config says whether that field is a radian, a newton, or unavailable.

use crate::cdr::{CdrError, CdrReader, CdrWriter};

#[derive(Debug, Clone, PartialEq)]
pub struct Header {
    pub sec: i32,
    pub nanosec: u32,
    pub frame_id: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointStateMsg {
    pub header: Header,
    pub name: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TwistMsg {
    pub linear: [f64; 3],
    pub angular: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TwistStampedMsg {
    pub header: Header,
    pub twist: TwistMsg,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointTrajectoryPointMsg {
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub accelerations: Vec<f64>,
    pub effort: Vec<f64>,
    pub time_from_start_sec: i32,
    pub time_from_start_nanosec: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointTrajectoryMsg {
    pub header: Header,
    pub joint_names: Vec<String>,
    pub points: Vec<JointTrajectoryPointMsg>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransformMsg {
    pub translation: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransformStampedMsg {
    pub header: Header,
    pub child_frame_id: String,
    pub transform: TransformMsg,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TfMessage {
    pub transforms: Vec<TransformStampedMsg>,
}

pub fn stamp_to_ns(sec: i32, nanosec: u32) -> Option<i64> {
    if nanosec >= 1_000_000_000 {
        return None;
    }
    i64::from(sec)
        .checked_mul(1_000_000_000)?
        .checked_add(i64::from(nanosec))
}

/// Read the leading ROS 2 header and ignore any following payload bytes.
pub fn decode_leading_header(bytes: &[u8]) -> Result<Header, CdrError> {
    let mut reader = CdrReader::new(bytes)?;
    read_header(&mut reader)
}

pub fn encode_leading_header(sec: i32, nanosec: u32, frame_id: &str) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(
        &mut writer,
        &Header {
            sec,
            nanosec,
            frame_id: frame_id.to_string(),
        },
    )?;
    Ok(writer.finish())
}

fn check_nanosec(nanosec: u32) -> Result<(), CdrError> {
    if nanosec >= 1_000_000_000 {
        Err(CdrError("nanosec is outside 0..1e9"))
    } else {
        Ok(())
    }
}

fn write_f64s(writer: &mut CdrWriter, values: &[f64]) -> Result<(), CdrError> {
    for value in values {
        if !value.is_finite() {
            return Err(CdrError("float64 is non-finite"));
        }
        writer.write_f64(*value);
    }
    Ok(())
}

fn write_f64_seq(writer: &mut CdrWriter, values: &[f64]) -> Result<(), CdrError> {
    let len = u32::try_from(values.len()).map_err(|_| CdrError("sequence length exceeds bound"))?;
    writer.write_u32(len);
    write_f64s(writer, values)
}

fn write_string_seq(writer: &mut CdrWriter, values: &[String]) -> Result<(), CdrError> {
    let len = u32::try_from(values.len()).map_err(|_| CdrError("sequence length exceeds bound"))?;
    writer.write_u32(len);
    for value in values {
        writer.write_string(value);
    }
    Ok(())
}

fn write_header(writer: &mut CdrWriter, header: &Header) -> Result<(), CdrError> {
    check_nanosec(header.nanosec)?;
    writer.write_i32(header.sec);
    writer.write_u32(header.nanosec);
    writer.write_string(&header.frame_id);
    Ok(())
}

fn read_f64s(reader: &mut CdrReader<'_>, count: usize) -> Result<Vec<f64>, CdrError> {
    let mut values = Vec::with_capacity(count);
    for _ in 0..count {
        values.push(reader.read_f64()?);
    }
    Ok(values)
}

fn read_f64_array<const N: usize>(reader: &mut CdrReader<'_>) -> Result<[f64; N], CdrError> {
    let mut values = [0.0; N];
    for slot in &mut values {
        *slot = reader.read_f64()?;
    }
    Ok(values)
}

fn read_f64_seq(reader: &mut CdrReader<'_>) -> Result<Vec<f64>, CdrError> {
    let len = reader.read_seq_len()?;
    read_f64s(reader, len)
}

fn read_string_seq(reader: &mut CdrReader<'_>) -> Result<Vec<String>, CdrError> {
    let len = reader.read_seq_len()?;
    let mut values = Vec::with_capacity(len);
    for _ in 0..len {
        values.push(reader.read_string()?);
    }
    Ok(values)
}

fn read_header(reader: &mut CdrReader<'_>) -> Result<Header, CdrError> {
    let sec = reader.read_i32()?;
    let nanosec = reader.read_u32()?;
    check_nanosec(nanosec)?;
    let frame_id = reader.read_string()?;
    Ok(Header {
        sec,
        nanosec,
        frame_id,
    })
}

fn read_point(reader: &mut CdrReader<'_>) -> Result<JointTrajectoryPointMsg, CdrError> {
    let positions = read_f64_seq(reader)?;
    let velocities = read_f64_seq(reader)?;
    let accelerations = read_f64_seq(reader)?;
    let effort = read_f64_seq(reader)?;
    let time_from_start_sec = reader.read_i32()?;
    let time_from_start_nanosec = reader.read_u32()?;
    check_nanosec(time_from_start_nanosec)?;
    Ok(JointTrajectoryPointMsg {
        positions,
        velocities,
        accelerations,
        effort,
        time_from_start_sec,
        time_from_start_nanosec,
    })
}

fn read_transform(reader: &mut CdrReader<'_>) -> Result<TransformMsg, CdrError> {
    Ok(TransformMsg {
        translation: read_f64_array(reader)?,
        rotation_xyzw: read_f64_array(reader)?,
    })
}

fn read_transform_stamped(reader: &mut CdrReader<'_>) -> Result<TransformStampedMsg, CdrError> {
    let header = read_header(reader)?;
    let child_frame_id = reader.read_string()?;
    let transform = read_transform(reader)?;
    Ok(TransformStampedMsg {
        header,
        child_frame_id,
        transform,
    })
}

pub fn decode_joint_state(bytes: &[u8]) -> Result<JointStateMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        let header = read_header(reader)?;
        let name = read_string_seq(reader)?;
        let position = read_f64_seq(reader)?;
        let velocity = read_f64_seq(reader)?;
        let effort = read_f64_seq(reader)?;
        Ok(JointStateMsg {
            header,
            name,
            position,
            velocity,
            effort,
        })
    })
}

pub fn encode_joint_state(msg: &JointStateMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(&mut writer, &msg.header)?;
    write_string_seq(&mut writer, &msg.name)?;
    write_f64_seq(&mut writer, &msg.position)?;
    write_f64_seq(&mut writer, &msg.velocity)?;
    write_f64_seq(&mut writer, &msg.effort)?;
    Ok(writer.finish())
}

pub fn decode_twist(bytes: &[u8]) -> Result<TwistMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        Ok(TwistMsg {
            linear: read_f64_array(reader)?,
            angular: read_f64_array(reader)?,
        })
    })
}

pub fn encode_twist(msg: &TwistMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_f64s(&mut writer, &msg.linear)?;
    write_f64s(&mut writer, &msg.angular)?;
    Ok(writer.finish())
}

pub fn decode_twist_stamped(bytes: &[u8]) -> Result<TwistStampedMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        let header = read_header(reader)?;
        Ok(TwistStampedMsg {
            header,
            twist: TwistMsg {
                linear: read_f64_array(reader)?,
                angular: read_f64_array(reader)?,
            },
        })
    })
}

pub fn encode_twist_stamped(msg: &TwistStampedMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(&mut writer, &msg.header)?;
    write_f64s(&mut writer, &msg.twist.linear)?;
    write_f64s(&mut writer, &msg.twist.angular)?;
    Ok(writer.finish())
}

pub fn decode_joint_trajectory(bytes: &[u8]) -> Result<JointTrajectoryMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        let header = read_header(reader)?;
        let joint_names = read_string_seq(reader)?;
        let point_count = reader.read_seq_len()?;
        let mut points = Vec::with_capacity(point_count);
        for _ in 0..point_count {
            points.push(read_point(reader)?);
        }
        Ok(JointTrajectoryMsg {
            header,
            joint_names,
            points,
        })
    })
}

pub fn encode_joint_trajectory(msg: &JointTrajectoryMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(&mut writer, &msg.header)?;
    write_string_seq(&mut writer, &msg.joint_names)?;
    let len =
        u32::try_from(msg.points.len()).map_err(|_| CdrError("sequence length exceeds bound"))?;
    writer.write_u32(len);
    for point in &msg.points {
        check_nanosec(point.time_from_start_nanosec)?;
        write_f64_seq(&mut writer, &point.positions)?;
        write_f64_seq(&mut writer, &point.velocities)?;
        write_f64_seq(&mut writer, &point.accelerations)?;
        write_f64_seq(&mut writer, &point.effort)?;
        writer.write_i32(point.time_from_start_sec);
        writer.write_u32(point.time_from_start_nanosec);
    }
    Ok(writer.finish())
}

pub fn decode_transform_stamped(bytes: &[u8]) -> Result<TransformStampedMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| read_transform_stamped(reader))
}

pub fn encode_transform_stamped(msg: &TransformStampedMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(&mut writer, &msg.header)?;
    writer.write_string(&msg.child_frame_id);
    write_f64s(&mut writer, &msg.transform.translation)?;
    write_f64s(&mut writer, &msg.transform.rotation_xyzw)?;
    Ok(writer.finish())
}

pub fn decode_tf_message(bytes: &[u8]) -> Result<TfMessage, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        let count = reader.read_seq_len()?;
        let mut transforms = Vec::with_capacity(count);
        for _ in 0..count {
            transforms.push(read_transform_stamped(reader)?);
        }
        Ok(TfMessage { transforms })
    })
}

pub fn encode_tf_message(msg: &TfMessage) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    let len = u32::try_from(msg.transforms.len())
        .map_err(|_| CdrError("sequence length exceeds bound"))?;
    writer.write_u32(len);
    for transform in &msg.transforms {
        write_header(&mut writer, &transform.header)?;
        writer.write_string(&transform.child_frame_id);
        write_f64s(&mut writer, &transform.transform.translation)?;
        write_f64s(&mut writer, &transform.transform.rotation_xyzw)?;
    }
    Ok(writer.finish())
}

#[derive(Debug, Clone, PartialEq)]
pub struct PoseMsg {
    pub position: [f64; 3],
    pub orientation_xyzw: [f64; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct PoseArrayMsg {
    pub header: Header,
    pub poses: Vec<PoseMsg>,
}

fn read_pose(reader: &mut CdrReader<'_>) -> Result<PoseMsg, CdrError> {
    Ok(PoseMsg {
        position: read_f64_array(reader)?,
        orientation_xyzw: read_f64_array(reader)?,
    })
}

pub fn decode_pose_array(bytes: &[u8]) -> Result<PoseArrayMsg, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| {
        let header = read_header(reader)?;
        let count = reader.read_seq_len()?;
        let mut poses = Vec::with_capacity(count);
        for _ in 0..count {
            poses.push(read_pose(reader)?);
        }
        Ok(PoseArrayMsg { header, poses })
    })
}

pub fn encode_pose_array(msg: &PoseArrayMsg) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    write_header(&mut writer, &msg.header)?;
    let len =
        u32::try_from(msg.poses.len()).map_err(|_| CdrError("sequence length exceeds bound"))?;
    writer.write_u32(len);
    for pose in &msg.poses {
        write_f64s(&mut writer, &pose.position)?;
        write_f64s(&mut writer, &pose.orientation_xyzw)?;
    }
    Ok(writer.finish())
}

pub fn decode_ros_string(bytes: &[u8]) -> Result<String, CdrError> {
    crate::cdr::read_xcdr1(bytes, |reader| reader.read_string())
}

pub fn encode_ros_string(value: &str) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    writer.write_string(value);
    Ok(writer.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn header() -> Header {
        Header {
            sec: 3,
            nanosec: 250_000,
            frame_id: "base".into(),
        }
    }

    #[test]
    fn joint_state_roundtrip_keeps_short_names_and_empty_effort() {
        let msg = JointStateMsg {
            header: header(),
            name: vec!["a".into(), "joint_2".into()],
            position: vec![0.25, -1.5],
            velocity: vec![0.1],
            effort: Vec::new(),
        };
        let bytes = encode_joint_state(&msg).expect("encode");
        assert_eq!(decode_joint_state(&bytes).expect("decode"), msg);
    }

    #[test]
    fn twist_zero_message_has_encapsulation_padding() {
        let msg = TwistMsg {
            linear: [0.0; 3],
            angular: [0.0; 3],
        };
        let bytes = encode_twist(&msg).expect("encode");
        assert_eq!(&bytes[..4], &[0x00, 0x01, 0x00, 0x00]);
        assert_eq!(bytes.len(), 52);
        assert_eq!(decode_twist(&bytes).expect("decode"), msg);
    }

    #[test]
    fn twist_stamped_trajectory_and_tf_roundtrip() {
        let twist = TwistStampedMsg {
            header: header(),
            twist: TwistMsg {
                linear: [1.0, 0.0, -0.5],
                angular: [0.0, 0.2, 0.0],
            },
        };
        let trajectory = JointTrajectoryMsg {
            header: header(),
            joint_names: vec!["j1".into()],
            points: vec![
                JointTrajectoryPointMsg {
                    positions: vec![0.0],
                    velocities: vec![],
                    accelerations: vec![1.0],
                    effort: vec![],
                    time_from_start_sec: 0,
                    time_from_start_nanosec: 0,
                },
                JointTrajectoryPointMsg {
                    positions: vec![1.0],
                    velocities: vec![0.5],
                    accelerations: vec![],
                    effort: vec![0.25],
                    time_from_start_sec: 1,
                    time_from_start_nanosec: 500_000_000,
                },
            ],
        };
        let tf = TfMessage {
            transforms: vec![TransformStampedMsg {
                header: header(),
                child_frame_id: "tool".into(),
                transform: TransformMsg {
                    translation: [0.1, 0.0, 0.2],
                    rotation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
            }],
        };
        assert_eq!(
            decode_twist_stamped(&encode_twist_stamped(&twist).unwrap()).unwrap(),
            twist
        );
        assert_eq!(
            decode_joint_trajectory(&encode_joint_trajectory(&trajectory).unwrap()).unwrap(),
            trajectory
        );
        assert_eq!(
            decode_tf_message(&encode_tf_message(&tf).unwrap()).unwrap(),
            tf
        );
        assert_eq!(
            decode_ros_string(&encode_ros_string("cmd-1").unwrap()).unwrap(),
            "cmd-1"
        );
    }

    #[test]
    fn non_finite_joint_position_is_rejected() {
        let msg = JointStateMsg {
            header: header(),
            name: vec!["j".into()],
            position: vec![f64::NAN],
            velocity: vec![],
            effort: vec![],
        };
        assert!(encode_joint_state(&msg).is_err());
    }

    #[test]
    fn pose_array_roundtrip_aligns_after_a_short_frame_id() {
        let msg = PoseArrayMsg {
            header: header(),
            poses: vec![
                PoseMsg {
                    position: [0.1, -0.2, 0.3],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
                PoseMsg {
                    position: [1.0, 0.0, 0.0],
                    orientation_xyzw: [0.5, 0.0, 0.0, 0.5],
                },
            ],
        };
        let bytes = encode_pose_array(&msg).expect("encode");
        assert_eq!(decode_pose_array(&bytes).expect("decode"), msg);
        let empty = PoseArrayMsg {
            header: header(),
            poses: Vec::new(),
        };
        assert_eq!(
            decode_pose_array(&encode_pose_array(&empty).unwrap()).unwrap(),
            empty
        );
    }

    #[test]
    fn non_finite_pose_position_is_rejected() {
        let msg = PoseArrayMsg {
            header: header(),
            poses: vec![PoseMsg {
                position: [f64::NAN, 0.0, 0.0],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            }],
        };
        assert!(encode_pose_array(&msg).is_err());
    }

    #[test]
    fn other_encapsulation_is_not_decoded_as_xcdr1() {
        let mut bytes = encode_twist(&TwistMsg {
            linear: [1.0, 0.0, 0.0],
            angular: [0.0; 3],
        })
        .unwrap();
        bytes[1] = 0x11;
        assert!(decode_twist(&bytes).is_err());
    }
}
