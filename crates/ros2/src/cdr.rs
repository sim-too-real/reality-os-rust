//! XCDR1 little-endian payloads for the ROS 2 messages this adapter records.
//!
//! Alignment is the RTPS `SerializedPayload` rule used by ROS 2: the 4-byte
//! encapsulation header counts toward alignment. This module does not publish,
//! subscribe, or authorize a write.

use std::fmt;

const ENCAPSULATION_LE: [u8; 4] = [0x00, 0x01, 0x00, 0x00];

#[derive(Debug, Clone, PartialEq)]
pub struct CdrError(pub &'static str);

impl fmt::Display for CdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}

impl std::error::Error for CdrError {}

#[derive(Debug, Clone, PartialEq)]
pub struct WrenchStamped {
    pub sec: i32,
    pub nanosec: u32,
    pub frame_id: String,
    pub force_n: [f64; 3],
    pub torque_nm: [f64; 3],
}

pub struct CdrWriter {
    buf: Vec<u8>,
}

impl CdrWriter {
    pub fn new() -> Self {
        Self {
            buf: ENCAPSULATION_LE.to_vec(),
        }
    }

    pub fn finish(self) -> Vec<u8> {
        self.buf
    }

    fn align(&mut self, alignment: usize) {
        let pad = (alignment - (self.buf.len() % alignment)) % alignment;
        self.buf.extend(std::iter::repeat(0u8).take(pad));
    }

    fn write_u32(&mut self, value: u32) {
        self.align(4);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    fn write_i32(&mut self, value: i32) {
        self.write_u32(value as u32);
    }

    fn write_f64(&mut self, value: f64) {
        self.align(8);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    fn write_string(&mut self, value: &str) {
        let mut bytes = value.as_bytes().to_vec();
        bytes.push(0);
        self.write_u32(u32::try_from(bytes.len()).expect("string fits u32"));
        self.buf.extend_from_slice(&bytes);
    }

    pub fn write_float64_msg(&mut self, value: f64) -> Result<(), CdrError> {
        if !value.is_finite() {
            return Err(CdrError("float64 is non-finite"));
        }
        self.write_f64(value);
        Ok(())
    }

    pub fn write_wrench_stamped(&mut self, msg: &WrenchStamped) -> Result<(), CdrError> {
        if !msg
            .force_n
            .iter()
            .chain(msg.torque_nm.iter())
            .all(|v| v.is_finite())
        {
            return Err(CdrError("wrench component is non-finite"));
        }
        if msg.nanosec >= 1_000_000_000 {
            return Err(CdrError("nanosec is outside 0..1e9"));
        }
        self.write_i32(msg.sec);
        self.write_u32(msg.nanosec);
        self.write_string(&msg.frame_id);
        for value in msg.force_n.iter().chain(msg.torque_nm.iter()) {
            self.write_f64(*value);
        }
        Ok(())
    }
}

impl Default for CdrWriter {
    fn default() -> Self {
        Self::new()
    }
}

pub struct CdrReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> CdrReader<'a> {
    pub fn new(data: &'a [u8]) -> Result<Self, CdrError> {
        if data.len() < 4 || data[..4] != ENCAPSULATION_LE {
            return Err(CdrError("expected XCDR1 little-endian encapsulation"));
        }
        Ok(Self { data, pos: 4 })
    }

    fn align(&mut self, alignment: usize) -> Result<(), CdrError> {
        let pad = (alignment - (self.pos % alignment)) % alignment;
        self.pos = self
            .pos
            .checked_add(pad)
            .ok_or(CdrError("alignment overflow"))?;
        if self.pos > self.data.len() {
            return Err(CdrError("truncated cdr payload"));
        }
        Ok(())
    }

    fn read_exact(&mut self, len: usize) -> Result<&'a [u8], CdrError> {
        let end = self.pos.checked_add(len).ok_or(CdrError("read overflow"))?;
        if end > self.data.len() {
            return Err(CdrError("truncated cdr payload"));
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn read_u32(&mut self) -> Result<u32, CdrError> {
        self.align(4)?;
        let bytes = self.read_exact(4)?;
        Ok(u32::from_le_bytes(bytes.try_into().expect("4 bytes")))
    }

    fn read_i32(&mut self) -> Result<i32, CdrError> {
        Ok(self.read_u32()? as i32)
    }

    fn read_f64(&mut self) -> Result<f64, CdrError> {
        self.align(8)?;
        let bytes = self.read_exact(8)?;
        let value = f64::from_le_bytes(bytes.try_into().expect("8 bytes"));
        if !value.is_finite() {
            return Err(CdrError("decoded non-finite float"));
        }
        Ok(value)
    }

    fn read_string(&mut self) -> Result<String, CdrError> {
        let len = self.read_u32()? as usize;
        if len == 0 {
            return Err(CdrError("cdr string length must include the null"));
        }
        let bytes = self.read_exact(len)?;
        if bytes.last() != Some(&0) {
            return Err(CdrError("cdr string is not null-terminated"));
        }
        let text = std::str::from_utf8(&bytes[..len - 1])
            .map_err(|_| CdrError("cdr string is not utf-8"))?;
        Ok(text.to_string())
    }

    pub fn read_float64_msg(&mut self) -> Result<f64, CdrError> {
        let value = self.read_f64()?;
        if self.pos != self.data.len() {
            return Err(CdrError("trailing bytes after float64"));
        }
        Ok(value)
    }

    pub fn read_wrench_stamped(&mut self) -> Result<WrenchStamped, CdrError> {
        let sec = self.read_i32()?;
        let nanosec = self.read_u32()?;
        if nanosec >= 1_000_000_000 {
            return Err(CdrError("nanosec is outside 0..1e9"));
        }
        let frame_id = self.read_string()?;
        let mut force_n = [0.0; 3];
        let mut torque_nm = [0.0; 3];
        for slot in &mut force_n {
            *slot = self.read_f64()?;
        }
        for slot in &mut torque_nm {
            *slot = self.read_f64()?;
        }
        if self.pos != self.data.len() {
            return Err(CdrError("trailing bytes after wrench"));
        }
        Ok(WrenchStamped {
            sec,
            nanosec,
            frame_id,
            force_n,
            torque_nm,
        })
    }
}

pub fn encode_float64(value: f64) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    writer.write_float64_msg(value)?;
    Ok(writer.finish())
}

pub fn decode_float64(bytes: &[u8]) -> Result<f64, CdrError> {
    CdrReader::new(bytes)?.read_float64_msg()
}

pub fn encode_wrench_stamped(msg: &WrenchStamped) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    writer.write_wrench_stamped(msg)?;
    Ok(writer.finish())
}

pub fn decode_wrench_stamped(bytes: &[u8]) -> Result<WrenchStamped, CdrError> {
    CdrReader::new(bytes)?.read_wrench_stamped()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn float64_roundtrip_pads_to_8_after_encapsulation() {
        let bytes = encode_float64(-1.25).expect("encode");
        assert_eq!(&bytes[..4], &[0x00, 0x01, 0x00, 0x00]);
        assert_eq!(bytes.len(), 16);
        assert_eq!(&bytes[4..8], &[0, 0, 0, 0]);
        assert_eq!(decode_float64(&bytes).expect("decode"), -1.25);
    }

    #[test]
    fn wrench_stamped_roundtrip_keeps_frame_and_components() {
        let msg = WrenchStamped {
            sec: 12,
            nanosec: 500_000,
            frame_id: "finger_l".into(),
            force_n: [0.25, -0.5, 1.0],
            torque_nm: [1e-4, 2e-4, -3e-4],
        };
        let bytes = encode_wrench_stamped(&msg).expect("encode");
        assert_eq!(decode_wrench_stamped(&bytes).expect("decode"), msg);
    }

    #[test]
    fn non_finite_wrench_is_rejected() {
        let msg = WrenchStamped {
            sec: 0,
            nanosec: 0,
            frame_id: "finger_l".into(),
            force_n: [f64::NAN, 0.0, 0.0],
            torque_nm: [0.0; 3],
        };
        assert!(encode_wrench_stamped(&msg).is_err());
    }
}
