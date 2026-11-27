//! XCDR1 little-endian payloads for the ROS 2 messages this adapter records.
//!
//! Alignment follows the ROS 2 CDR stream: the 4-byte encapsulation header is
//! not part of the alignment origin. A payload written by the earlier layout,
//! which counted that header, is still accepted when the ROS 2 layout does not
//! consume it. This module does not publish, subscribe, or authorize a write.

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

    pub(crate) fn align(&mut self, alignment: usize) {
        let stream = self.buf.len().saturating_sub(ENCAPSULATION_LE.len());
        let pad = (alignment - (stream % alignment)) % alignment;
        self.buf.extend(std::iter::repeat(0u8).take(pad));
    }

    pub(crate) fn write_u32(&mut self, value: u32) {
        self.align(4);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    pub(crate) fn write_i32(&mut self, value: i32) {
        self.write_u32(value as u32);
    }

    pub(crate) fn write_f64(&mut self, value: f64) {
        self.align(8);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    pub(crate) fn write_string(&mut self, value: &str) {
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
    origin: usize,
}

impl<'a> CdrReader<'a> {
    pub fn new(data: &'a [u8]) -> Result<Self, CdrError> {
        Self::with_origin(data, ENCAPSULATION_LE.len())
    }

    fn with_origin(data: &'a [u8], origin: usize) -> Result<Self, CdrError> {
        if data.len() < 4 || data[..4] != ENCAPSULATION_LE {
            return Err(CdrError("expected XCDR1 little-endian encapsulation"));
        }
        Ok(Self {
            data,
            pos: ENCAPSULATION_LE.len(),
            origin,
        })
    }

    pub(crate) fn align(&mut self, alignment: usize) -> Result<(), CdrError> {
        let stream = self.pos.saturating_sub(self.origin);
        let pad = (alignment - (stream % alignment)) % alignment;
        self.pos = self
            .pos
            .checked_add(pad)
            .ok_or(CdrError("alignment overflow"))?;
        if self.pos > self.data.len() {
            return Err(CdrError("truncated cdr payload"));
        }
        Ok(())
    }

    pub(crate) fn read_exact(&mut self, len: usize) -> Result<&'a [u8], CdrError> {
        let end = self.pos.checked_add(len).ok_or(CdrError("read overflow"))?;
        if end > self.data.len() {
            return Err(CdrError("truncated cdr payload"));
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    pub(crate) fn read_u32(&mut self) -> Result<u32, CdrError> {
        self.align(4)?;
        let bytes = self.read_exact(4)?;
        Ok(u32::from_le_bytes(bytes.try_into().expect("4 bytes")))
    }

    pub(crate) fn read_i32(&mut self) -> Result<i32, CdrError> {
        Ok(self.read_u32()? as i32)
    }

    pub(crate) fn read_f64(&mut self) -> Result<f64, CdrError> {
        self.align(8)?;
        let bytes = self.read_exact(8)?;
        let value = f64::from_le_bytes(bytes.try_into().expect("8 bytes"));
        if !value.is_finite() {
            return Err(CdrError("decoded non-finite float"));
        }
        Ok(value)
    }

    pub(crate) fn read_string(&mut self) -> Result<String, CdrError> {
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

    pub(crate) fn finish(&self) -> Result<(), CdrError> {
        if self.pos != self.data.len() {
            return Err(CdrError("trailing bytes after message"));
        }
        Ok(())
    }

    pub(crate) fn read_seq_len(&mut self) -> Result<usize, CdrError> {
        let len = self.read_u32()? as usize;
        if len > 65_536 {
            return Err(CdrError("sequence length exceeds bound"));
        }
        Ok(len)
    }
}

pub fn encode_float64(value: f64) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    writer.write_float64_msg(value)?;
    Ok(writer.finish())
}

pub fn read_xcdr1<T>(
    bytes: &[u8],
    parse: impl Fn(&mut CdrReader<'_>) -> Result<T, CdrError>,
) -> Result<T, CdrError> {
    let primary = (|| {
        let mut reader = CdrReader::with_origin(bytes, ENCAPSULATION_LE.len())?;
        let value = parse(&mut reader)?;
        reader.finish()?;
        Ok(value)
    })();
    match primary {
        Ok(value) => Ok(value),
        Err(error) => (|| {
            let mut reader = CdrReader::with_origin(bytes, 0)?;
            let value = parse(&mut reader)?;
            reader.finish()?;
            Ok(value)
        })()
        .map_err(|_: CdrError| error),
    }
}

pub fn decode_float64(bytes: &[u8]) -> Result<f64, CdrError> {
    read_xcdr1(bytes, |reader| reader.read_float64_msg())
}

pub fn encode_wrench_stamped(msg: &WrenchStamped) -> Result<Vec<u8>, CdrError> {
    let mut writer = CdrWriter::new();
    writer.write_wrench_stamped(msg)?;
    Ok(writer.finish())
}

pub fn decode_wrench_stamped(bytes: &[u8]) -> Result<WrenchStamped, CdrError> {
    read_xcdr1(bytes, |reader| reader.read_wrench_stamped())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn float64_roundtrip_is_aligned_after_the_encapsulation() {
        let bytes = encode_float64(-1.25).expect("encode");
        assert_eq!(&bytes[..4], &[0x00, 0x01, 0x00, 0x00]);
        assert_eq!(bytes.len(), 12);
        assert_eq!(f64::from_le_bytes(bytes[4..12].try_into().unwrap()), -1.25);
        assert_eq!(decode_float64(&bytes).expect("decode"), -1.25);
        let mut legacy = vec![0x00, 0x01, 0x00, 0x00, 0, 0, 0, 0];
        legacy.extend_from_slice(&(-1.25f64).to_le_bytes());
        assert_eq!(decode_float64(&legacy).expect("legacy"), -1.25);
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
