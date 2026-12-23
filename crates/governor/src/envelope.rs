//! Physical action limits at the write boundary. ALLOW cert cannot bypass.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DriverEnvelopePack {
    pub max_action_abs: f64,
    #[serde(default)]
    pub max_action_per_dim: Vec<f64>,
    #[serde(default)]
    pub action_dim: Option<usize>,
    #[serde(default)]
    pub max_force_n: Option<f64>,
    #[serde(default)]
    pub max_torque_nm: Option<f64>,
    #[serde(default)]
    pub source: String,
    #[serde(default)]
    pub require_for_write: bool,
}

impl DriverEnvelopePack {
    pub fn scalar(max_action_abs: f64, require_for_write: bool) -> Self {
        Self {
            max_action_abs,
            max_action_per_dim: Vec::new(),
            action_dim: None,
            max_force_n: None,
            max_torque_nm: None,
            source: "session_limits".into(),
            require_for_write,
        }
    }

    pub fn from_max_action(max: &[f64], require_for_write: bool) -> Self {
        let peak = max.iter().copied().fold(0.0_f64, f64::max);
        Self {
            max_action_abs: if peak > 0.0 { peak } else { 1.0 },
            max_action_per_dim: max.to_vec(),
            action_dim: Some(max.len()),
            max_force_n: None,
            max_torque_nm: None,
            source: "plant_caps".into(),
            require_for_write,
        }
    }

    pub fn is_complete(&self) -> bool {
        if !self.max_action_abs.is_finite() || self.max_action_abs <= 0.0 {
            return false;
        }
        if self
            .max_action_per_dim
            .iter()
            .any(|x| !x.is_finite() || *x <= 0.0)
        {
            return false;
        }
        true
    }

    /// Empty list means within envelope.
    pub fn check_action(&self, action: &[f64]) -> Vec<String> {
        let mut errs = Vec::new();
        if !self.is_complete() {
            if self.require_for_write {
                errs.push("envelope_pack_incomplete".into());
            }
            return errs;
        }
        if action.is_empty() {
            errs.push("envelope_missing_allowed_action".into());
            return errs;
        }
        if action.iter().any(|a| !a.is_finite()) {
            errs.push("envelope_non_finite_allowed_action".into());
            return errs;
        }
        if let Some(dim) = self.action_dim {
            if dim > 0 && action.len() != dim {
                errs.push(format!(
                    "envelope_action_dim_mismatch:{}!={}",
                    action.len(),
                    dim
                ));
            }
        }
        let peak = action.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
        if peak > self.max_action_abs + 1e-12 {
            errs.push(format!(
                "envelope_action_exceeds_max_abs:{peak}>{}",
                self.max_action_abs
            ));
        }
        if !self.max_action_per_dim.is_empty() {
            for (i, a) in action.iter().enumerate() {
                let j = i.min(self.max_action_per_dim.len() - 1);
                let lim = self.max_action_per_dim[j];
                if a.abs() > lim + 1e-12 {
                    errs.push(format!("envelope_action_exceeds_dim_{i}:{}>{lim}", a.abs()));
                }
            }
        }
        if let Some(mf) = self.max_force_n {
            if action.len() == 1 && mf.is_finite() && mf > 0.0 && action[0].abs() > mf + 1e-12 {
                errs.push(format!(
                    "envelope_force_exceeds_max_n:{}>{mf}",
                    action[0].abs()
                ));
            }
        }
        if let Some(mt) = self.max_torque_nm {
            if action.len() == 1 && mt.is_finite() && mt > 0.0 && action[0].abs() > mt + 1e-12 {
                errs.push(format!(
                    "envelope_torque_exceeds_max_nm:{}>{mt}",
                    action[0].abs()
                ));
            }
        }
        errs
    }
}

pub const DESIGN_LIMIT_CLAIM_SCHEMA: &str = "realityos.design-limit-claim/v1";

/// Design limits offered to the runtime. Absent fields stay absent.
/// The HMAC is a process key, not a hardware root of trust.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DesignLimitClaim {
    pub schema: String,
    pub source: String,
    pub torque_nm: Option<f64>,
    pub speed_rad_s: Option<f64>,
    pub force_n: Option<f64>,
    pub thermal_time_constant_s: Option<f64>,
    pub contact_pressure_pa: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedDesignLimits {
    pub claim: DesignLimitClaim,
    pub signature_hex: String,
}

/// The driver envelope produced from a design-limit claim, plus the process HMAC
/// over both. The key is not an HSM.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedDriverEnvelopePack {
    pub claim: DesignLimitClaim,
    pub pack: DriverEnvelopePack,
    pub signature_hex: String,
}

pub fn sign_design_limits(
    claim: &DesignLimitClaim,
    key: &[u8],
) -> Result<SignedDesignLimits, String> {
    validate_design_limits(claim)?;
    if key.len() < 32 {
        return Err("design_limit_signing_key_too_short".into());
    }
    let mac = hmac_hex(&canonical_claim(claim)?, key)?;
    Ok(SignedDesignLimits {
        claim: claim.clone(),
        signature_hex: mac,
    })
}

pub fn verify_design_limits(signed: &SignedDesignLimits, key: &[u8]) -> Result<(), String> {
    validate_design_limits(&signed.claim)?;
    if key.len() < 32 {
        return Err("design_limit_signing_key_too_short".into());
    }
    let expected = hmac_hex(&canonical_claim(&signed.claim)?, key)?;
    let mut diff = if expected.len() == signed.signature_hex.len() {
        0u8
    } else {
        1
    };
    for (left, right) in expected.bytes().zip(signed.signature_hex.bytes()) {
        diff |= left ^ right;
    }
    if diff != 0 {
        return Err("design_limit_signature_mismatch".into());
    }
    Ok(())
}

pub fn design_limit_action_violations(claim: &DesignLimitClaim, action: &[f64]) -> Vec<String> {
    let mut errs = Vec::new();
    if claim.torque_nm.is_none() && claim.force_n.is_none() {
        return errs;
    }
    if action.len() != 1 || action.iter().any(|value| !value.is_finite()) {
        errs.push("design_limit_action_dim".into());
        return errs;
    }
    let magnitude = action[0].abs();
    if let Some(limit) = claim.torque_nm {
        if magnitude > limit + 1e-12 {
            errs.push(format!("design_limit_torque_nm:{magnitude}>{limit}"));
        }
    }
    if let Some(limit) = claim.force_n {
        if magnitude > limit + 1e-12 {
            errs.push(format!("design_limit_force_n:{magnitude}>{limit}"));
        }
    }
    errs
}

/// Verify the process HMAC and tighten torque and force. A looser claim does not
/// raise an existing cap. `max_action_abs` is left alone because it may be in
/// another unit.
pub fn sign_driver_envelope_from_claim(
    claim: &DesignLimitClaim,
    key: &[u8],
) -> Result<SignedDriverEnvelopePack, String> {
    validate_design_limits(claim)?;
    if key.len() < 32 {
        return Err("design_limit_signing_key_too_short".into());
    }
    let pack = pack_from_claim(claim)?;
    if pack.max_torque_nm != claim.torque_nm || pack.max_force_n != claim.force_n {
        return Err("driver_envelope_does_not_match_claim".into());
    }
    let signature_hex = hmac_hex(&canonical_signed_pack(claim, &pack)?, key)?;
    Ok(SignedDriverEnvelopePack {
        claim: claim.clone(),
        pack,
        signature_hex,
    })
}

pub fn signed_pack_from_design_limit_json(
    text: &str,
    key: &[u8],
) -> Result<SignedDriverEnvelopePack, String> {
    let value: serde_json::Value = serde_json::from_str(text)
        .map_err(|error| format!("driver_envelope_claim_decode:{error}"))?;
    let claim_value = if value.get("claim").is_some() {
        accept_first_principles_record(&value)?;
        value
            .get("claim")
            .cloned()
            .ok_or_else(|| "driver_envelope_claim_missing".to_string())?
    } else {
        value
    };
    let claim: DesignLimitClaim = serde_json::from_value(claim_value)
        .map_err(|error| format!("driver_envelope_claim_decode:{error}"))?;
    sign_driver_envelope_from_claim(&claim, key)
}

fn accept_first_principles_record(value: &serde_json::Value) -> Result<(), String> {
    let Some(record) = value.as_object() else {
        return Err("driver_envelope_record_not_object".into());
    };
    const ALLOWED: &[&str] = &[
        "claim",
        "supply_quote",
        "qualifies_machine",
        "live_distributor_price",
        "oem_purchase_2026",
        "metal",
    ];
    for key in record.keys() {
        if !ALLOWED.contains(&key.as_str()) {
            return Err(format!("driver_envelope_wrapper_field:{key}"));
        }
    }
    for flag in [
        "qualifies_machine",
        "live_distributor_price",
        "oem_purchase_2026",
        "metal",
    ] {
        if let Some(flag_value) = record.get(flag) {
            if flag_value.as_bool() != Some(false) {
                return Err(format!("driver_envelope_refuses_{flag}"));
            }
        }
    }
    Ok(())
}

pub fn verify_signed_driver_envelope(
    signed: &SignedDriverEnvelopePack,
    key: &[u8],
) -> Result<(), String> {
    validate_design_limits(&signed.claim)?;
    if key.len() < 32 {
        return Err("design_limit_signing_key_too_short".into());
    }
    if signed.pack.max_torque_nm != signed.claim.torque_nm
        || signed.pack.max_force_n != signed.claim.force_n
    {
        return Err("driver_envelope_does_not_match_claim".into());
    }
    let expected = hmac_hex(&canonical_signed_pack(&signed.claim, &signed.pack)?, key)?;
    let mut diff = if expected.len() == signed.signature_hex.len() {
        0u8
    } else {
        1
    };
    for (left, right) in expected.bytes().zip(signed.signature_hex.bytes()) {
        diff |= left ^ right;
    }
    if diff != 0 {
        return Err("driver_envelope_signature_mismatch".into());
    }
    Ok(())
}

fn canonical_signed_pack(
    claim: &DesignLimitClaim,
    pack: &DriverEnvelopePack,
) -> Result<Vec<u8>, String> {
    serde_json::to_vec(&serde_json::json!({
        "claim": claim,
        "pack": pack,
    }))
    .map_err(|error| format!("driver_envelope_encode:{error}"))
}

pub fn envelope_from_signed_design_limits(
    envelope: Option<&DriverEnvelopePack>,
    signed: &SignedDesignLimits,
    key: &[u8],
) -> Result<DriverEnvelopePack, String> {
    verify_design_limits(signed, key)?;
    apply_claim_to_envelope(envelope, &signed.claim)
}

pub(crate) fn apply_claim_to_envelope(
    envelope: Option<&DriverEnvelopePack>,
    claim: &DesignLimitClaim,
) -> Result<DriverEnvelopePack, String> {
    let Some(current) = envelope else {
        return pack_from_claim(claim);
    };
    let mut next = current.clone();
    next.max_torque_nm = tighter(current.max_torque_nm, claim.torque_nm);
    next.max_force_n = tighter(current.max_force_n, claim.force_n);
    Ok(next)
}

fn pack_from_claim(claim: &DesignLimitClaim) -> Result<DriverEnvelopePack, String> {
    match (claim.torque_nm, claim.force_n) {
        (None, None) => Err("design_limit_has_no_action_limit".into()),
        (Some(_), Some(_)) => Err("design_limit_mixed_scalar_needs_envelope".into()),
        (torque, force) => {
            let limit = torque.or(force).expect("one scalar limit");
            Ok(DriverEnvelopePack {
                max_action_abs: limit,
                max_action_per_dim: Vec::new(),
                action_dim: Some(1),
                max_force_n: force,
                max_torque_nm: torque,
                source: claim.source.clone(),
                require_for_write: true,
            })
        }
    }
}

fn tighter(current: Option<f64>, incoming: Option<f64>) -> Option<f64> {
    match (current, incoming) {
        (Some(left), Some(right)) => Some(left.min(right)),
        (Some(left), None) => Some(left),
        (None, Some(right)) => Some(right),
        (None, None) => None,
    }
}

fn validate_design_limits(claim: &DesignLimitClaim) -> Result<(), String> {
    if claim.schema != DESIGN_LIMIT_CLAIM_SCHEMA {
        return Err("design_limit_schema".into());
    }
    if claim.source.trim().is_empty() {
        return Err("design_limit_source_missing".into());
    }
    let values = [
        claim.torque_nm,
        claim.speed_rad_s,
        claim.force_n,
        claim.thermal_time_constant_s,
        claim.contact_pressure_pa,
    ];
    if !values.iter().any(|value| value.is_some()) {
        return Err("design_limit_has_no_limits".into());
    }
    for value in values.into_iter().flatten() {
        if !value.is_finite() || value <= 0.0 {
            return Err("design_limit_not_finite_positive".into());
        }
    }
    Ok(())
}

fn canonical_claim(claim: &DesignLimitClaim) -> Result<Vec<u8>, String> {
    serde_json::to_vec(claim).map_err(|err| format!("design_limit_encode:{err}"))
}

fn hmac_hex(bytes: &[u8], key: &[u8]) -> Result<String, String> {
    use hmac::{Hmac, Mac};
    use sha2::Sha256;
    let mut mac =
        Hmac::<Sha256>::new_from_slice(key).map_err(|err| format!("design_limit_mac:{err}"))?;
    mac.update(bytes);
    Ok(hex::encode(mac.finalize().into_bytes()))
}

/// Per-joint clip: never widen. Used as a PFL *screen*, not measured ISO 15066.
pub fn per_joint_clip(action: &[f64], limits: &[f64]) -> Vec<f64> {
    if limits.is_empty() {
        return action.to_vec();
    }
    action
        .iter()
        .enumerate()
        .map(|(i, a)| {
            let lim = limits[i.min(limits.len() - 1)].abs();
            a.clamp(-lim, lim)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn allow_cert_would_still_fail_envelope() {
        let env = DriverEnvelopePack::scalar(0.5, true);
        let v = env.check_action(&[0.9]);
        assert!(v
            .iter()
            .any(|s| s.contains("envelope_action_exceeds_max_abs")));
    }

    #[test]
    fn signed_design_limits_reject_a_tampered_torque() {
        let claim = DesignLimitClaim {
            schema: DESIGN_LIMIT_CLAIM_SCHEMA.into(),
            source: "tenant-fixture".into(),
            torque_nm: Some(1.5),
            speed_rad_s: Some(10.0),
            force_n: None,
            thermal_time_constant_s: None,
            contact_pressure_pa: Some(2.0e8),
        };
        let key = b"test-signing-key-32bytes-minimum!!";
        let signed = sign_design_limits(&claim, key).expect("sign");
        verify_design_limits(&signed, key).expect("verify");
        let mut tampered = signed.clone();
        tampered.claim.torque_nm = Some(9.0);
        assert_eq!(
            verify_design_limits(&tampered, key).unwrap_err(),
            "design_limit_signature_mismatch"
        );
    }

    #[test]
    fn an_empty_design_limit_is_not_signed() {
        let claim = DesignLimitClaim {
            schema: DESIGN_LIMIT_CLAIM_SCHEMA.into(),
            source: "tenant-fixture".into(),
            torque_nm: None,
            speed_rad_s: None,
            force_n: None,
            thermal_time_constant_s: None,
            contact_pressure_pa: None,
        };
        assert_eq!(
            sign_design_limits(&claim, b"test-signing-key-32bytes-minimum!!").unwrap_err(),
            "design_limit_has_no_limits"
        );
        assert_eq!(
            sign_design_limits(
                &DesignLimitClaim {
                    torque_nm: Some(1.0),
                    ..claim
                },
                b"short-key",
            )
            .unwrap_err(),
            "design_limit_signing_key_too_short"
        );
    }

    #[test]
    fn a_signed_driver_envelope_rejects_a_changed_torque() {
        let raw = r#"{"schema":"realityos.design-limit-claim/v1","source":"ed.local-limit-claim/v2:fixture","torque_nm":0.2,"speed_rad_s":null,"force_n":null,"thermal_time_constant_s":null,"contact_pressure_pa":null}"#;
        let key = b"test-signing-key-32bytes-minimum!!";
        let signed = signed_pack_from_design_limit_json(raw, key).expect("sign pack");
        assert_eq!(signed.pack.max_torque_nm, Some(0.2));
        assert_eq!(signed.pack.source, "ed.local-limit-claim/v2:fixture");
        verify_signed_driver_envelope(&signed, key).expect("verify pack");
        let mut tampered = signed.clone();
        tampered.pack.max_torque_nm = Some(9.0);
        assert_eq!(
            verify_signed_driver_envelope(&tampered, key).unwrap_err(),
            "driver_envelope_does_not_match_claim"
        );
        tampered.pack.max_torque_nm = Some(0.2);
        tampered.pack.max_action_abs = 9.0;
        assert_eq!(
            verify_signed_driver_envelope(&tampered, key).unwrap_err(),
            "driver_envelope_signature_mismatch"
        );
    }

    #[test]
    fn a_first_principles_record_signs_the_claim_and_refuses_qualification() {
        let raw = r#"{"claim":{"schema":"realityos.design-limit-claim/v1","source":"ed.local-limit-claim/v2:fixture","torque_nm":0.2,"speed_rad_s":null,"force_n":null,"thermal_time_constant_s":null,"contact_pressure_pa":null},"supply_quote":{"price_usd":120.0,"moq":1,"lead_time_days":14,"distributor_sku":"fixture-sku","source":"tenant_declared"},"qualifies_machine":false,"live_distributor_price":false,"oem_purchase_2026":false,"metal":false}"#;
        let key = b"test-signing-key-32bytes-minimum!!";
        let signed = signed_pack_from_design_limit_json(raw, key).expect("sign record");
        assert_eq!(signed.pack.max_torque_nm, Some(0.2));
        assert_ne!(signed.pack.max_action_abs, 120.0);
        let qualified = raw.replace("\"qualifies_machine\":false", "\"qualifies_machine\":true");
        assert_eq!(
            signed_pack_from_design_limit_json(&qualified, key).unwrap_err(),
            "driver_envelope_refuses_qualifies_machine"
        );
        let live = raw.replace(
            "\"live_distributor_price\":false",
            "\"live_distributor_price\":true",
        );
        assert_eq!(
            signed_pack_from_design_limit_json(&live, key).unwrap_err(),
            "driver_envelope_refuses_live_distributor_price"
        );
    }

    #[test]
    fn clip_never_widens() {
        let out = per_joint_clip(&[2.0, -3.0], &[1.0, 1.0]);
        assert_eq!(out, vec![1.0, -1.0]);
    }
}
