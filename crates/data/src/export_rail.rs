//! India GST export rail for one USD invoice draft.
//!
//! The caller supplies the GSTIN, the LUT acknowledgement, and any IGST amount.
//! This module does not mint those values, does not apply a statutory rate,
//! and does not record a payment.

use serde::{Deserialize, Serialize};

pub const EXPORT_RAIL_SCHEMA: &str = "realityos.export-rail/v1";

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExportRoute {
    Lut,
    Igst,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExportInvoiceDraft {
    pub schema: String,
    pub supplier_gstin: String,
    pub buyer_country: String,
    pub invoice_number: String,
    pub amount_usd: f64,
    pub route: ExportRoute,
    pub lut_acknowledgement: Option<String>,
    pub igst_usd: Option<f64>,
    pub payment_receipt_sha256: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ExportRailJudgment {
    pub schema: String,
    pub route: String,
    pub amount_usd: f64,
    pub igst_usd: Option<f64>,
    pub payment_received: bool,
    pub paid_invoice: bool,
    pub reason: String,
}

pub fn judge_export_draft(draft: &ExportInvoiceDraft) -> Result<ExportRailJudgment, String> {
    if draft.schema != EXPORT_RAIL_SCHEMA {
        return Err("export_rail_schema".into());
    }
    if !gstin_declared(&draft.supplier_gstin) {
        return Err("export_rail_gstin_missing".into());
    }
    let country = draft.buyer_country.trim();
    if country.len() != 2 || !country.chars().all(|ch| ch.is_ascii_alphabetic()) {
        return Err("export_rail_buyer_country".into());
    }
    if country.eq_ignore_ascii_case("IN") {
        return Err("export_rail_not_an_export".into());
    }
    if draft.invoice_number.trim().is_empty() {
        return Err("export_rail_invoice_number_missing".into());
    }
    if !draft.amount_usd.is_finite() || draft.amount_usd <= 0.0 {
        return Err("export_rail_amount_usd".into());
    }
    if let Some(receipt) = &draft.payment_receipt_sha256 {
        if !sha256_hex(receipt) {
            return Err("export_rail_receipt_hash".into());
        }
    }
    let (route, igst_usd, reason) = match draft.route {
        ExportRoute::Lut => {
            if draft
                .lut_acknowledgement
                .as_deref()
                .unwrap_or("")
                .trim()
                .is_empty()
            {
                return Err("export_rail_lut_acknowledgement_missing".into());
            }
            if draft.igst_usd.is_some() {
                return Err("export_rail_lut_route_has_igst".into());
            }
            (
                "lut",
                None,
                "USD export draft under a caller-supplied LUT. IGST was not calculated. GSTIN checksum was not verified. A receipt hash is not a bank settlement.",
            )
        }
        ExportRoute::Igst => {
            if draft
                .lut_acknowledgement
                .as_deref()
                .is_some_and(|value| !value.trim().is_empty())
            {
                return Err("export_rail_igst_route_has_lut".into());
            }
            let Some(igst) = draft.igst_usd else {
                return Err("export_rail_igst_amount_not_supplied".into());
            };
            if !igst.is_finite() || igst < 0.0 {
                return Err("export_rail_igst_amount".into());
            }
            (
                "igst",
                Some(igst),
                "USD export draft with a caller-supplied IGST amount. No statutory rate was applied. GSTIN checksum was not verified. A receipt hash is not a bank settlement.",
            )
        }
    };
    Ok(ExportRailJudgment {
        schema: EXPORT_RAIL_SCHEMA.into(),
        route: route.into(),
        amount_usd: draft.amount_usd,
        igst_usd,
        payment_received: false,
        paid_invoice: false,
        reason: reason.into(),
    })
}

fn gstin_declared(value: &str) -> bool {
    let token = value.trim();
    token.len() == 15
        && token.chars().all(|ch| ch.is_ascii_alphanumeric())
        && token.as_bytes()[0].is_ascii_digit()
        && token.as_bytes()[1].is_ascii_digit()
}

fn sha256_hex(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lut_draft() -> ExportInvoiceDraft {
        ExportInvoiceDraft {
            schema: EXPORT_RAIL_SCHEMA.into(),
            supplier_gstin: "27AAAAA0000A1Z5".into(),
            buyer_country: "US".into(),
            invoice_number: "DRAFT-1".into(),
            amount_usd: 6000.0,
            route: ExportRoute::Lut,
            lut_acknowledgement: Some("LUT-ACK-FIXTURE".into()),
            igst_usd: None,
            payment_receipt_sha256: None,
        }
    }

    #[test]
    fn a_lut_usd_draft_is_not_a_paid_invoice() {
        let judgment = judge_export_draft(&lut_draft()).expect("judge");
        assert_eq!(judgment.route, "lut");
        assert_eq!(judgment.amount_usd, 6000.0);
        assert_eq!(judgment.igst_usd, None);
        assert!(!judgment.payment_received);
        assert!(!judgment.paid_invoice);
        assert!(judgment.reason.contains("checksum was not verified"));
    }

    #[test]
    fn an_indian_buyer_and_a_missing_gstin_are_refused() {
        let mut domestic = lut_draft();
        domestic.buyer_country = "IN".into();
        assert_eq!(
            judge_export_draft(&domestic).unwrap_err(),
            "export_rail_not_an_export"
        );
        let mut missing = lut_draft();
        missing.supplier_gstin.clear();
        assert_eq!(
            judge_export_draft(&missing).unwrap_err(),
            "export_rail_gstin_missing"
        );
    }

    #[test]
    fn lut_does_not_accept_an_igst_amount_and_igst_is_not_calculated() {
        let mut with_tax = lut_draft();
        with_tax.igst_usd = Some(0.0);
        assert_eq!(
            judge_export_draft(&with_tax).unwrap_err(),
            "export_rail_lut_route_has_igst"
        );
        let mut igst = lut_draft();
        igst.route = ExportRoute::Igst;
        igst.lut_acknowledgement = None;
        igst.igst_usd = None;
        assert_eq!(
            judge_export_draft(&igst).unwrap_err(),
            "export_rail_igst_amount_not_supplied"
        );
        igst.igst_usd = Some(1080.0);
        igst.payment_receipt_sha256 = Some("ab".repeat(32));
        let judgment = judge_export_draft(&igst).expect("igst");
        assert_eq!(judgment.igst_usd, Some(1080.0));
        assert_eq!(judgment.amount_usd, 6000.0);
        assert!(!judgment.payment_received);
        assert!(!judgment.paid_invoice);
    }
}
