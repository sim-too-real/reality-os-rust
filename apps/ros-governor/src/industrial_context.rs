use std::collections::BTreeSet;
use std::fs;
use std::io::Read;
use std::marker::PhantomData;
use std::ops::Deref;
use std::path::Path;

use anyhow::{bail, Context, Result};
use serde::de::value::MapAccessDeserializer;
use serde::de::{MapAccess, Visitor};
use serde::{Deserialize, Deserializer};
use sha2::{Digest, Sha256};

const SCHEMA: &str = "satell.industrial-claim-context.v1";
const MAX_CONTEXT_BYTES: usize = 256 * 1024;
const MAX_CLAIMS: usize = 100;
const MAX_EXCERPT_BYTES: usize = 4096;

#[derive(Debug)]
pub struct StrictObject<T>(T);

impl<T> Deref for StrictObject<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl<'de, T> Deserialize<'de> for StrictObject<T>
where
    T: Deserialize<'de>,
{
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        struct ObjectVisitor<T>(PhantomData<T>);

        impl<'de, T> Visitor<'de> for ObjectVisitor<T>
        where
            T: Deserialize<'de>,
        {
            type Value = StrictObject<T>;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("a JSON object")
            }

            fn visit_map<A>(self, map: A) -> std::result::Result<Self::Value, A::Error>
            where
                A: MapAccess<'de>,
            {
                T::deserialize(MapAccessDeserializer::new(map)).map(StrictObject)
            }
        }

        deserializer.deserialize_map(ObjectVisitor(PhantomData))
    }
}

#[derive(Debug)]
struct RequiredNullable<T>(Option<T>);

impl<'de, T> Deserialize<'de> for RequiredNullable<T>
where
    T: Deserialize<'de>,
{
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let value = serde_json::Value::deserialize(deserializer)?;
        match value {
            serde_json::Value::Null => Ok(RequiredNullable(None)),
            value => T::deserialize(value)
                .map(|parsed| RequiredNullable(Some(parsed)))
                .map_err(serde::de::Error::custom),
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IndustrialClaimContextV1 {
    schema: String,
    context_mode: String,
    source_system: String,
    pub project_id: String,
    pub claims: Vec<StrictObject<IndustrialClaimContext>>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IndustrialClaimContext {
    candidate_id: String,
    project_resolution_status: String,
    verification_state: String,
    predicate_candidate: String,
    physical_dimension: String,
    quantity: f64,
    unit: String,
    scope_candidate: String,
    status_candidate: String,
    publication_time: RequiredNullable<String>,
    source: StrictObject<IndustrialSourceReference>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct IndustrialSourceReference {
    source_id: String,
    source_url: String,
    source_sha256: String,
    rights: String,
    format: String,
    page_number: RequiredNullable<u32>,
    text_start_byte: usize,
    text_end_byte: usize,
    excerpt: String,
}

pub struct LoadedIndustrialContext {
    pub context: IndustrialClaimContextV1,
    pub sha256: String,
    pub source_sha256s: Vec<String>,
}

impl IndustrialClaimContextV1 {
    fn validate(&self) -> Result<Vec<String>> {
        if self.schema != SCHEMA {
            bail!("industrial context schema must be {SCHEMA}");
        }
        if self.context_mode != "context_only" {
            bail!("industrial context must declare context_mode=context_only");
        }
        if self.source_system != "satell" {
            bail!("industrial context source_system must be satell");
        }
        if !is_project_id(&self.project_id) {
            bail!("industrial context project_id must be a safe lowercase identifier");
        }
        if self.claims.is_empty() || self.claims.len() > MAX_CLAIMS {
            bail!("industrial context must contain 1..={MAX_CLAIMS} claims");
        }

        let mut candidate_ids = BTreeSet::new();
        let mut source_hashes = BTreeSet::new();
        for claim in &self.claims {
            if !is_sha256(&claim.candidate_id) {
                bail!("candidate_id must be a 64-character hexadecimal SHA-256");
            }
            if !candidate_ids.insert(claim.candidate_id.to_ascii_lowercase()) {
                bail!("industrial context contains duplicate candidate_id");
            }
            if claim.project_resolution_status != "exact_local_alias" {
                bail!("industrial context requires exact_local_alias project resolution");
            }
            if claim.verification_state != "unreviewed_candidate" {
                bail!("industrial context accepts only unreviewed_candidate claims");
            }
            if claim.predicate_candidate.trim().is_empty()
                || claim.physical_dimension.trim().is_empty()
                || claim.unit.trim().is_empty()
                || claim.scope_candidate.trim().is_empty()
                || claim.status_candidate.trim().is_empty()
            {
                bail!("industrial candidate semantic fields must be present");
            }
            if !claim.quantity.is_finite() || claim.quantity < 0.0 {
                bail!("industrial candidate quantity must be finite and non-negative");
            }
            if let Some(publication_time) = &claim.publication_time.0 {
                if publication_time.trim().is_empty() {
                    bail!("publication_time must be null or non-empty");
                }
            }

            let source = &claim.source;
            if source.source_id.trim().is_empty() {
                bail!("source.source_id must not be empty");
            }
            if !source.source_url.starts_with("https://") {
                bail!("source.source_url must use https");
            }
            if !is_sha256(&source.source_sha256) {
                bail!("source.source_sha256 must be a 64-character hexadecimal SHA-256");
            }
            source_hashes.insert(source.source_sha256.to_ascii_lowercase());
            if source.rights.trim().is_empty() {
                bail!("source.rights must not be empty");
            }
            if source.format != "pdf" && source.format != "html" {
                bail!("source.format must be pdf or html");
            }
            if source.format == "pdf" && source.page_number.0.is_none() {
                bail!("PDF source locator requires a positive page_number");
            }
            if source.page_number.0 == Some(0) {
                bail!("source locator page_number must be positive when present");
            }
            if source.text_start_byte > source.text_end_byte {
                bail!("source locator byte range is reversed");
            }
            if source.excerpt.trim().is_empty() || source.excerpt.len() > MAX_EXCERPT_BYTES {
                bail!("source.excerpt must be non-empty and at most {MAX_EXCERPT_BYTES} bytes");
            }
        }
        Ok(source_hashes.into_iter().collect())
    }
}

pub fn load(path: &Path) -> Result<LoadedIndustrialContext> {
    let file = fs::File::open(path)
        .with_context(|| format!("read industrial context {}", path.display()))?;
    let bytes = read_context(file)
        .with_context(|| format!("read industrial context {}", path.display()))?;
    let context = parse_context(&bytes)?;
    let source_sha256s = context.validate()?;
    let sha256 = hex::encode(Sha256::digest(&bytes));
    Ok(LoadedIndustrialContext {
        context,
        sha256,
        source_sha256s,
    })
}

fn read_context<R: Read>(reader: R) -> Result<Vec<u8>> {
    let mut bounded_reader = reader.take((MAX_CONTEXT_BYTES + 1) as u64);
    let mut bytes = Vec::with_capacity(MAX_CONTEXT_BYTES + 1);
    bounded_reader.read_to_end(&mut bytes)?;
    if bytes.len() > MAX_CONTEXT_BYTES {
        bail!("industrial context exceeds {MAX_CONTEXT_BYTES} bytes");
    }
    Ok(bytes)
}

fn parse_context(bytes: &[u8]) -> Result<IndustrialClaimContextV1> {
    let StrictObject(context) =
        serde_json::from_slice(bytes).context("parse typed industrial context JSON")?;
    Ok(context)
}

fn is_sha256(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn is_project_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    !bytes.is_empty()
        && bytes.len() <= 128
        && (bytes[0].is_ascii_lowercase() || bytes[0].is_ascii_digit())
        && bytes[1..]
            .iter()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"._-".contains(byte))
}

#[cfg(test)]
mod tests {
    use super::{is_sha256, read_context, MAX_CONTEXT_BYTES};
    use std::io::Cursor;

    #[test]
    fn sha256_validation_is_exact_and_case_insensitive() {
        assert!(is_sha256(&"a".repeat(64)));
        assert!(is_sha256(&"F".repeat(64)));
        assert!(!is_sha256("g".repeat(64).as_str()));
        assert!(!is_sha256(&"a".repeat(63)));
        assert!(!is_sha256(&format!("{}\n", "a".repeat(64))));
    }

    #[test]
    fn oversized_context_reader_consumes_only_limit_plus_one_byte() {
        let input = vec![b'x'; MAX_CONTEXT_BYTES * 2];
        let mut reader = Cursor::new(input.as_slice());

        let error = read_context(&mut reader).unwrap_err();

        assert!(error.to_string().contains("exceeds 262144 bytes"));
        assert_eq!(reader.position(), (MAX_CONTEXT_BYTES + 1) as u64);
    }
}
