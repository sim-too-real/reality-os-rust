//! Bounded native LeRobot v3 metadata and numeric-signal regression checks.
//!
//! Video payloads are intentionally not read. LeRobot timestamps are kept in
//! episode-relative seconds and are never treated as camera capture clocks.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::time::Instant;

use arrow_array::cast::AsArray;
use arrow_array::{Array, FixedSizeListArray, LargeListArray, ListArray};
use arrow_schema::DataType;
use parquet::arrow::arrow_reader::ParquetRecordBatchReaderBuilder;
use parquet::arrow::ProjectionMask;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};

pub const CONFIG_SCHEMA: &str = "realityos.lerobot_check_config/v1";
pub const REPORT_SCHEMA: &str = "realityos.lerobot_regression_report/v1";

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Config {
    pub schema: String,
    #[serde(default)]
    pub required_features: Vec<String>,
    /// Boolean or string task/outcome labels to report as counts. A false or
    /// unsuccessful label is descriptive data and is never a defect finding.
    #[serde(default)]
    pub outcome_label_features: Vec<String>,
    #[serde(default = "default_timestamp_feature")]
    pub timestamp_feature: String,
    /// Supported value: `episode_relative_seconds`.
    #[serde(default)]
    pub timestamp_semantics: String,
    /// Units supplied by the engineering requirement author. LeRobot v3's
    /// feature schema does not, by itself, establish physical units.
    #[serde(default)]
    pub feature_units: BTreeMap<String, String>,
    #[serde(default)]
    pub limits: Vec<NumericLimit>,
    /// Empty means check all episodes. Nonempty values select numeric checks;
    /// metadata integrity is always checked across the complete dataset.
    #[serde(default)]
    pub episodes: Vec<u64>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct NumericLimit {
    pub feature: String,
    pub component_index: usize,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    pub unit: String,
    #[serde(default)]
    pub requirement_id: String,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Report {
    pub schema: String,
    pub classification: String,
    pub dataset_version: String,
    pub source_dataset_id: Option<String>,
    pub robot_type: Option<String>,
    pub config_sha256: String,
    pub episode_count: usize,
    pub selected_episode_indices: Vec<u64>,
    pub source_identity: SourceIdentity,
    pub source_representation: String,
    pub checker_generated_transform: bool,
    pub original_recording_identity: Option<String>,
    pub original_recording_identity_note: String,
    pub camera_alignment: String,
    pub timestamp_semantics: String,
    pub feature_definitions: BTreeMap<String, FeatureDefinition>,
    pub unsupported_modalities: Vec<UnsupportedModality>,
    pub checks: Vec<Check>,
    pub baseline_comparison: Option<BaselineComparison>,
    pub episodes: Vec<EpisodeReport>,
    pub semantic_fingerprint: String,
    pub evidence_sha256: String,
    pub timing: Timing,
    pub fingerprint_scope: Vec<String>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct SourceIdentity {
    pub info_json_sha256: String,
    pub episode_metadata: Vec<SourceFile>,
    pub numeric_data_shards: Vec<SourceFile>,
    pub video_files_read: usize,
    pub video_files_present: Option<usize>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct SourceFile {
    pub path: String,
    pub sha256: String,
    pub bytes: u64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct FeatureDefinition {
    pub dtype: String,
    #[serde(default, deserialize_with = "deserialize_nullable_vec")]
    pub shape: Vec<usize>,
    #[serde(default)]
    pub names: Value,
    #[serde(default, flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct UnsupportedModality {
    pub feature: String,
    pub dtype: String,
    pub reason: String,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Check {
    pub name: String,
    pub status: String,
    pub affected: u64,
    pub detail: String,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct BaselineComparison {
    pub status: String,
    pub baseline_report_sha256: String,
    pub baseline_evidence_sha256: String,
    pub baseline_semantic_fingerprint: String,
    pub changed_episode_indices: Vec<u64>,
    pub detail: String,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct EpisodeReport {
    pub episode_index: u64,
    pub tasks: Vec<String>,
    pub declared_length: u64,
    pub dataset_from_index: u64,
    pub dataset_to_index: u64,
    pub data_chunk_index: u64,
    pub data_file_index: u64,
    pub data_shard: String,
    pub row_count: u64,
    pub row_values_sha256: String,
    pub signals: Vec<SignalSummary>,
    pub outcome_labels: Vec<OutcomeLabelSummary>,
    pub checks: Vec<Check>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct OutcomeLabelSummary {
    pub feature: String,
    pub declared_dtype: String,
    pub value_counts: BTreeMap<String, u64>,
    pub null_rows: u64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct SignalSummary {
    pub feature: String,
    pub declared_dtype: String,
    pub declared_shape: Vec<usize>,
    pub declared_names: Value,
    pub unit: Option<String>,
    pub unit_source: String,
    pub null_rows: u64,
    pub non_finite_values: u64,
    pub components: Vec<ComponentSummary>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ComponentSummary {
    pub component_index: usize,
    pub count: u64,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub mean: Option<f64>,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Timing {
    pub wall_time_ms: u128,
    pub metadata_files: usize,
    pub numeric_shards: usize,
    pub source_file_bytes: u64,
    pub parquet_row_groups_total: usize,
    pub parquet_row_groups_selected: usize,
    pub episode_row_group_pushdown_used: bool,
}

#[derive(Debug, Clone, Deserialize)]
struct Info {
    codebase_version: String,
    #[serde(default)]
    repo_id: Option<String>,
    #[serde(default)]
    robot_type: Option<String>,
    #[serde(default)]
    total_episodes: Option<u64>,
    #[serde(default)]
    total_frames: Option<u64>,
    #[serde(default)]
    data_path: Option<String>,
    #[serde(default)]
    video_path: Option<String>,
    features: BTreeMap<String, FeatureDefinition>,
}

#[derive(Debug, Clone)]
struct EpisodeMeta {
    episode_index: u64,
    tasks: Vec<String>,
    length: u64,
    from: u64,
    to: u64,
    chunk: u64,
    file: u64,
}

#[derive(Default)]
struct ComponentAccumulator {
    count: u64,
    min: f64,
    max: f64,
    sum: f64,
}

impl ComponentAccumulator {
    fn add(&mut self, value: f64) {
        if self.count == 0 {
            self.min = value;
            self.max = value;
        } else {
            self.min = self.min.min(value);
            self.max = self.max.max(value);
        }
        self.sum += value;
        self.count += 1;
    }

    fn summary(&self, component_index: usize) -> ComponentSummary {
        ComponentSummary {
            component_index,
            count: self.count,
            min: (self.count > 0).then_some(self.min),
            max: (self.count > 0).then_some(self.max),
            mean: (self.count > 0).then_some(self.sum / self.count as f64),
        }
    }
}

#[derive(Default)]
struct FeatureAccumulator {
    components: Vec<ComponentAccumulator>,
    null_rows: u64,
    non_finite: u64,
    shape_errors: u64,
}

#[derive(Default)]
struct EpisodeAccumulator {
    row_count: u64,
    indices_valid: bool,
    timestamp_count: u64,
    timestamp_order_valid: bool,
    last_timestamp: Option<f64>,
    features: BTreeMap<String, FeatureAccumulator>,
    outcome_labels: BTreeMap<String, OutcomeAccumulator>,
    semantic: Sha256,
}

#[derive(Default)]
struct OutcomeAccumulator {
    value_counts: BTreeMap<String, u64>,
    null_rows: u64,
}

pub fn load_config(path: &Path) -> Result<Config, String> {
    let bytes = fs::read(path).map_err(|err| format!("cannot read {}: {err}", path.display()))?;
    let config: Config = serde_json::from_slice(&bytes)
        .map_err(|err| format!("cannot parse {}: {err}", path.display()))?;
    validate_config(&config)?;
    Ok(config)
}

pub fn check_path(dataset: &Path, config: &Config) -> Result<Report, String> {
    validate_config(config)?;
    let started = Instant::now();
    if !dataset.is_dir() {
        return Err(format!(
            "{} is not a LeRobot dataset directory",
            dataset.display()
        ));
    }
    let info_path = dataset.join("meta/info.json");
    let info_bytes = fs::read(&info_path)
        .map_err(|err| format!("cannot read {}: {err}", info_path.display()))?;
    let info: Info = serde_json::from_slice(&info_bytes)
        .map_err(|err| format!("cannot parse {}: {err}", info_path.display()))?;
    if info.codebase_version != "v3.0" {
        return Err(format!(
            "unsupported LeRobot codebase_version {}; this reader supports v3.0",
            info.codebase_version
        ));
    }

    let metadata_paths = collect_parquet(&dataset.join("meta/episodes"))?;
    if metadata_paths.is_empty() {
        return Err("no episode metadata Parquet files under meta/episodes".into());
    }
    let mut episodes = Vec::new();
    let mut metadata_files = Vec::new();
    for path in &metadata_paths {
        metadata_files.push(source_file(dataset, path)?);
        episodes.extend(read_episode_metadata(path)?);
    }
    episodes.sort_by_key(|episode| episode.episode_index);

    let metadata_integrity =
        check_episode_metadata(&episodes, info.total_episodes, info.total_frames);
    let duplicate_indices = duplicate_episode_indices(&episodes);
    let selected = if config.episodes.is_empty() {
        episodes
            .iter()
            .map(|episode| episode.episode_index)
            .collect::<BTreeSet<_>>()
    } else {
        let requested = config.episodes.iter().copied().collect::<BTreeSet<_>>();
        let known = episodes
            .iter()
            .map(|episode| episode.episode_index)
            .collect::<BTreeSet<_>>();
        let missing: Vec<_> = requested.difference(&known).copied().collect();
        if !missing.is_empty() {
            return Err(format!("selected episode indices are absent: {missing:?}"));
        }
        requested
    };
    let selected_metas: Vec<_> = episodes
        .iter()
        .filter(|episode| selected.contains(&episode.episode_index))
        .cloned()
        .collect();

    let video_files_present = if info.video_path.is_some() {
        None
    } else {
        Some(0)
    };
    let mut unsupported_modalities = info
        .features
        .iter()
        .filter(|(_, definition)| is_unsupported_modality(&definition.dtype))
        .map(|(feature, definition)| UnsupportedModality {
            feature: feature.clone(),
            dtype: definition.dtype.clone(),
            reason: "modality is declared but this bounded checker does not decode it".into(),
        })
        .collect::<Vec<_>>();
    unsupported_modalities.sort_by(|left, right| left.feature.cmp(&right.feature));

    let configured_features = configured_numeric_features(config);
    let readable_outcome_features = config
        .outcome_label_features
        .iter()
        .filter(|feature| {
            info.features
                .get(*feature)
                .is_some_and(|definition| is_supported_outcome_dtype(&definition.dtype))
        })
        .cloned()
        .collect::<BTreeSet<_>>();
    let mut referenced_data_features = configured_features.clone();
    referenced_data_features.extend(readable_outcome_features.iter().cloned());
    let mut checks = vec![Check {
        name: "episode_metadata_integrity".into(),
        status: if metadata_integrity.is_empty() {
            "pass"
        } else {
            "fail"
        }
        .into(),
        affected: metadata_integrity.len() as u64,
        detail: if metadata_integrity.is_empty() {
            "episode indices and global row ranges match the dataset totals and length metadata"
                .into()
        } else {
            metadata_integrity.join("; ")
        },
    }];
    if !duplicate_indices.is_empty() {
        checks.push(Check {
            name: "duplicate_episode_indices".into(),
            status: "fail".into(),
            affected: duplicate_indices.len() as u64,
            detail: format!("duplicate episode_index values: {duplicate_indices:?}"),
        });
    }
    for feature in &config.required_features {
        let status = match info.features.get(feature) {
            Some(definition) if !is_supported_numeric_dtype(&definition.dtype) => "inconclusive",
            Some(_) => "pass",
            None => "fail",
        };
        checks.push(Check {
            name: format!("required_feature:{feature}"),
            status: status.into(),
            affected: u64::from(status != "pass"),
            detail: match info.features.get(feature) {
                Some(definition) if !is_supported_numeric_dtype(&definition.dtype) => {
                    format!(
                        "feature type {} is not decoded as a numeric signal",
                        definition.dtype
                    )
                }
                Some(_) => "feature is declared in meta/info.json".into(),
                None => "required feature is missing from meta/info.json".into(),
            },
        });
    }
    for (feature, configured_unit) in &config.feature_units {
        if let Some(definition) = info.features.get(feature) {
            if let Some(dataset_unit) = dataset_feature_unit(definition) {
                if dataset_unit != *configured_unit {
                    checks.push(Check {
                        name: format!("unit_consistency:{feature}"),
                        status: "inconclusive".into(),
                        affected: 1,
                        detail: format!(
                            "dataset metadata says unit {dataset_unit}, requirement config says {configured_unit}; no conversion is applied"
                        ),
                    });
                }
            }
        }
    }
    for feature in &config.outcome_label_features {
        let status = match info.features.get(feature) {
            Some(definition) if is_supported_outcome_dtype(&definition.dtype) => "pass",
            Some(_) => "inconclusive",
            None => "fail",
        };
        checks.push(Check {
            name: format!("outcome_label_feature:{feature}"),
            status: status.into(),
            affected: u64::from(status != "pass"),
            detail: match info.features.get(feature) {
                Some(definition) if is_supported_outcome_dtype(&definition.dtype) => {
                    format!(
                        "declared {} outcome labels are summarized as annotations",
                        definition.dtype
                    )
                }
                Some(definition) => format!(
                    "declared type {} is not a supported label type",
                    definition.dtype
                ),
                None => "configured outcome-label feature is missing from meta/info.json".into(),
            },
        });
    }

    let data_template = info
        .data_path
        .clone()
        .unwrap_or_else(|| "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet".into());
    let mut shard_episodes = BTreeMap::<(u64, u64), Vec<EpisodeMeta>>::new();
    for episode in &selected_metas {
        shard_episodes
            .entry((episode.chunk, episode.file))
            .or_default()
            .push(episode.clone());
    }
    let mut accumulators = selected_metas
        .iter()
        .map(|episode| {
            (
                episode.episode_index,
                EpisodeAccumulator {
                    indices_valid: true,
                    timestamp_order_valid: true,
                    ..EpisodeAccumulator::default()
                },
            )
        })
        .collect::<BTreeMap<_, _>>();
    let expected_ranges = selected_metas
        .iter()
        .map(|episode| (episode.episode_index, (episode.from, episode.length)))
        .collect::<BTreeMap<_, _>>();
    let mut data_files = Vec::new();
    let mut missing_data_features = BTreeMap::<String, BTreeSet<String>>::new();
    let mut parquet_row_groups_total = 0usize;
    let mut parquet_row_groups_selected = 0usize;
    let mut episode_row_group_pushdown_used = true;
    for ((chunk, file), shard_eps) in &shard_episodes {
        let relative = format_data_path(&data_template, *chunk, *file)?;
        let path = dataset.join(&relative);
        if !path.is_file() {
            for feature in &referenced_data_features {
                missing_data_features
                    .entry(feature.clone())
                    .or_default()
                    .insert(relative.clone());
            }
            checks.push(Check {
                name: format!("data_shard:{relative}"),
                status: "fail".into(),
                affected: shard_eps.len() as u64,
                detail: "episode metadata references a missing numeric data shard".into(),
            });
            continue;
        }
        data_files.push(source_file(dataset, &path)?);
        let scan = read_numeric_shard(
            &path,
            &configured_features,
            &readable_outcome_features,
            &config.timestamp_feature,
            &expected_ranges,
            &mut accumulators,
        )?;
        for feature in scan.missing_features {
            missing_data_features
                .entry(feature)
                .or_default()
                .insert(relative.clone());
        }
        parquet_row_groups_total += scan.total;
        parquet_row_groups_selected += scan.selected;
        episode_row_group_pushdown_used &= scan.pushdown_used;
    }
    data_files.sort_by(|left, right| left.path.cmp(&right.path));

    for feature in &config.required_features {
        let Some(missing_shards) = missing_data_features.get(feature) else {
            continue;
        };
        if !info
            .features
            .get(feature)
            .is_some_and(|definition| is_supported_numeric_dtype(&definition.dtype))
        {
            continue;
        }
        if let Some(check) = checks
            .iter_mut()
            .find(|check| check.name == format!("required_feature:{feature}"))
        {
            check.status = "fail".into();
            check.affected = missing_shards.len() as u64;
            check.detail =
                format!(
                "feature is declared in meta/info.json but absent from numeric data shard(s): {}",
                missing_shards.iter().cloned().collect::<Vec<_>>().join(", ")
            );
        }
    }
    for feature in &config.outcome_label_features {
        let Some(missing_shards) = missing_data_features.get(feature) else {
            continue;
        };
        if !info
            .features
            .get(feature)
            .is_some_and(|definition| is_supported_outcome_dtype(&definition.dtype))
        {
            continue;
        }
        if let Some(check) = checks
            .iter_mut()
            .find(|check| check.name == format!("outcome_label_feature:{feature}"))
        {
            check.status = "fail".into();
            check.affected = missing_shards.len() as u64;
            check.detail = format!(
                "outcome label is declared in meta/info.json but absent from numeric data shard(s): {}",
                missing_shards.iter().cloned().collect::<Vec<_>>().join(", ")
            );
        }
    }
    let required_features = config
        .required_features
        .iter()
        .cloned()
        .collect::<BTreeSet<_>>();
    for feature in configured_features.difference(&required_features) {
        let missing_shards = missing_data_features.get(feature);
        let missing_metadata = !info.features.contains_key(feature);
        if missing_shards.is_none() && !missing_metadata {
            continue;
        }
        let unsupported_type = info
            .features
            .get(feature)
            .is_some_and(|definition| !is_supported_numeric_dtype(&definition.dtype));
        let missing_shard_names = missing_shards
            .into_iter()
            .flat_map(|shards| shards.iter().cloned())
            .collect::<Vec<_>>();
        let detail = if missing_metadata && !missing_shard_names.is_empty() {
            format!(
                "configured numeric feature is missing from meta/info.json and numeric data shard(s): {}",
                missing_shard_names.join(", ")
            )
        } else if missing_metadata {
            "configured numeric feature is missing from meta/info.json".into()
        } else {
            format!(
                "configured numeric feature is absent from numeric data shard(s): {}",
                missing_shard_names.join(", ")
            )
        };
        checks.push(Check {
            name: format!("configured_numeric_feature:{feature}"),
            status: if unsupported_type && !missing_metadata {
                "inconclusive"
            } else {
                "fail"
            }
            .into(),
            affected: missing_shard_names
                .len()
                .max(if missing_metadata { 1 } else { 0 }) as u64,
            detail,
        });
    }

    let mut episode_reports = Vec::new();
    for episode in selected_metas {
        let shard = format_data_path(&data_template, episode.chunk, episode.file)?;
        let accumulator = accumulators
            .remove(&episode.episode_index)
            .unwrap_or_default();
        let mut episode_checks = Vec::new();
        let row_match = accumulator.row_count == episode.length;
        episode_checks.push(Check {
            name: "episode_row_count".into(),
            status: if row_match { "pass" } else { "fail" }.into(),
            affected: u64::from(!row_match),
            detail: format!(
                "read {} rows; metadata declares {}",
                accumulator.row_count, episode.length
            ),
        });
        let indices_match = accumulator.indices_valid && accumulator.row_count == episode.length;
        episode_checks.push(Check {
            name: "episode_row_boundaries".into(),
            status: if indices_match { "pass" } else { "fail" }.into(),
            affected: if indices_match {
                0
            } else {
                episode.length.max(1)
            },
            detail: format!(
                "observed {} global index values; expected ordered half-open range [{}, {})",
                accumulator.row_count, episode.from, episode.to
            ),
        });
        let timestamp_absent_from_shard = missing_data_features
            .get(&config.timestamp_feature)
            .is_some_and(|missing_shards| missing_shards.contains(&shard));
        if !timestamp_absent_from_shard {
            let monotonic =
                accumulator.timestamp_count == episode.length && accumulator.timestamp_order_valid;
            episode_checks.push(Check {
                name: "timestamp_order".into(),
                status: if monotonic { "pass" } else { "fail" }.into(),
                affected: if monotonic { 0 } else { 1 },
                detail: if monotonic {
                    "LeRobot timestamp is finite and strictly increasing within this episode".into()
                } else {
                    "timestamp is missing, invalid, repeated, decreasing, or absent from the shard"
                        .into()
                },
            });
        }
        let mut signals = Vec::new();
        for feature in &configured_features {
            let definition = info.features.get(feature);
            let observed = accumulator.features.get(feature);
            match (definition, observed) {
                (Some(definition), Some(observed)) => {
                    let (unit, unit_source, unit_conflict) =
                        signal_unit(feature, definition, config);
                    let summary = SignalSummary {
                        feature: feature.clone(),
                        declared_dtype: definition.dtype.clone(),
                        declared_shape: definition.shape.clone(),
                        declared_names: definition.names.clone(),
                        unit: unit.clone(),
                        unit_source: unit_source.into(),
                        null_rows: observed.null_rows,
                        non_finite_values: observed.non_finite,
                        components: observed
                            .components
                            .iter()
                            .enumerate()
                            .map(|(index, component)| component.summary(index))
                            .collect(),
                    };
                    let invalid =
                        summary.null_rows + summary.non_finite_values + observed.shape_errors;
                    episode_checks.push(Check {
                        name: format!("numeric_validity:{feature}"),
                        status: if invalid == 0
                            && summary.components.iter().all(|part| part.count > 0)
                        {
                            "pass"
                        } else {
                            "fail"
                        }
                        .into(),
                        affected: invalid,
                        detail: format!(
                            "null_rows={} non_finite_values={} shape_errors={}",
                            summary.null_rows, summary.non_finite_values, observed.shape_errors
                        ),
                    });
                    for limit in config
                        .limits
                        .iter()
                        .filter(|limit| limit.feature == *feature)
                    {
                        let component = summary.components.get(limit.component_index);
                        let unit_matches =
                            !unit_conflict && unit.as_deref() == Some(limit.unit.as_str());
                        let (status, affected, detail) = if !unit_matches {
                            (
                                "inconclusive",
                                1,
                                format!("limit unit {} has no matching explicit feature unit declaration", limit.unit),
                            )
                        } else if let Some(component) = component {
                            let outside = component
                                .min
                                .is_some_and(|value| limit.min.is_some_and(|min| value < min))
                                || component
                                    .max
                                    .is_some_and(|value| limit.max.is_some_and(|max| value > max));
                            (
                                if outside {
                                    "fail"
                                } else if component.count == 0 {
                                    "inconclusive"
                                } else {
                                    "pass"
                                },
                                u64::from(outside || component.count == 0),
                                format!(
                                    "observed min={:?} max={:?} unit={} requirement_id={}",
                                    component.min, component.max, limit.unit, limit.requirement_id
                                ),
                            )
                        } else {
                            (
                                "inconclusive",
                                1,
                                "configured component is absent from the signal".into(),
                            )
                        };
                        episode_checks.push(Check {
                            name: format!("configured_limit:{}:{}", feature, limit.component_index),
                            status: status.into(),
                            affected,
                            detail,
                        });
                    }
                    signals.push(summary);
                }
                (Some(definition), None)
                    if !missing_data_features
                        .get(feature)
                        .is_some_and(|missing_shards| missing_shards.contains(&shard)) =>
                {
                    episode_checks.push(Check {
                        name: format!("numeric_validity:{feature}"),
                        status: if is_supported_numeric_dtype(&definition.dtype) {
                            "fail"
                        } else {
                            "inconclusive"
                        }
                        .into(),
                        affected: 1,
                        detail: if is_supported_numeric_dtype(&definition.dtype) {
                            "required numeric feature is declared but has no decoded values".into()
                        } else {
                            format!(
                                "feature type {} is not decoded as a numeric signal",
                                definition.dtype
                            )
                        },
                    });
                }
                (Some(_), None) => {}
                (None, _) => {}
            }
        }
        let mut outcome_labels = Vec::new();
        for feature in &config.outcome_label_features {
            let Some(definition) = info.features.get(feature) else {
                continue;
            };
            if !is_supported_outcome_dtype(&definition.dtype) {
                continue;
            }
            if let Some(observed) = accumulator.outcome_labels.get(feature) {
                episode_checks.push(Check {
                    name: format!("outcome_label_integrity:{feature}"),
                    status: if observed.null_rows == 0 {
                        "pass"
                    } else {
                        "inconclusive"
                    }
                    .into(),
                    affected: observed.null_rows,
                    detail: format!(
                        "observed label counts {:?}; null rows {} are retained as unknown",
                        observed.value_counts, observed.null_rows
                    ),
                });
                outcome_labels.push(OutcomeLabelSummary {
                    feature: feature.clone(),
                    declared_dtype: definition.dtype.clone(),
                    value_counts: observed.value_counts.clone(),
                    null_rows: observed.null_rows,
                });
            } else if !missing_data_features
                .get(feature)
                .is_some_and(|missing_shards| missing_shards.contains(&shard))
            {
                episode_checks.push(Check {
                    name: format!("outcome_label_integrity:{feature}"),
                    status: "inconclusive".into(),
                    affected: 1,
                    detail: "feature is declared but its label column is absent from the referenced shard".into(),
                });
            }
        }
        episode_checks.sort_by(|left, right| left.name.cmp(&right.name));
        let row_values_sha256 = hex::encode(accumulator.semantic.finalize());
        episode_reports.push(EpisodeReport {
            episode_index: episode.episode_index,
            tasks: episode.tasks,
            declared_length: episode.length,
            dataset_from_index: episode.from,
            dataset_to_index: episode.to,
            data_chunk_index: episode.chunk,
            data_file_index: episode.file,
            data_shard: shard,
            row_count: accumulator.row_count,
            row_values_sha256,
            signals,
            outcome_labels,
            checks: episode_checks,
        });
    }

    checks.sort_by(|left, right| left.name.cmp(&right.name));
    let selected_episode_indices = episode_reports
        .iter()
        .map(|episode| episode.episode_index)
        .collect::<Vec<_>>();
    let dataset_version = info.codebase_version;
    let source_identity = SourceIdentity {
        info_json_sha256: sha256_bytes(&info_bytes),
        episode_metadata: metadata_files,
        numeric_data_shards: data_files,
        video_files_read: 0,
        video_files_present,
    };
    let config_sha256 = sha256_bytes(&serde_json::to_vec(config).map_err(|err| err.to_string())?);
    let semantic_fingerprint = semantic_fingerprint(
        &dataset_version,
        &config_sha256,
        &configured_features
            .iter()
            .chain(config.outcome_label_features.iter())
            .cloned()
            .collect(),
        &checks,
        &episode_reports,
    );
    let source_file_bytes = source_identity
        .episode_metadata
        .iter()
        .chain(source_identity.numeric_data_shards.iter())
        .map(|file| file.bytes)
        .sum::<u64>()
        + info_bytes.len() as u64;
    let mut report = Report {
        schema: REPORT_SCHEMA.into(),
        classification: "recorded_robot_data_check_not_physical_measurement".into(),
        dataset_version,
        source_dataset_id: info.repo_id,
        robot_type: info.robot_type,
        config_sha256,
        episode_count: episodes.len(),
        selected_episode_indices,
        source_identity,
        source_representation: "LeRobotDataset v3.0".into(),
        checker_generated_transform: false,
        original_recording_identity: None,
        original_recording_identity_note: "local LeRobot metadata does not identify an upstream bag, capture device session, or original recording".into(),
        camera_alignment: "not_claimed".into(),
        timestamp_semantics: "LeRobot per-episode timestamp column; seconds relative to episode start; not a capture or ROS header clock".into(),
        feature_definitions: info.features,
        unsupported_modalities,
        checks,
        baseline_comparison: None,
        episodes: episode_reports,
        semantic_fingerprint,
        evidence_sha256: String::new(),
        timing: Timing {
            wall_time_ms: started.elapsed().as_millis(),
            metadata_files: metadata_paths.len(),
            numeric_shards: shard_episodes.len(),
            source_file_bytes,
            parquet_row_groups_total,
            parquet_row_groups_selected,
            episode_row_group_pushdown_used,
        },
        fingerprint_scope: vec![
            "dataset_version".into(),
            "selected numeric feature names and their declared schema".into(),
            "episode identities, task metadata, lengths, and global row boundaries".into(),
            "per-episode row counts, signal summaries, and check outcomes".into(),
            "per-episode projected numeric row-value fingerprints are included".into(),
            "camera files, source filesystem paths, wall time, and process memory are excluded".into(),
        ],
    };
    report.evidence_sha256 = evidence_fingerprint(&report)?;
    Ok(report)
}

pub fn exit_status(report: &Report, strict: bool) -> u8 {
    if report
        .checks
        .iter()
        .chain(report.episodes.iter().flat_map(|episode| &episode.checks))
        .any(|check| check.status == "fail")
    {
        3
    } else if strict
        && report
            .checks
            .iter()
            .chain(report.episodes.iter().flat_map(|episode| &episode.checks))
            .any(|check| check.status == "inconclusive")
    {
        5
    } else {
        0
    }
}

/// Attach a prior report as an explicitly selected semantic baseline. A report
/// hash checks consistency of the artifact fields; it does not authenticate who
/// approved the baseline.
pub fn attach_baseline(report: &mut Report, path: &Path) -> Result<(), String> {
    let bytes =
        fs::read(path).map_err(|err| format!("cannot read baseline {}: {err}", path.display()))?;
    let baseline: Value = serde_json::from_slice(&bytes)
        .map_err(|err| format!("cannot parse baseline {}: {err}", path.display()))?;
    let baseline_schema = baseline
        .get("schema")
        .and_then(Value::as_str)
        .unwrap_or_default();
    if baseline_schema != REPORT_SCHEMA {
        return Err(format!("baseline schema must be {REPORT_SCHEMA}"));
    }
    let baseline_evidence = baseline
        .get("evidence_sha256")
        .and_then(Value::as_str)
        .ok_or("baseline has no evidence_sha256")?;
    let mut evidence_view = baseline.clone();
    let evidence_object = evidence_view
        .as_object_mut()
        .ok_or("baseline report must be a JSON object")?;
    evidence_object.remove("evidence_sha256");
    evidence_object.remove("timing");
    let actual_evidence =
        sha256_bytes(&serde_json::to_vec(&evidence_view).map_err(|err| err.to_string())?);
    if actual_evidence != baseline_evidence {
        return Err("baseline report evidence_sha256 does not match its covered fields".into());
    }

    let baseline_report_sha256 = sha256_bytes(&bytes);
    let baseline_fingerprint = baseline
        .get("semantic_fingerprint")
        .and_then(Value::as_str)
        .ok_or("baseline has no semantic_fingerprint")?
        .to_string();
    let baseline_config_sha256 = baseline
        .get("config_sha256")
        .and_then(Value::as_str)
        .ok_or("baseline has no config_sha256")?;
    let baseline_version = baseline
        .get("dataset_version")
        .and_then(Value::as_str)
        .ok_or("baseline has no dataset_version")?;
    let baseline_selected = baseline
        .get("selected_episode_indices")
        .and_then(Value::as_array)
        .ok_or("baseline has no selected_episode_indices")?;
    let candidate_selected =
        serde_json::to_value(&report.selected_episode_indices).map_err(|err| err.to_string())?;
    let compatible = baseline_config_sha256 == report.config_sha256
        && baseline_version == report.dataset_version
        && candidate_selected == Value::Array(baseline_selected.clone());

    let changed_episode_indices = if compatible {
        let baseline_episodes = baseline
            .get("episodes")
            .and_then(Value::as_array)
            .ok_or("baseline has no episodes array")?;
        let hashes = baseline_episodes
            .iter()
            .filter_map(|episode| {
                Some((
                    episode.get("episode_index")?.as_u64()?,
                    episode.get("row_values_sha256")?.as_str()?.to_string(),
                ))
            })
            .collect::<BTreeMap<_, _>>();
        report
            .episodes
            .iter()
            .filter(|episode| {
                hashes.get(&episode.episode_index) != Some(&episode.row_values_sha256)
            })
            .map(|episode| episode.episode_index)
            .collect::<Vec<_>>()
    } else {
        Vec::new()
    };
    let semantic_matches = compatible && report.semantic_fingerprint == baseline_fingerprint;
    let (status, check_status, detail) = if !compatible {
        (
            "inconclusive",
            "inconclusive",
            "baseline was produced with a different config, dataset version, or selected episode set".to_string(),
        )
    } else if semantic_matches {
        (
            "pass",
            "pass",
            "selected numeric signals and declared schema match the approved report exactly"
                .to_string(),
        )
    } else {
        (
            "changed",
            "fail",
            format!("numeric signal content differs from the selected baseline for episodes {changed_episode_indices:?}; this is a baseline deviation, not proof of physical failure"),
        )
    };
    report
        .checks
        .retain(|check| check.name != "approved_baseline_comparison");
    report.checks.push(Check {
        name: "approved_baseline_comparison".into(),
        status: check_status.into(),
        affected: u64::from(status != "pass"),
        detail: detail.clone(),
    });
    report
        .checks
        .sort_by(|left, right| left.name.cmp(&right.name));
    report.baseline_comparison = Some(BaselineComparison {
        status: status.into(),
        baseline_report_sha256,
        baseline_evidence_sha256: baseline_evidence.into(),
        baseline_semantic_fingerprint: baseline_fingerprint,
        changed_episode_indices,
        detail,
    });
    report.evidence_sha256 = evidence_fingerprint(report)?;
    Ok(())
}

pub fn render_markdown(report: &Report) -> String {
    let mut text = format!(
        "# LeRobot v3 regression report\n\n- Dataset version: `{}`\n- Episodes in metadata: {}\n- Numeric episodes checked: {}\n- Semantic fingerprint: `{}`\n- Evidence SHA-256: `{}`\n- Camera alignment: not claimed\n- Physical measurement: no\n\n",
        report.dataset_version,
        report.episode_count,
        report.episodes.len(),
        report.semantic_fingerprint,
        report.evidence_sha256
    );
    for check in &report.checks {
        text.push_str(&format!(
            "- **{}** — {}: {}\n",
            check.status, check.name, check.detail
        ));
    }
    for episode in &report.episodes {
        text.push_str(&format!(
            "\n## Episode {}\n\nRows: {} / {}. Tasks: {}.\n\n",
            episode.episode_index,
            episode.row_count,
            episode.declared_length,
            episode.tasks.join(", ")
        ));
        for check in &episode.checks {
            text.push_str(&format!(
                "- **{}** — {}: {}\n",
                check.status, check.name, check.detail
            ));
        }
        for signal in &episode.signals {
            text.push_str(&format!(
                "- Signal `{}` unit={:?} null_rows={} non_finite={} components={:?}\n",
                signal.feature,
                signal.unit,
                signal.null_rows,
                signal.non_finite_values,
                signal.components
            ));
        }
    }
    text.push_str("\nThis is recording QA and regression evidence for the declared checks. It does not establish the correctness of the dataset, arbitrary physical failure detection, camera synchronization, safety, or conformity.\n");
    text
}

fn validate_config(config: &Config) -> Result<(), String> {
    if config.schema != CONFIG_SCHEMA {
        return Err(format!("config schema must be {CONFIG_SCHEMA}"));
    }
    if config.timestamp_semantics != "episode_relative_seconds" {
        return Err("timestamp_semantics must explicitly be episode_relative_seconds".into());
    }
    if config.timestamp_feature.trim().is_empty() {
        return Err("timestamp_feature must not be empty".into());
    }
    let mut seen = BTreeSet::new();
    for limit in &config.limits {
        if limit.feature.trim().is_empty() || limit.unit.trim().is_empty() {
            return Err("each numeric limit requires a feature and explicit unit".into());
        }
        if limit.min.is_none() && limit.max.is_none() {
            return Err(format!(
                "numeric limit for {} requires min or max",
                limit.feature
            ));
        }
        if limit.min.is_some_and(|value| !value.is_finite())
            || limit.max.is_some_and(|value| !value.is_finite())
            || matches!((limit.min, limit.max), (Some(min), Some(max)) if min > max)
        {
            return Err(format!("numeric limit for {} is invalid", limit.feature));
        }
        if !seen.insert((
            limit.feature.clone(),
            limit.component_index,
            limit.requirement_id.clone(),
        )) {
            return Err(format!(
                "duplicate numeric limit for {} component {}",
                limit.feature, limit.component_index
            ));
        }
    }
    if config.episodes.iter().collect::<BTreeSet<_>>().len() != config.episodes.len() {
        return Err("episodes contains duplicate indices".into());
    }
    Ok(())
}

fn configured_numeric_features(config: &Config) -> BTreeSet<String> {
    let mut features = config
        .required_features
        .iter()
        .cloned()
        .collect::<BTreeSet<_>>();
    features.insert(config.timestamp_feature.clone());
    features.extend(config.limits.iter().map(|limit| limit.feature.clone()));
    features
}

fn read_episode_metadata(path: &Path) -> Result<Vec<EpisodeMeta>, String> {
    let required = [
        "episode_index",
        "length",
        "dataset_from_index",
        "dataset_to_index",
        "data/chunk_index",
        "data/file_index",
    ];
    let optional = ["tasks"];
    let batch = read_projected(path, &required, &optional)?;
    let schema = batch
        .first()
        .ok_or_else(|| format!("{} has no episode rows", path.display()))?
        .schema();
    for name in required {
        if schema.index_of(name).is_err() {
            return Err(format!(
                "{} is missing required metadata column {name}",
                path.display()
            ));
        }
    }
    let mut episodes = Vec::new();
    for batch in batch {
        for row in 0..batch.num_rows() {
            let get_u64 = |name: &str| -> Result<u64, String> {
                let array = batch
                    .column_by_name(name)
                    .ok_or_else(|| format!("{} is missing {name}", path.display()))?;
                unsigned_integer(array.as_ref(), row)
                    .ok_or_else(|| format!("{} row {row} has invalid {name}", path.display()))
            };
            let tasks = batch
                .column_by_name("tasks")
                .map(|array| string_list_row(array.as_ref(), row))
                .transpose()?
                .unwrap_or_default();
            episodes.push(EpisodeMeta {
                episode_index: get_u64("episode_index")?,
                tasks,
                length: get_u64("length")?,
                from: get_u64("dataset_from_index")?,
                to: get_u64("dataset_to_index")?,
                chunk: get_u64("data/chunk_index")?,
                file: get_u64("data/file_index")?,
            });
        }
    }
    Ok(episodes)
}

fn read_numeric_shard(
    path: &Path,
    configured_features: &BTreeSet<String>,
    outcome_features: &BTreeSet<String>,
    timestamp_feature: &str,
    expected_ranges: &BTreeMap<u64, (u64, u64)>,
    accumulators: &mut BTreeMap<u64, EpisodeAccumulator>,
) -> Result<ShardScan, String> {
    let mut wanted = configured_features.clone();
    wanted.extend(outcome_features.iter().cloned());
    wanted.insert(timestamp_feature.into());
    wanted.insert("episode_index".into());
    wanted.insert("index".into());
    let builder = ParquetRecordBatchReaderBuilder::try_new(
        File::open(path).map_err(|err| format!("cannot open {}: {err}", path.display()))?,
    )
    .map_err(|err| format!("cannot read Parquet metadata in {}: {err}", path.display()))?;
    let available = builder
        .schema()
        .fields()
        .iter()
        .map(|field| field.name().clone())
        .collect::<BTreeSet<_>>();
    let tracked_features = configured_features
        .union(outcome_features)
        .cloned()
        .collect::<BTreeSet<_>>();
    let missing_features = tracked_features
        .difference(&available)
        .cloned()
        .collect::<BTreeSet<_>>();
    let columns = wanted
        .intersection(&available)
        .map(String::as_str)
        .collect::<Vec<_>>();
    if columns.is_empty() {
        return Err(format!(
            "{} contains none of the configured numeric columns",
            path.display()
        ));
    }
    let total_row_groups = builder.metadata().num_row_groups();
    let projection = ProjectionMask::columns(builder.parquet_schema(), columns);
    let mut reader = builder
        .with_projection(projection)
        .with_batch_size(4096)
        .build()
        .map_err(|err| {
            format!(
                "cannot build projected reader for {}: {err}",
                path.display()
            )
        })?;
    let expected = expected_ranges.keys().copied().collect::<BTreeSet<_>>();
    let relevant_features = configured_features
        .iter()
        .filter(|name| name.as_str() != "episode_index" && name.as_str() != "index")
        .cloned()
        .collect::<Vec<_>>();
    let relevant_outcomes = outcome_features.iter().cloned().collect::<Vec<_>>();
    while let Some(batch) = reader.next() {
        let batch = batch.map_err(|err| format!("cannot decode {}: {err}", path.display()))?;
        let ep_column = batch.column_by_name("episode_index");
        let index_column = batch.column_by_name("index");
        let timestamp_column = batch.column_by_name(timestamp_feature);
        for row in 0..batch.num_rows() {
            let row_episode = ep_column.and_then(|array| unsigned_integer(array.as_ref(), row));
            let Some(episode_index) = row_episode.filter(|value| expected.contains(value)) else {
                continue;
            };
            let accumulator = accumulators
                .get_mut(&episode_index)
                .expect("episode accumulator exists");
            accumulator.row_count += 1;
            let (expected_from, _) = expected_ranges[&episode_index];
            if let Some(array) = index_column {
                if let Some(index) = unsigned_integer(array.as_ref(), row) {
                    if index != expected_from.saturating_add(accumulator.row_count - 1) {
                        accumulator.indices_valid = false;
                    }
                    accumulator.semantic.update(index.to_le_bytes());
                } else {
                    accumulator.indices_valid = false;
                    accumulator.semantic.update([0xfd]);
                }
            } else {
                accumulator.indices_valid = false;
                accumulator.semantic.update([0xfc]);
            }
            let timestamp = timestamp_column
                .map(|array| numeric_row(array.as_ref(), row))
                .transpose()?
                .flatten()
                .and_then(|values| values.first().copied())
                .filter(|value| value.is_finite());
            accumulator.timestamp_count += 1;
            if let Some(stamp) = timestamp {
                if accumulator.last_timestamp.is_some_and(|last| stamp <= last) {
                    accumulator.timestamp_order_valid = false;
                }
                accumulator.last_timestamp = Some(stamp);
            } else {
                accumulator.timestamp_order_valid = false;
            }
            accumulator.semantic.update(episode_index.to_le_bytes());
            accumulator
                .semantic
                .update((accumulator.row_count - 1).to_le_bytes());
            accumulator
                .semantic
                .update(timestamp.unwrap_or(f64::NAN).to_bits().to_le_bytes());
            for feature in &relevant_features {
                accumulator
                    .semantic
                    .update((feature.len() as u64).to_le_bytes());
                accumulator.semantic.update(feature.as_bytes());
                let Some(array) = batch.column_by_name(feature) else {
                    accumulator.semantic.update([0xff]);
                    continue;
                };
                let values = numeric_row(array.as_ref(), row)?;
                match values {
                    Some(values) => {
                        accumulator
                            .semantic
                            .update((values.len() as u64).to_le_bytes());
                        let stats = accumulator.features.entry(feature.clone()).or_default();
                        if stats.components.is_empty() {
                            stats
                                .components
                                .resize_with(values.len(), ComponentAccumulator::default);
                        } else if stats.components.len() != values.len() {
                            stats.shape_errors += 1;
                        }
                        for (index, value) in values.iter().enumerate() {
                            accumulator.semantic.update(value.to_bits().to_le_bytes());
                            if value.is_finite() {
                                if let Some(component) = stats.components.get_mut(index) {
                                    component.add(*value);
                                }
                            } else {
                                stats.non_finite += 1;
                            }
                        }
                    }
                    None => {
                        accumulator.semantic.update([0xfe]);
                        accumulator
                            .features
                            .entry(feature.clone())
                            .or_default()
                            .null_rows += 1;
                    }
                }
            }
            for feature in &relevant_outcomes {
                accumulator
                    .semantic
                    .update((feature.len() as u64).to_le_bytes());
                accumulator.semantic.update(feature.as_bytes());
                let Some(array) = batch.column_by_name(feature) else {
                    accumulator.semantic.update([0xfb]);
                    continue;
                };
                match outcome_label_value(array.as_ref(), row)? {
                    Some(value) => {
                        accumulator
                            .semantic
                            .update((value.len() as u64).to_le_bytes());
                        accumulator.semantic.update(value.as_bytes());
                        *accumulator
                            .outcome_labels
                            .entry(feature.clone())
                            .or_default()
                            .value_counts
                            .entry(value)
                            .or_default() += 1;
                    }
                    None => {
                        accumulator.semantic.update([0xfa]);
                        accumulator
                            .outcome_labels
                            .entry(feature.clone())
                            .or_default()
                            .null_rows += 1;
                    }
                }
            }
        }
    }
    Ok(ShardScan {
        total: total_row_groups,
        selected: total_row_groups,
        pushdown_used: false,
        missing_features,
    })
}

struct ShardScan {
    total: usize,
    selected: usize,
    pushdown_used: bool,
    missing_features: BTreeSet<String>,
}

fn read_projected(
    path: &Path,
    required: &[&str],
    optional: &[&str],
) -> Result<Vec<arrow_array::RecordBatch>, String> {
    let builder = ParquetRecordBatchReaderBuilder::try_new(
        File::open(path).map_err(|err| format!("cannot open {}: {err}", path.display()))?,
    )
    .map_err(|err| format!("cannot read Parquet metadata in {}: {err}", path.display()))?;
    for name in required {
        if builder.schema().index_of(name).is_err() {
            return Err(format!(
                "{} is missing required column {name}",
                path.display()
            ));
        }
    }
    let names = required
        .iter()
        .chain(optional.iter())
        .copied()
        .collect::<BTreeSet<_>>();
    let projection = ProjectionMask::columns(builder.parquet_schema(), names.iter().copied());
    let reader = builder
        .with_projection(projection)
        .with_batch_size(4096)
        .build()
        .map_err(|err| {
            format!(
                "cannot build projected reader for {}: {err}",
                path.display()
            )
        })?;
    reader
        .collect::<Result<Vec<_>, _>>()
        .map_err(|err| format!("cannot decode {}: {err}", path.display()))
}

fn numeric_row(array: &dyn Array, row: usize) -> Result<Option<Vec<f64>>, String> {
    if array.is_null(row) {
        return Ok(None);
    }
    match array.data_type() {
        DataType::Float32 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Float32Type>()
            .value(row) as f64])),
        DataType::Float64 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Float64Type>()
            .value(row)])),
        DataType::Float16 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Float16Type>()
            .value(row)
            .to_f64()])),
        DataType::Int8 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Int8Type>()
            .value(row) as f64])),
        DataType::Int16 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Int16Type>()
            .value(row) as f64])),
        DataType::Int32 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Int32Type>()
            .value(row) as f64])),
        DataType::Int64 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::Int64Type>()
            .value(row) as f64])),
        DataType::UInt8 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::UInt8Type>()
            .value(row) as f64])),
        DataType::UInt16 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::UInt16Type>()
            .value(row) as f64])),
        DataType::UInt32 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::UInt32Type>()
            .value(row) as f64])),
        DataType::UInt64 => Ok(Some(vec![array
            .as_primitive::<arrow_array::types::UInt64Type>()
            .value(row) as f64])),
        DataType::FixedSizeList(_, _) => {
            let array = array
                .as_any()
                .downcast_ref::<FixedSizeListArray>()
                .ok_or("invalid fixed-size-list array")?;
            numeric_array_values(array.value(row).as_ref())
        }
        DataType::List(_) => {
            let array = array
                .as_any()
                .downcast_ref::<ListArray>()
                .ok_or("invalid list array")?;
            numeric_array_values(array.value(row).as_ref())
        }
        DataType::LargeList(_) => {
            let array = array
                .as_any()
                .downcast_ref::<LargeListArray>()
                .ok_or("invalid large-list array")?;
            numeric_array_values(array.value(row).as_ref())
        }
        actual => Err(format!("unsupported numeric data type {actual:?}")),
    }
}

fn numeric_array_values(array: &dyn Array) -> Result<Option<Vec<f64>>, String> {
    let mut values = Vec::with_capacity(array.len());
    for row in 0..array.len() {
        match numeric_row(array, row)? {
            Some(value) if value.len() == 1 => values.push(value[0]),
            Some(_) => {
                return Err(
                    "nested numeric arrays deeper than one dimension are unsupported".into(),
                )
            }
            None => values.push(f64::NAN),
        }
    }
    Ok(Some(values))
}

fn string_list_row(array: &dyn Array, row: usize) -> Result<Vec<String>, String> {
    if array.is_null(row) {
        return Ok(Vec::new());
    }
    let values: arrow_array::ArrayRef = match array.data_type() {
        DataType::List(_) => array
            .as_any()
            .downcast_ref::<ListArray>()
            .ok_or("invalid task list")?
            .value(row),
        DataType::LargeList(_) => array
            .as_any()
            .downcast_ref::<LargeListArray>()
            .ok_or("invalid task list")?
            .value(row),
        actual => return Err(format!("tasks has unsupported type {actual:?}")),
    };
    if let Some(values) = values.as_any().downcast_ref::<arrow_array::StringArray>() {
        Ok((0..values.len())
            .filter(|index| !values.is_null(*index))
            .map(|index| values.value(index).to_string())
            .collect())
    } else if let Some(values) = values
        .as_any()
        .downcast_ref::<arrow_array::LargeStringArray>()
    {
        Ok((0..values.len())
            .filter(|index| !values.is_null(*index))
            .map(|index| values.value(index).to_string())
            .collect())
    } else {
        Err("tasks list values are not UTF-8 strings".into())
    }
}

fn check_episode_metadata(
    episodes: &[EpisodeMeta],
    total_episodes: Option<u64>,
    total_frames: Option<u64>,
) -> Vec<String> {
    let mut issues = Vec::new();
    if let Some(total) = total_episodes {
        if episodes.len() as u64 != total {
            issues.push(format!(
                "metadata has {} episode rows but info.json declares {total}",
                episodes.len()
            ));
        }
    }
    let mut expected_from = 0u64;
    for (expected_index, episode) in episodes.iter().enumerate() {
        if episode.episode_index != expected_index as u64 {
            issues.push(format!(
                "expected episode_index {expected_index}, found {}",
                episode.episode_index
            ));
        }
        if episode.to < episode.from || episode.to - episode.from != episode.length {
            issues.push(format!(
                "episode {} has inconsistent row range [{}, {}) for length {}",
                episode.episode_index, episode.from, episode.to, episode.length
            ));
        }
        if episode.from != expected_from {
            issues.push(format!(
                "episode {} begins at {}, expected contiguous global row {}",
                episode.episode_index, episode.from, expected_from
            ));
        }
        expected_from = episode.to;
    }
    if let Some(total) = total_frames {
        if expected_from != total {
            issues.push(format!("episode row ranges end at {expected_from}, info.json declares total_frames={total}"));
        }
    }
    issues.sort();
    issues.dedup();
    issues
}

fn duplicate_episode_indices(episodes: &[EpisodeMeta]) -> Vec<u64> {
    let mut seen = BTreeSet::new();
    let mut duplicates = BTreeSet::new();
    for episode in episodes {
        if !seen.insert(episode.episode_index) {
            duplicates.insert(episode.episode_index);
        }
    }
    duplicates.into_iter().collect()
}

fn collect_parquet(root: &Path) -> Result<Vec<PathBuf>, String> {
    let mut paths = Vec::new();
    if !root.is_dir() {
        return Err(format!("{} does not exist", root.display()));
    }
    collect_files(root, &mut paths)?;
    paths.retain(|path| {
        path.extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("parquet"))
    });
    paths.sort();
    Ok(paths)
}

fn collect_files(root: &Path, output: &mut Vec<PathBuf>) -> Result<(), String> {
    for entry in
        fs::read_dir(root).map_err(|err| format!("cannot list {}: {err}", root.display()))?
    {
        let entry = entry.map_err(|err| format!("cannot read directory entry: {err}"))?;
        let path = entry.path();
        if path.is_dir() {
            collect_files(&path, output)?;
        } else if path.is_file() {
            output.push(path);
        }
    }
    Ok(())
}

fn source_file(dataset: &Path, path: &Path) -> Result<SourceFile, String> {
    let bytes = fs::metadata(path)
        .map_err(|err| format!("cannot stat {}: {err}", path.display()))?
        .len();
    Ok(SourceFile {
        path: path
            .strip_prefix(dataset)
            .unwrap_or(path)
            .to_string_lossy()
            .replace('\\', "/"),
        sha256: sha256_file(path)?,
        bytes,
    })
}

fn format_data_path(template: &str, chunk: u64, file: u64) -> Result<String, String> {
    let path = template
        .replace("{chunk_index:03d}", &format!("{chunk:03}"))
        .replace("{file_index:03d}", &format!("{file:03}"))
        .replace("{chunk_index}", &chunk.to_string())
        .replace("{file_index}", &file.to_string());
    if path.contains('{') || path.contains('}') {
        return Err(format!(
            "unsupported placeholder in LeRobot data_path template {template:?}"
        ));
    }
    Ok(path)
}

fn semantic_fingerprint(
    version: &str,
    config_sha256: &str,
    features: &BTreeSet<String>,
    checks: &[Check],
    episodes: &[EpisodeReport],
) -> String {
    let semantic = serde_json::json!({
        "schema": "realityos.lerobot_semantic_fingerprint/v1",
        "dataset_version": version,
        "config_sha256": config_sha256,
        "numeric_features": features,
        "checks": checks.iter().filter(|check| check.name != "approved_baseline_comparison").collect::<Vec<_>>(),
        "episodes": episodes.iter().map(|episode| serde_json::json!({
            "episode_index": episode.episode_index,
            "tasks": episode.tasks,
            "declared_length": episode.declared_length,
            "dataset_from_index": episode.dataset_from_index,
            "dataset_to_index": episode.dataset_to_index,
            "row_count": episode.row_count,
            "row_values_sha256": episode.row_values_sha256,
            "signals": episode.signals,
            "checks": episode.checks,
            "row_values_sha256": episode_row_fingerprint(episode),
        })).collect::<Vec<_>>(),
    });
    sha256_bytes(&serde_json::to_vec(&semantic).unwrap_or_default())
}

fn episode_row_fingerprint(episode: &EpisodeReport) -> String {
    episode.row_values_sha256.clone()
}

pub(crate) fn evidence_fingerprint(report: &Report) -> Result<String, String> {
    let mut view = serde_json::to_value(report).map_err(|err| err.to_string())?;
    if let Some(object) = view.as_object_mut() {
        object.remove("evidence_sha256");
        object.remove("timing");
    }
    let bytes = serde_json::to_vec(&view).map_err(|err| err.to_string())?;
    Ok(sha256_bytes(&bytes))
}

pub(crate) fn verify_evidence_fingerprint(report: &Report) -> Result<(), String> {
    let expected = evidence_fingerprint(report)?;
    if expected != report.evidence_sha256 {
        return Err(format!(
            "LeRobot report evidence_sha256 mismatch: expected {expected}, found {}",
            report.evidence_sha256
        ));
    }
    Ok(())
}

fn is_unsupported_modality(dtype: &str) -> bool {
    matches!(
        dtype.to_ascii_lowercase().as_str(),
        "video" | "image" | "audio"
    )
}

fn is_supported_numeric_dtype(dtype: &str) -> bool {
    matches!(
        dtype.to_ascii_lowercase().as_str(),
        "float16"
            | "float32"
            | "float64"
            | "int8"
            | "int16"
            | "int32"
            | "int64"
            | "uint8"
            | "uint16"
            | "uint32"
            | "uint64"
    )
}

fn is_supported_outcome_dtype(dtype: &str) -> bool {
    matches!(
        dtype.to_ascii_lowercase().as_str(),
        "bool" | "boolean" | "string"
    )
}

fn outcome_label_value(array: &dyn Array, row: usize) -> Result<Option<String>, String> {
    if array.is_null(row) {
        return Ok(None);
    }
    match array.data_type() {
        DataType::Boolean => Ok(Some(
            array
                .as_any()
                .downcast_ref::<arrow_array::BooleanArray>()
                .ok_or("invalid boolean outcome-label array")?
                .value(row)
                .to_string(),
        )),
        DataType::Utf8 => Ok(Some(
            array
                .as_any()
                .downcast_ref::<arrow_array::StringArray>()
                .ok_or("invalid string outcome-label array")?
                .value(row)
                .to_string(),
        )),
        DataType::LargeUtf8 => Ok(Some(
            array
                .as_any()
                .downcast_ref::<arrow_array::LargeStringArray>()
                .ok_or("invalid large-string outcome-label array")?
                .value(row)
                .to_string(),
        )),
        actual => Err(format!("unsupported outcome-label data type {actual:?}")),
    }
}

fn dataset_feature_unit(definition: &FeatureDefinition) -> Option<String> {
    let info = definition.extra.get("info")?.as_object()?;
    ["unit", "units", "depth_unit"]
        .iter()
        .find_map(|key| info.get(*key).and_then(Value::as_str))
        .map(str::to_string)
        .filter(|unit| !unit.trim().is_empty())
}

fn signal_unit(
    feature: &str,
    definition: &FeatureDefinition,
    config: &Config,
) -> (Option<String>, &'static str, bool) {
    let dataset = dataset_feature_unit(definition);
    let configured = config.feature_units.get(feature).cloned();
    match (dataset, configured) {
        (Some(dataset), Some(configured)) if dataset == configured => {
            (Some(dataset), "dataset_and_requirement", false)
        }
        (Some(_), Some(_)) => (None, "unit_conflict", true),
        (Some(dataset), None) => (Some(dataset), "dataset_metadata", false),
        (None, Some(configured)) => (Some(configured), "requirement_config", false),
        (None, None) => (None, "not_declared", false),
    }
}

fn deserialize_nullable_vec<'de, D, T>(deserializer: D) -> Result<Vec<T>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: Deserialize<'de>,
{
    Ok(Option::<Vec<T>>::deserialize(deserializer)?.unwrap_or_default())
}

fn unsigned_integer(array: &dyn Array, row: usize) -> Option<u64> {
    if array.is_null(row) {
        return None;
    }
    match array.data_type() {
        DataType::UInt8 => Some(u64::from(
            array
                .as_primitive::<arrow_array::types::UInt8Type>()
                .value(row),
        )),
        DataType::UInt16 => Some(u64::from(
            array
                .as_primitive::<arrow_array::types::UInt16Type>()
                .value(row),
        )),
        DataType::UInt32 => Some(u64::from(
            array
                .as_primitive::<arrow_array::types::UInt32Type>()
                .value(row),
        )),
        DataType::UInt64 => Some(
            array
                .as_primitive::<arrow_array::types::UInt64Type>()
                .value(row),
        ),
        DataType::Int8 => u64::try_from(
            array
                .as_primitive::<arrow_array::types::Int8Type>()
                .value(row),
        )
        .ok(),
        DataType::Int16 => u64::try_from(
            array
                .as_primitive::<arrow_array::types::Int16Type>()
                .value(row),
        )
        .ok(),
        DataType::Int32 => u64::try_from(
            array
                .as_primitive::<arrow_array::types::Int32Type>()
                .value(row),
        )
        .ok(),
        DataType::Int64 => u64::try_from(
            array
                .as_primitive::<arrow_array::types::Int64Type>()
                .value(row),
        )
        .ok(),
        _ => None,
    }
}

fn sha256_file(path: &Path) -> Result<String, String> {
    let mut file =
        File::open(path).map_err(|err| format!("cannot open {}: {err}", path.display()))?;
    let mut hasher = Sha256::new();
    let mut buffer = [0u8; 64 * 1024];
    loop {
        let read = file
            .read(&mut buffer)
            .map_err(|err| format!("cannot read {}: {err}", path.display()))?;
        if read == 0 {
            break;
        }
        hasher.update(&buffer[..read]);
    }
    Ok(hex::encode(hasher.finalize()))
}

fn sha256_bytes(bytes: &[u8]) -> String {
    hex::encode(Sha256::digest(bytes))
}

fn default_timestamp_feature() -> String {
    "timestamp".into()
}
