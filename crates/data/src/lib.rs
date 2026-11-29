//! Queryable event/data layer. Does not authorize motion.

pub mod event;
pub mod export_rail;
pub mod snapshot;
pub mod store;

pub use event::{DebugEvent, EventFilter, EventKind};
pub use export_rail::{judge_export_draft, ExportInvoiceDraft, ExportRailJudgment, ExportRoute};
pub use snapshot::SessionSnapshot;
pub use store::{DataError, EventStore};

pub const SCHEMA: &str = "realityos.data/1";
