//! Rendering: miniquad pipelines adapted from Cozy Rally (lit + fogged + shadowed vertex-colour
//! world shader, sky, water, bloom / grading post-processing). Shared infrastructure: not every
//! helper is used yet.
#![allow(dead_code)]
pub mod debug;
#[allow(unused_imports)]
pub use debug::debug_skip;
pub mod dynres;
pub mod gpu;
pub mod mesh;
pub mod perf;
pub mod post;
pub mod quality;
pub mod shaders;
pub mod shadow;

pub use quality::Quality;
use std::sync::OnceLock;

static ENV_QUALITY: OnceLock<Quality> = OnceLock::new();

/// Render quality: `SKIES_QUALITY=low|medium|high` (default high).
pub fn quality() -> Quality {
    *ENV_QUALITY.get_or_init(|| match std::env::var("SKIES_QUALITY").ok().map(|s| s.to_ascii_lowercase()).as_deref() {
        Some("low") | Some("0") => Quality::Low,
        Some("medium") | Some("1") => Quality::Medium,
        _ => Quality::High,
    })
}
