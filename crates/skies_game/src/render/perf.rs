//! Minimal frame-section profiler hooks (no-op stubs kept so `gpu.rs` matches Cozy Rally's).
#[derive(Clone, Copy, Debug)]
pub enum Sec {
    Shadow,
    Scene,
    Post,
}

pub fn begin(_s: Sec) {}
pub fn end(_s: Sec) {}
pub fn gpu_begin(_i: usize) {}
pub fn gpu_end(_i: usize) {}
pub fn count_draw(_indices: i32, _shadow: bool) {}
pub fn count_upload(_bytes: usize) {}
