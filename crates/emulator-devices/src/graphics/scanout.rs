//! A captured output image. Publication and archival naming belong to the host.
use std::collections::BTreeSet;
use std::sync::{Arc, Mutex};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub output: usize,
    /// Deterministic image-change sequence from the modeled output.
    pub sequence: u64,
    pub width: u32,
    pub height: u32,
    pub rgba: Arc<[u8]>,
}

/// Host-side picture demand, shared by a board and every host its devices run
/// under. A display copies rows, composites and publishes only while its
/// output is requested; delivering the frame clears that request.
///
/// This is host state: no checkpoint, fingerprint or keyframe holds it.
#[derive(Clone, Default)]
pub struct ScanoutDemand {
    state: Arc<Mutex<Demand>>,
}

#[derive(Default)]
struct Demand {
    outputs: BTreeSet<usize>,
    any: bool,
}

impl ScanoutDemand {
    /// Request the next presented frame of `output`.
    pub fn request(&self, output: usize) {
        if let Ok(mut state) = self.state.lock() {
            state.outputs.insert(output);
        }
    }

    /// Request the next frame of whichever output presents first.
    pub fn request_any(&self) {
        if let Ok(mut state) = self.state.lock() {
            state.any = true;
        }
    }

    /// Whether a consumer waits for `output`'s next presented frame.
    pub fn requested(&self, output: usize) -> bool {
        self.state
            .lock()
            .map(|state| state.any || state.outputs.contains(&output))
            .unwrap_or(false)
    }

    /// A frame was delivered for `output`, satisfying its request.
    pub fn clear(&self, output: usize) {
        if let Ok(mut state) = self.state.lock() {
            state.outputs.remove(&output);
            state.any = false;
        }
    }
}
