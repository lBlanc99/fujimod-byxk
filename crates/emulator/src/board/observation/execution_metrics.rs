//! Cumulative host-side instruction and callback counters for performance reports.
use super::super::Board;
use fujimod_emulator_cpu::Model;
use serde_json::{Value, json};
use std::{collections::BTreeMap, time::Duration};

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct RegisterAccessKey {
    pub core: usize,
    pub address: u64,
    pub write: bool,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RegisterAccessTotals {
    pub calls: u64,
    pub service_samples: u64,
    pub sampled_service_ns: u64,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct PublishedFastReadMappingKey {
    pub core: usize,
    pub mapping_base: u64,
}

#[derive(Clone, Debug, Default)]
pub struct RegisterAccessSnapshot {
    pub service_sampling_denominator: u64,
    pub totals: BTreeMap<RegisterAccessKey, RegisterAccessTotals>,
    pub published_fast_read_hits: BTreeMap<PublishedFastReadMappingKey, u64>,
}

/// A processor's ordered slices outside interactive windows, and the host time
/// from preparing each to its end.
///
/// A slice can be shorter than reading the host clock, so only the first
/// `EXACT` slices are all measured, each counting for itself: a short run has
/// no estimate in it, and the slow first slices (translation, cold caches) are
/// not scaled. After them one slice in `SAMPLED` is measured and counts for
/// that many.
#[derive(Clone, Copy, Debug, Default)]
pub(in crate::board) struct OrderedSlices {
    pub slices: u64,
    pub measured: u64,
    pub host_ns: u128,
}

impl OrderedSlices {
    /// A prime, so slices that come in a fixed rotation are all measured in
    /// turn.
    const SAMPLED: u64 = 61;
    /// Long enough that the last sample, which counts for slices that may
    /// not have run yet, is at most about a tenth of the slices.
    const EXACT: u64 = 10 * Self::SAMPLED;

    /// Whether the next slice is to be measured.
    pub fn measures_next(&self) -> bool {
        self.slices < Self::EXACT || self.slices.is_multiple_of(Self::SAMPLED)
    }
    /// The next slice ended, after `elapsed` if it was measured.
    pub fn completed(&mut self, elapsed: Option<Duration>) {
        if let Some(elapsed) = elapsed {
            let slices = if self.slices < Self::EXACT {
                1
            } else {
                Self::SAMPLED
            };
            self.measured += 1;
            self.host_ns += elapsed.as_nanos() * u128::from(slices);
        }
        self.slices += 1;
    }
}

impl Board {
    /// Cumulative execution observations, separate from modeled board state.
    ///
    /// In `ordered_slices_by_core`, `host_duration_ns` covers all `slices` but
    /// is estimated from the `measured_slices` among them (`OrderedSlices`),
    /// and is null while there are none.
    pub fn execution_metrics(&self) -> Value {
        let state = self.state.borrow();
        let cortex_m4_by_core = self
            .cpus
            .iter()
            .enumerate()
            .filter(|(_, cpu)| cpu.model() == Model::CortexM4)
            .map(|(core, _)| {
                let blocks = state.blocks.get(core).and_then(Option::as_ref);
                let mut row = json!({
                    "core": core,
                    "inline_instructions": blocks.map_or(0, |blocks| blocks.inline.entries),
                    "callbacks": {
                        "instruction": blocks.map_or(0, |blocks| blocks.instruction_callbacks),
                        "block": blocks.map_or(0, |blocks| blocks.block_callbacks),
                        "restart": blocks.map_or(0, |blocks| blocks.restart_callbacks),
                        "store": blocks.map_or(0, |blocks| blocks.store_callbacks),
                        "mmio": blocks.map_or(0, |blocks| blocks.mmio_callbacks),
                    },
                });
                if let Some(counters) = state
                    .store_observer
                    .as_ref()
                    .and_then(|counters| counters.get(core))
                {
                    row.as_object_mut()
                        .expect("M4 metrics row is a JSON object")
                        .insert("store_observer".into(), counters.json());
                }
                if let Some(statistics) = &state.callback_service_time {
                    row.as_object_mut()
                        .expect("M4 metrics row is a JSON object")
                        .insert(
                            "callback_service_time".into(),
                            super::super::callback_timing::json(statistics, core),
                        );
                }
                row
            })
            .collect::<Vec<_>>();
        let ordered_by_core = self
            .ordered_slices
            .borrow()
            .iter()
            .enumerate()
            .map(|(core, row)| {
                json!({
                    "core": core,
                    "slices": row.slices,
                    "measured_slices": row.measured,
                    "host_duration_ns": (row.measured != 0).then_some(row.host_ns),
                })
            })
            .collect::<Vec<_>>();
        json!({
            "interactive_host_duration_ns": self.interactive_host_duration_ns.get(),
            "interactive_windows": self.interactive_windows.get(),
            "ordered_slices_by_core": ordered_by_core,
            "cortex_m4_by_core": cortex_m4_by_core,
        })
    }

    /// Exact cumulative access totals, enabled only by the access histogram diagnostic.
    pub fn register_access_snapshot(&self) -> Option<RegisterAccessSnapshot> {
        let mut totals = BTreeMap::new();
        for (core, address, write, calls, service_samples, sampled_service_ns) in
            super::super::access_histogram::snapshot(self.access_histogram.as_ref()?)
        {
            totals.insert(
                RegisterAccessKey {
                    core,
                    address,
                    write,
                },
                RegisterAccessTotals {
                    calls,
                    service_samples,
                    sampled_service_ns,
                },
            );
        }
        let mut published_fast_read_hits = BTreeMap::new();
        for binding in &self.bindings {
            let hits = binding.published_hits.get();
            if hits != 0 {
                *published_fast_read_hits
                    .entry(PublishedFastReadMappingKey {
                        core: binding.core,
                        mapping_base: binding.base,
                    })
                    .or_default() += hits;
            }
        }
        Some(RegisterAccessSnapshot {
            service_sampling_denominator:
                super::super::access_histogram::SERVICE_TIME_SAMPLE_DENOMINATOR,
            totals,
            published_fast_read_hits,
        })
    }
}
