//! The virtio-balloon backend: the inflated PFN set, the `num_pages`
//! target the host changes, `actual` as the driver writes it, the
//! statistics buffer the driver keeps posted and the host consumes on
//! `request_balloon_stats`. Decodes with `pure_virtio::balloon::wire`.

use std::collections::BTreeSet;

use pure_sim::Bus;
use pure_virtio::balloon::wire::{STAT_LEN, Stat, config, pfn_at};

use crate::Chain;

/// Static virtio-balloon properties.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct BalloonConfig {
    /// Initial `num_pages` (the host's request).
    pub num_pages: u32,
}

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct BalloonState {
    /// `num_pages`: what the host wants.
    pub num_pages: u32,
    /// `actual`: what the driver last wrote.
    pub actual: u32,
    /// `poison_val`.
    pub poison_val: u32,
    /// Balloon PFNs the guest has given up.
    pub inflated: BTreeSet<u32>,
    /// Inflate requests.
    pub inflates: u64,
    /// Deflate requests.
    pub deflates: u64,
    /// PFNs in deflate requests that were not inflated (a driver bug).
    pub bad_deflates: u64,
    /// The last statistics the host collected.
    pub stats: Vec<Stat>,
    /// Statistics collections.
    pub stats_collected: u64,
}

impl BalloonState {
    pub(crate) fn new(cfg: &BalloonConfig) -> Self {
        Self {
            num_pages: cfg.num_pages,
            ..Self::default()
        }
    }

    pub(crate) fn reset(&mut self, cfg: &BalloonConfig) {
        let inflated = std::mem::take(&mut self.inflated);
        *self = Self::new(cfg);
        // A reset returns the pages to the guest.
        drop(inflated);
    }

    pub(crate) fn config_image(&self) -> Vec<u8> {
        let mut b = vec![0u8; config::LEN];
        b[0..4].copy_from_slice(&self.num_pages.to_le_bytes());
        b[4..8].copy_from_slice(&self.actual.to_le_bytes());
        b[12..16].copy_from_slice(&self.poison_val.to_le_bytes());
        b
    }

    pub(crate) fn config_write(&mut self, off: usize, value: u64) {
        match off {
            config::ACTUAL => self.actual = value as u32,
            config::POISON_VAL => self.poison_val = value as u32,
            _ => {}
        }
    }

    /// Handle an inflate or deflate chain.
    pub(crate) fn handle_pfns(&mut self, bus: &mut Bus, chain: &Chain, inflate: bool) -> u32 {
        let out = chain.out_bytes(bus);
        if inflate {
            self.inflates += 1;
        } else {
            self.deflates += 1;
        }
        for i in 0..out.len() / 4 {
            let pfn = pfn_at(&out[..], i);
            if inflate {
                self.inflated.insert(pfn);
            } else if !self.inflated.remove(&pfn) {
                self.bad_deflates += 1;
            }
        }
        0
    }

    /// Consume the statistics buffer the driver posted (the host asked for
    /// statistics).
    pub(crate) fn collect_stats(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let out = chain.out_bytes(bus);
        self.stats = (0..out.len() / STAT_LEN)
            .map(|i| Stat::decode_at(&out[..], i * STAT_LEN))
            .collect();
        self.stats_collected += 1;
        0
    }
}
