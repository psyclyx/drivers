//! Host Target Transport statistics.
//!
//! linux: ath10k/htt_tx.c ath10k_htt_h2t_stats_req,
//! qcacld-3.0/core/dp/htt/{htt_h2t.c,htt_t2h.c,htt_fw_stats.c}
//! and fw-api/fw/{htt.h,htt_stats.h,htt_ppdu_stats.h}.
//!
//! The caller chooses unique cookies and keeps them live until the
//! matching reports complete. Submit synchronously with [`super::Data::statistics`].
//! Forward confirmations received during management waits through
//! [`super::Data::process`]. [`Collector`] accepts interleaved pages.
//! Packet and PPDU telemetry have no cookie and are pushed asynchronously.
mod reply;
mod tlv;
use super::{Controller, Data, Result, Service, State, Unsupported, Version};
use crate::{Invalid, error::STATE};
use hw::{Barrier, DmaBuffer, Mmio};
pub use reply::{Block, Collector, Confirmation, Extended, Status};
pub use tlv::{Element, Elements, Log, Ppdu, Tx};

/// Bit positions in the legacy upload and reset masks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Counter {
    /// Most common TX and RX path counters.
    Radio = 0,
    /// Reordering, queue and error counters.
    Reorder = 1,
    /// RX rate distribution.
    RxRates = 2,
    /// TX PPDU history.
    Ppdu = 3,
    /// TX rate distribution.
    TxRates = 4,
    /// TID queues.
    Queues = 5,
    /// Beamforming.
    Beamforming = 6,
    /// Sounding.
    Sounding = 7,
    /// Error distribution.
    Errors = 8,
    /// Internally generated transmissions.
    Internal = 9,
    /// Multi-user operations.
    MultiUser = 10,
    /// Short inter-frame space responses.
    Sifs = 11,
    /// Remote RX buffers.
    Remote = 12,
    /// Second-generation RX rate distribution.
    RxRatesV2 = 13,
    /// Second-generation TX rate distribution.
    TxRatesV2 = 14,
    /// Null data packet announcements.
    Ndpa = 15,
}
impl Counter {
    /// Include this item in the corresponding request field.
    #[must_use]
    pub const fn bit(self) -> u16 {
        1 << self as u8
    }
}
/// Selected read-only extended counter families.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Family {
    /// TX path.
    Tx = 1,
    /// RX path.
    Rx = 2,
    /// TX hardware queues.
    Hardware = 3,
    /// TX scheduler.
    Scheduler = 4,
    /// Hardware errors.
    Errors = 5,
    /// TX queue manager.
    Queues = 6,
    /// TX data engine.
    Engine = 8,
    /// TX rate distribution.
    TxRates = 9,
    /// RX rate distribution.
    RxRates = 10,
    /// Self-generated TX.
    Internal = 12,
    /// Multi-user TX.
    MultiUser = 17,
}
/// HTT counter request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Query {
    /// Legacy STATS_REQ. A reset-only request can complete without a
    /// response. Use [`Counter::bit`] to construct both masks.
    Counters {
        /// Statistics to return.
        upload: u16,
        /// Statistics to reset.
        clear: u16,
        /// Optional TX PPDU history configuration, MPDU byte,
        /// MPDU MSDU-count and MSDU byte field widths.
        history: Option<[u8; 3]>,
        /// Opaque request identifier.
        cookie: u64,
    },
    /// EXT_STATS_REQ on HTT 3.36 and newer.
    Extended {
        /// SOC bit 0, radio bits 1 through 7.
        radios: u8,
        /// Requested family.
        family: Family,
        /// Queue mask for Hardware and Scheduler, zero for other families.
        queues: u32,
        /// Opaque request identifier.
        cookie: u64,
    },
    /// PPDU_STATS_CFG on HTT 3.42 and newer.
    Ppdu {
        /// SOC bit 0, radio bits 1 through 7.
        radios: u8,
        /// Selected TLV tags in htt_ppdu_stats.h. Zero disables delivery.
        tags: u16,
    },
}
impl Query {
    /// Encode one request into caller storage and report bytes used.
    pub fn encode(self, version: Version, out: &mut [u8; 32]) -> Result<usize> {
        if !version.supported() {
            return Err(Unsupported::Version.into());
        }
        out.fill(0);
        match self {
            Self::Counters {
                upload,
                clear,
                history,
                cookie,
            } => {
                if upload | clear == 0 && history.is_none() {
                    return Err(Invalid::Parameter.into());
                }
                out[0] = 3;
                out[1..3].copy_from_slice(&upload.to_le_bytes());
                out[5..7].copy_from_slice(&clear.to_le_bytes());
                if let Some(cfg) = history {
                    out[8..11].copy_from_slice(&cfg);
                    out[11] = Counter::Ppdu as u8;
                } else {
                    out[11] = 0xff;
                }
                out[12..20].copy_from_slice(&cookie.to_le_bytes());
                Ok(20)
            }
            Self::Extended {
                radios,
                family,
                queues,
                cookie,
            } => {
                if version.major != 3 || version.minor < 36 {
                    return Err(Unsupported::Version.into());
                }
                if radios == 0
                    || queues != 0 && !matches!(family, Family::Hardware | Family::Scheduler)
                {
                    return Err(Invalid::Parameter.into());
                }
                out[0] = 0x10;
                out[1] = radios;
                out[2] = family as u8;
                out[4..8].copy_from_slice(&queues.to_le_bytes());
                out[24..32].copy_from_slice(&cookie.to_le_bytes());
                Ok(32)
            }
            Self::Ppdu { radios, tags } => {
                if version.major != 3 || version.minor < 42 {
                    return Err(Unsupported::Version.into());
                }
                if radios == 0 {
                    return Err(Invalid::Parameter.into());
                }
                out[0] = 0x11;
                out[1] = radios;
                out[2..4].copy_from_slice(&tags.to_le_bytes());
                Ok(4)
            }
        }
    }
}
impl<D: DmaBuffer, const N: usize> Data<D, N> {
    /// Submit a query on CE4 without blocking. Retry a busy engine only
    /// after making progress through transport polling.
    pub fn statistics<M: Mmio>(
        &self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        query: Query,
    ) -> Result<()> {
        if !self.active() || c.state() != State::Running {
            return Err(STATE);
        }
        let mut out = [0; 32];
        let n = query.encode(self.version().ok_or(STATE)?, &mut out)?;
        c.send(h, Service::Htt, &out[..n])
    }
}
