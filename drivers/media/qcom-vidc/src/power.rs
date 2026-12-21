//! AR50 load estimates and the embedding's resource contract.
//!
//! Frequency accounting follows `calc_freq_ar50_lt`. Bandwidth uses
//! the frame, search-window, reference, line-buffer and bitstream terms
//! in `msm_vidc_bus_ar50lite.c`. Keep byte precision until rounding up
//! to MB/s at the end.
use crate::{Fault, Invalid, Result, Settings, Setup};
use core::{future::Future, time::Duration};
use hw::{Kind, Sleep, wait};
use video::Codec;

/// Aggregate unrounded throughput for active sessions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Demand {
    /// Core cycles per second.
    pub cycles: u64,
    /// DRAM bytes per second.
    pub bandwidth: u64,
    /// 16×16 macroblocks per second.
    pub blocks: u64,
    /// Combined 16×16 blocks per frame across concurrent streams.
    pub frame: u32,
}

/// Absolute power vote. A zero vote relinquishes the resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Vote {
    /// Selected clock in Hz.
    pub hz: u64,
    /// Memory traffic in bytes per second.
    pub bandwidth: u64,
}

/// Caller-supplied operating points and interconnect allowance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy<'a> {
    /// Strictly increasing, nonzero clock rates in Hz.
    pub rates: &'a [u64],
    /// Maximum sustainable DRAM bytes per second. Also used at startup.
    pub peak: u64,
}

impl Policy<'_> {
    /// Maximum vote for power-on and admission checks.
    pub fn maximum(self) -> Result<Vote> {
        if self.rates.is_empty()
            || self.rates[0] == 0
            || self.rates.windows(2).any(|p| p[0] >= p[1])
            || self.peak == 0
        {
            return Err(Invalid::Rate.into());
        }
        Ok(Vote {
            hz: self.rates[self.rates.len() - 1],
            bandwidth: self.peak,
        })
    }
    /// Smallest available clock at or above the request.
    pub fn select(self, demand: Demand) -> Result<Vote> {
        let max = self.maximum()?;
        if demand.blocks > 489_600 || demand.frame > 65_280 || demand.bandwidth > max.bandwidth {
            return Err(Invalid::Rate.into());
        }
        let hz = self
            .rates
            .iter()
            .find(|hz| **hz >= demand.cycles)
            .copied()
            .ok_or(Invalid::Rate)?;
        Ok(Vote {
            hz,
            bandwidth: demand.bandwidth,
        })
    }
}
impl Demand {
    /// AR50 single-pipe estimate. For decoders supply the largest recent
    /// bitstream packet in bytes, or zero for a nominal 20-Mbit/s stream.
    pub fn stream(s: Setup, packet: u32) -> Result<Self> {
        s.check()?;
        let rate = s.operating_rate();
        let fps = u64::from(rate.frames().div_ceil(rate.seconds()));
        let blocks = rate.units(s.size, 16).map_err(Invalid::Video)?;
        let (vpp, bitrate) = match s.settings {
            Settings::Decode(_) => (
                440,
                if packet == 0 {
                    20_000_000
                } else {
                    u64::from(packet) * 8 * fps
                },
            ),
            Settings::Encode(e) => {
                // Scale the target by the exact ratio of the two rates.
                // Rounding the nominal rate up first could under-vote.
                let rate = u128::from(e.bitrate)
                    * u128::from(rate.frames())
                    * u128::from(s.rate.seconds());
                let scale = u128::from(s.operating_rate().seconds()) * u128::from(s.rate.frames());
                (
                    if e.low_power { 320 } else { 675 },
                    rate.div_ceil(scale) as u64,
                )
            }
        };
        let frame_cycles = blocks * vpp;
        let cycles = (frame_cycles + (frame_cycles / 20).max(fps * 225_975))
            .max((bitrate * 10).div_ceil(7))
            .max(fps * 733_003);
        let out = s.destination();
        let width = u64::from(out.width).max(1280);
        let height = u64::from(out.height).max(720);
        let y = width * height * fps;
        let lcu = if s.codec == Codec::H264 { 16 } else { 32 };
        let units = width.div_ceil(lcu) * height.div_ceil(lcu) * fps;
        let colocated = if lcu == 16 { 16 } else { 64 };
        let stream = bitrate.div_ceil(1_000_000) * 125_000;
        let total = if s.mode().decoding() {
            // Five reference reads, one recon write and one display write.
            let line = if s.codec == Codec::Hevc { 64 } else { 128 };
            y * 21 / 2 + 2 * units * (line + colocated) + 10 * stream
        } else {
            let tile = if (1296..=1536).contains(&width) {
                768
            } else {
                640
            };
            let extra = (width.div_ceil(tile) - 1) * 192 * height * fps;
            // 1.5 each for input and recon, plus luma and 0.75 chroma.
            y * 19 / 4 + extra + 2 * units * (16 + colocated) + 9 * stream
        };
        let bandwidth = (total * 103).div_ceil(100_000_000) * 1_000_000;
        Ok(Self {
            cycles,
            bandwidth,
            blocks,
            frame: s.size.blocks(16).map_err(Invalid::Video)?,
        })
    }
    /// Add independent workloads, rejecting overflow.
    pub fn combine(self, d: Self) -> Result<Self> {
        Ok(Self {
            cycles: self.cycles.checked_add(d.cycles).ok_or(Invalid::Rate)?,
            bandwidth: self
                .bandwidth
                .checked_add(d.bandwidth)
                .ok_or(Invalid::Rate)?,
            blocks: self.blocks.checked_add(d.blocks).ok_or(Invalid::Rate)?,
            frame: self.frame.checked_add(d.frame).ok_or(Invalid::Rate)?,
        })
    }
}

/// Firmware lifetime transition supplied by the platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Firmware {
    /// Load and authenticate the firmware and establish its authorized address spaces.
    Boot,
    /// Secure-world suspend after the firmware preparation handshake.
    Suspend,
    /// Secure-world resume before reprogramming the shared region.
    Resume,
    /// Stop the remote CPU and isolate DMA. Success guarantees all access has ceased.
    Shutdown,
}
/// One resource operation in hardware order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Set the interconnect bandwidth in bytes per second.
    Bandwidth(u64),
    /// Power-domain and supply grants.
    Supplies(bool),
    /// Drive one bridge reset, indexed in caller order.
    Bridge(u8, bool),
    /// Enable clocks at the requested rate, update frequency or gate them at zero.
    Clocks(u64),
    /// Authenticate, transition or halt the remote processor.
    Processor(Firmware),
    /// Install CP apertures with [`scm::memory::Video::protect`].
    /// Fail the step when the request cannot be serviced.
    Protect(scm::memory::Video),
    /// Activate or release the configured system-cache partitions.
    Cache(bool),
}
/// Platform-owned clock, interconnect, cache and authenticated processor
/// operations. Changes are absolute and retries must be idempotent. A
/// failed or cancelled enable may be followed by its matching disable.
pub trait Resources {
    /// Resolve the operation or report a bounded provider error.
    fn change(&mut self, step: Step) -> impl Future<Output = core::result::Result<(), Kind>>;
}
pub(crate) async fn apply(p: &mut impl Resources, step: Step) -> Result<()> {
    p.change(step).await.map_err(|e| Fault::Power(e).into())
}
/// Conservative ledger. Mark each enable before awaiting it and each
/// release only after success, so an interrupted sequence is stoppable.
#[derive(Default)]
pub(crate) struct Held {
    pub(crate) vote: Vote,
    pub(crate) cache: bool,
    pub(crate) firmware: bool,
    supplies: bool,
    reset: Option<u8>,
}
impl Held {
    pub(crate) async fn power<H: Sleep + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        vote: Vote,
        bridges: u8,
        bridge: Duration,
    ) -> Result<()> {
        self.vote.bandwidth = vote.bandwidth;
        apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        self.supplies = true;
        apply(p, Step::Supplies(true)).await?;
        for i in 0..bridges {
            self.reset = Some(i);
            apply(p, Step::Bridge(i, true)).await?;
            wait::delay(h, bridge).await;
            apply(p, Step::Bridge(i, false)).await?;
            self.reset = None;
        }
        self.vote.hz = vote.hz;
        apply(p, Step::Clocks(vote.hz)).await
    }
    pub(crate) async fn scale(&mut self, p: &mut impl Resources, vote: Vote) -> Result<()> {
        // Raise bandwidth before clock, lower it only after clock.
        if vote.bandwidth > self.vote.bandwidth {
            self.vote.bandwidth = vote.bandwidth;
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        }
        if vote.hz != self.vote.hz {
            apply(p, Step::Clocks(vote.hz)).await?;
            self.vote.hz = vote.hz;
        }
        if vote.bandwidth < self.vote.bandwidth {
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
            self.vote.bandwidth = vote.bandwidth;
        }
        Ok(())
    }
    pub(crate) async fn stop(&mut self, p: &mut impl Resources, shutdown: bool) -> Result<()> {
        if self.firmware && shutdown {
            apply(p, Step::Processor(Firmware::Shutdown)).await?;
            self.firmware = false;
        }
        if self.cache {
            apply(p, Step::Cache(false)).await?;
            self.cache = false;
        }
        if self.vote.hz != 0 {
            apply(p, Step::Clocks(0)).await?;
            self.vote.hz = 0;
        }
        if let Some(i) = self.reset {
            apply(p, Step::Bridge(i, false)).await?;
            self.reset = None;
        }
        if self.supplies {
            apply(p, Step::Supplies(false)).await?;
            self.supplies = false;
        }
        if self.vote.bandwidth != 0 {
            apply(p, Step::Bandwidth(0)).await?;
            self.vote.bandwidth = 0;
        }
        Ok(())
    }
}
