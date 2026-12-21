// SPDX-License-Identifier: GPL-2.0-only
//! Linux g2d_perf.c throughput model and g2d_drv.c fallback table.
//! Read and write weights follow AOSP libacryl requestPerformanceQoS.
//! Units are Hz and bytes per second. Round upward to retain headroom.
use crate::{Config, Geometry, Invalid, Job, Modifier, Result, Source};
use clock::{Demand, Provider};
use hw::{Diag, Kind, Sleep, error::BusError};
use interconnect::{Path, Traffic};

/// Thousandths of a pixel per cycle for each input path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Throughput {
    /// RGB, two-plane YUV, SBWC, RGB AFBC and YUV AFBC.
    /// For each path, unrotated then rotated frames, with six area
    /// buckets for expansion, unity and four levels of reduction.
    pub paths: [[[u16; 6]; 2]; 5],
    /// Solid color fill throughput.
    pub fill: u16,
}
impl Throughput {
    /// Linux fallback when no measured throughput table is supplied.
    #[rustfmt::skip]
    pub const LINUX:Self=Self{
        paths:[
            [[3800,3200,2100,2600,3300,3600],[3500,3600,2100,2700,3300,3800]],
            [[3700,3500,3600,4300,4300,3500],[2600,2800,3200,3900,4300,3600]],
            [[3600,2600,1400,900,1000,1000],[2600,2600,1400,900,1000,1000]],
            [[1600,3400,300,500,800,700],[1400,3600,300,800,900,900]],
            [[2900,2000,800,300,300,400],[2600,2000,800,300,300,400]],
        ],fill:2800,
    };
    pub(crate) fn valid(&self) -> bool {
        self.fill > 0 && self.paths.iter().flatten().flatten().all(|&v| v > 0)
    }
}
/// Absolute request. The provider selects a supported rate above the floor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Vote {
    /// Keep the power domain and gate on.
    pub enabled: bool,
    /// Minimum core clock.
    pub hz: u64,
    /// Read traffic in bytes per second.
    pub read: u64,
    /// Write traffic in bytes per second.
    pub write: u64,
}
/// One core and interconnect operating point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Supported core frequency in Hz.
    pub hz: u64,
    /// Associated provider-specific throughput level.
    pub level: u32,
}

impl Point {
    /// Convert a Linux-style G2D kHz and device-throughput kHz pair.
    pub const fn from_khz(core: u32, internal: u32) -> Self {
        Self {
            hz: core as u64 * 1000,
            level: internal,
        }
    }
}

/// Shared clock and BTS binding. The two clocks may be served by
/// different providers behind a common [`Provider`] implementation.
/// Use the same client identities through recovery and shutdown. The
/// provider must hold the backing power domain through the gate vote.
pub struct Performance<'a, C: Provider<B> + ?Sized, F: ?Sized, B: ?Sized = ()> {
    /// Gate and internal-bus provider.
    pub clocks: &'a mut C,
    /// Per-engine BTS path.
    pub fabric: &'a mut F,
    /// Provider transport or shared resources.
    pub bus: &'a mut B,
    /// Engine gate in the bound provider.
    pub gate: C::Id,
    /// Internal throughput clock, distinct from the gate.
    pub internal: C::Id,
    /// Per-integration table. [`Point::level`] denotes internal kHz.
    pub points: &'a [Point],
}
impl<C: Provider<B> + ?Sized, F: Path<B, Traffic> + ?Sized, B: ?Sized> Resources
    for Performance<'_, C, F, B>
{
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> core::result::Result<(), Kind> {
        if self.gate == self.internal || !vote.enabled && vote != Vote::OFF {
            return Err(Kind::Invalid);
        }
        // Linux g2d_perf.c requests PM_QOS_DEVICE_THROUGHPUT
        // separately from the gate and from read/write bandwidth.
        let floor = if matches!(vote, Vote::OFF | Vote::IDLE) {
            Demand::Off
        } else {
            let point = vote
                .select(self.points)
                .map_err(|_| Kind::Invalid)?
                .ok_or(Kind::Invalid)?;
            if point.level == 0 {
                return Err(Kind::Invalid);
            }
            Demand::from_khz(point.level)
        };
        // Changes occur only while the engine is idle. An interrupted
        // change is replayed from the controller's last complete vote.
        if !vote.enabled {
            self.clocks
                .request(self.bus, h, self.gate, Demand::Off)
                .await
                .map_err(|e| e.bus_kind())?;
        }
        self.fabric
            .request(self.bus, h, vote.traffic())
            .await
            .map_err(|e| e.bus_kind())?;
        self.clocks
            .request(self.bus, h, self.internal, floor)
            .await
            .map_err(|e| e.bus_kind())?;
        if vote.enabled {
            self.clocks
                .request(self.bus, h, self.gate, Demand::Gate)
                .await
                .map_err(|e| e.bus_kind())?;
        }
        Ok(())
    }
}

/// Set an absolute gate, voltage, clock and bus request. Operations must
/// be restartable after cancellation. Raise bandwidth before enabling
/// access and keep the register file available until gating begins.
pub trait Resources {
    /// Apply a complete resource request.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> impl core::future::Future<Output = core::result::Result<(), Kind>>;
}

pub(crate) const fn bucket(ratio: u64) -> usize {
    match ratio {
        1025.. => 0,
        1024 => 1,
        257..=1023 => 2,
        114..=256 => 3,
        65..=113 => 4,
        _ => 5,
    }
}

impl Vote {
    /// No longer using the engine.
    pub const OFF: Self = Self {
        enabled: false,
        hz: 0,
        read: 0,
        write: 0,
    };
    /// Powered for control transfers without pixel traffic.
    pub const IDLE: Self = Self {
        enabled: true,
        ..Self::OFF
    };
    /// BTS peak request, average of both directions rounded upwards.
    pub const fn peak(self) -> u64 {
        self.read / 2 + self.write / 2 + ((self.read % 2) | (self.write % 2))
    }
    /// Select the lowest suitable point, independent of table order.
    pub fn select(self, points: &[Point]) -> Result<Option<Point>> {
        if !self.enabled {
            return Ok(None);
        }
        points
            .iter()
            .filter(|p| p.hz != 0 && p.hz >= self.hz)
            .min_by_key(|p| p.hz)
            .copied()
            .map(Some)
            .ok_or_else(|| Invalid::Rate.into())
    }
    /// BTS demand in bytes per second, retaining the read/write split
    /// and the rounded half-sum peak from Linux g2d_perf.c.
    pub const fn traffic(self) -> Traffic {
        Traffic {
            read: self.read,
            write: self.write,
            peak: self.peak(),
            rt: 0,
        }
    }
    pub(crate) const fn covers(self, minimum: Self) -> bool {
        self.enabled
            && self.hz >= minimum.hz
            && self.read >= minimum.read
            && self.write >= minimum.write
    }
    /// Aggregate independent streams without multiplying by queue depth.
    pub fn calculate(cfg: &Config, streams: &[Job<'_>]) -> Result<Self> {
        cfg.validate()?;
        let mut total = Self::IDLE;
        for job in streams {
            let geometry = job.geometry(cfg.family)?;
            job.count(cfg.family, &geometry)?;
            let item = Self::one(cfg, job, &geometry);
            total.hz = total.hz.checked_add(item.hz).ok_or(Invalid::Rate)?;
            total.read = total.read.checked_add(item.read).ok_or(Invalid::Rate)?;
            total.write = total.write.checked_add(item.write).ok_or(Invalid::Rate)?;
        }
        Ok(total)
    }
    // A validated frame has at most five 8192-square layers and a u16
    // frame rate. At the smallest nonzero throughput, even the guarded
    // clock expression stays below 2^59.
    pub(crate) fn one(cfg: &Config, job: &Job<'_>, geometry: &Geometry) -> Self {
        let turned = job.layers.iter().any(|l| l.transform.rotate);
        let mut yuv420 = false;
        let mut read = 0u64;
        let mut cycles = 0u64;
        for (i, l) in job.layers.iter().enumerate() {
            let window = u64::from(l.window.width() * l.window.height());
            match l.source {
                Source::Solid(_) => {
                    cycles += (window * 1000).div_ceil(u64::from(cfg.throughput.fill));
                }
                Source::Image(img) => {
                    let r = img.crop;
                    let area = u64::from(r.width() * r.height());
                    let ratio = (window << 10) / area;
                    let p = img.format.pixel;
                    let path = match img.format.modifier {
                        Modifier::Sbwc(_) => 2,
                        Modifier::Afbc(_) => 3 + usize::from(p.yuv()),
                        _ => usize::from(matches!(p.index(), 8 | 11)),
                    };
                    let rate = cfg.throughput.paths[path][usize::from(turned)][bucket(ratio)];
                    cycles += (area.max(window) * 1000).div_ceil(u64::from(rate));
                    let w =
                        r.x2.cast_unsigned().next_multiple_of(16) - (r.x1.cast_unsigned() & !15);
                    let h =
                        r.y2.cast_unsigned().next_multiple_of(16) - (r.y1.cast_unsigned() & !15);
                    let weight = if geometry.scales[i].enabled(l.phase) {
                        18
                    } else {
                        16
                    };
                    read += u64::from(w * h) * u64::from(p.bits()) * weight;
                    yuv420 |= p.bits() == 12;
                }
            }
        }
        let fps = u64::from(job.fps);
        let hz = (cycles * (fps + 10) * 11).div_ceil(10);
        let bits = job.target.format.pixel.bits();
        let divisor = if bits == 12 && yuv420 && turned { 4 } else { 8 };
        let pixels = u64::from(job.target.width * job.target.height);
        Self {
            enabled: true,
            hz,
            read: (read * fps).div_ceil(128),
            write: (pixels * u64::from(bits) * fps).div_ceil(divisor),
        }
    }
}
