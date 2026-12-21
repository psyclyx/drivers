//! Four DQE v4 histograms with direct or secure register access.
//! linux: cal_common/dqe_cal.h, cal_9865/dqe_reg.c.
use super::{BAD, Dqe, Histogram};
use crate::{
    Error, Fault, Result,
    regs::{
        DQE_HIST, DQE_HIST_BIN, DQE_HIST_BLOCK_SIZE, DQE_HIST_BLOCK_START, DQE_HIST_SIZE,
        DQE_HIST_START, DQE_HIST_THRESH, DQE_HIST_WEIGHT_0, DQE_HIST_WEIGHT_1,
    },
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Kind, Mmio, Reg, error::BusError};
use scanout::Rect;
use smccc::{Function, Monitor};

/// Offset from one histogram's control word to the next.
pub const STRIDE: usize = 0x600;
/// Number of hardware histogram channels.
pub const CHANNELS: u8 = 4;
/// Space required for a bulk transfer.
pub const BYTES: usize = 512;
/// Register access. linux: SMC_DRM_HISTOGRAM_SEC.
pub const REGISTER: Function = Function::parse(0x8200_2013).unwrap();
/// Packed counter read. linux: SMC_DRM_HISTOGRAM_BINS_SEC.
pub const BINS: Function = Function::parse(0x8200_2014).unwrap();

/// Final successful read path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// One bulk call.
    Dma,
    /// Per-register calls. The buffer or the bulk call was unavailable.
    Registers,
}

trait Access {
    fn read(&mut self, r: Reg<u32>) -> Result<u32>;
    fn write(&mut self, r: Reg<u32>, v: u32) -> Result<()>;
    fn control(&mut self, id: u8) -> Result<u32> {
        match self.read(bank(id, DQE_HIST))? {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
}
struct Direct<'a, M>(&'a M);
impl<M: Mmio> Access for Direct<'_, M> {
    #[inline]
    fn read(&mut self, r: Reg<u32>) -> Result<u32> {
        Ok(self.0.read(r))
    }
    #[inline]
    fn write(&mut self, r: Reg<u32>, v: u32) -> Result<()> {
        self.0.write(r, v);
        Ok(())
    }
}
#[inline]
fn bank(id: u8, r: Reg<u32>) -> Reg<u32> {
    r.at(usize::from(id), STRIDE)
}
fn check(id: u8) -> Result<()> {
    if id < CHANNELS { Ok(()) } else { Err(BAD) }
}
fn program(a: &mut impl Access, bounds: Rect, id: u8, hist: Option<&Histogram>) -> Result<()> {
    check(id)?;
    let Some(hist) = hist else {
        let old = a.control(id)?;
        return a.write(bank(id, DQE_HIST), old & !0x1f);
    };
    if !bounds.is_visible()
        || hist.weights.iter().any(|v| *v > 2047)
        || hist.threshold > 1023
        || [hist.region, hist.block]
            .into_iter()
            .flatten()
            .any(|r| r.intersect(&bounds) != Some(r))
    {
        return Err(BAD);
    }
    let old = a.control(id)?;
    for (origin, size, area) in [
        (DQE_HIST_START, DQE_HIST_SIZE, hist.region),
        (DQE_HIST_BLOCK_START, DQE_HIST_BLOCK_SIZE, hist.block),
    ] {
        if let Some(r) = area {
            a.write(
                bank(id, origin),
                r.x1.cast_unsigned() | (r.y1.cast_unsigned() << 16),
            )?;
            a.write(bank(id, size), r.width() | (r.height() << 16))?;
        }
    }
    let [red, green, blue] = hist.weights.map(u32::from);
    a.write(bank(id, DQE_HIST_WEIGHT_0), red | (green << 16))?;
    a.write(bank(id, DQE_HIST_WEIGHT_1), blue)?;
    a.write(bank(id, DQE_HIST_THRESH), u32::from(hist.threshold))?;
    let control = 1
        | (u32::from(hist.region.is_some()) << 1)
        | (u32::from(hist.luma) << 2)
        | (u32::from(hist.post) << 3)
        | (u32::from(hist.block.is_some()) << 4);
    a.write(bank(id, DQE_HIST), (old & !0x1f) | control)
}
fn bins(a: &mut impl Access, id: u8, out: &mut [u16; 256]) -> Result<()> {
    check(id)?;
    let first = bank(id, DQE_HIST_BIN);
    for (i, pair) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let value = a.read(first.at(i, 4))?;
        pair[0] = value as u16;
        pair[1] = (value >> 16) as u16;
    }
    // Every bin, including both halves of the same word, can saturate.
    a.control(id)?;
    Ok(())
}

impl<M: Mmio, H: Mmio> Dqe<M, H> {
    /// Configure an independently positioned histogram or disable it.
    pub fn histogram(&self, id: u8, hist: Option<&Histogram>) -> Result<()> {
        program(&mut Direct(&self.hist), self.bounds, id, hist)
    }
    /// Read packed bins through the direct histogram window. Discard the
    /// output on removal.
    pub fn bins(&self, id: u8, out: &mut [u16; 256]) -> Result<()> {
        bins(&mut Direct(&self.hist), id, out)
    }
}
/// Secure histogram window. The caller must serialize access to the DQE
/// across all clients and defer reconfiguration during protected scanout.
pub struct Secure<F> {
    monitor: F,
    base: u32,
    dqe: u8,
}
pub(crate) const fn address(base: u64, bytes: usize) -> Option<u32> {
    if base.is_multiple_of(4)
        && base <= u32::MAX as u64
        && bytes > 0
        && bytes as u64 <= (1u64 << 32) - base
    {
        Some(base as u32)
    } else {
        None
    }
}
pub(crate) const fn selector(dqe: u8, id: u8) -> u32 {
    ((dqe as u32) << 8) | id as u32
}
impl<F: Monitor> Secure<F> {
    /// Supply the physical address of offset zero of this DQE. SMC32
    /// requires every control register and bin to fit below 4 GiB.
    pub fn new(monitor: F, base: BusAddr, dqe: u8) -> Result<Self> {
        if dqe >= 2 {
            return Err(BAD);
        }
        let bytes = bank(CHANNELS - 1, DQE_HIST_BIN).offset + BYTES;
        Ok(Self {
            monitor,
            base: address(base.0, bytes).ok_or(BAD)?,
            dqe,
        })
    }
    /// Release the firmware handle.
    pub fn into_monitor(self) -> F {
        self.monitor
    }
    fn invoke(&mut self, op: Function, a: u32, b: u32, c: u32) -> Result<u32> {
        let frame = op.frame([u64::from(a), u64::from(b), u64::from(c), 0, 0, 0, 0]);
        let reply = self
            .monitor
            .invoke(frame)
            .map_err(|error| match error.bus_kind() {
                Kind::Gone => Error::Gone,
                kind => Error::Device(Fault::Transport(kind)),
            })?;
        Ok(reply[0] as u32)
    }
}
impl<F: Monitor> Access for Secure<F> {
    fn read(&mut self, r: Reg<u32>) -> Result<u32> {
        self.invoke(REGISTER, self.base + r.offset as u32, 0, 0)
    }
    fn write(&mut self, r: Reg<u32>, v: u32) -> Result<()> {
        match self.invoke(REGISTER, self.base + r.offset as u32, 1, v)? {
            0 => Ok(()),
            status => Err(Fault::Secure(status).into()),
        }
    }
}
impl<M: Mmio, F: Monitor> Dqe<M, Secure<F>> {
    /// Stage histogram control through the firmware. A failed write may
    /// leave earlier settings staged. Restore before latching the group.
    pub fn secure_histogram(&mut self, id: u8, hist: Option<&Histogram>) -> Result<()> {
        program(&mut self.hist, self.bounds, id, hist)
    }
    /// Fetch each counter pair through firmware. Discard partial output
    /// on error. No histogram register is touched via the MMIO window.
    pub fn secure_register_bins(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u8,
        out: &mut [u16; 256],
    ) -> Result<()> {
        bins(&mut self.hist, id, out)?;
        h.fence(Fence::DmaRead);
        Ok(())
    }
    /// Try one synchronous transfer into dedicated physically contiguous
    /// scratch, then fall back to secure register calls on a firmware
    /// refusal or unsuitable scratch. The bus address must be the
    /// physical address visible to the monitor. Discard output on error.
    /// linux: dqe_reg_get_histogram_bins.
    pub fn secure_bins(
        &mut self,
        h: &(impl Barrier + ?Sized),
        id: u8,
        scratch: &mut (impl DmaBuffer + ?Sized),
        out: &mut [u16; 256],
    ) -> Result<Path> {
        check(id)?;
        if scratch.len() >= BYTES
            && let Some(pa) = address(scratch.bus_addr().0, BYTES)
        {
            scratch.sync_for_device(0, BYTES);
            h.fence(Fence::DmaWrite);
            let rc = self
                .hist
                .invoke(BINS, selector(self.hist.dqe, id), pa, BYTES as u32);
            h.fence(Fence::DmaRead);
            scratch.sync_for_cpu(0, BYTES);
            if rc? == 0 {
                for (i, dest) in out.iter_mut().enumerate() {
                    *dest = scratch.read_u16_le(i * 2);
                }
                return Ok(Path::Dma);
            }
        }
        self.secure_register_bins(h, id, out)?;
        Ok(Path::Registers)
    }
}
