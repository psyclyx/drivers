//! LPIs at the redistributors: which are enabled, and where they pend.
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, wait};

use crate::Config;
use crate::ctrl::usable;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::regs::{CACHE_NC, GicrBaser, GicrCtlr, GicrTyper, gicr};

/// The first interrupt number of an LPI.
pub const FIRST_LPI: u32 = 8192;
/// Bytes and alignment of both tables for up to 2^16 interrupt numbers
/// (`LPI_PROPBASE_SZ`, `LPI_PENDBASE_SZ`).
const TABLE: usize = 0x1_0000;
/// `LPI_PROP_ENABLED`.
const ENABLED: u8 = 1 << 0;
/// `LPI_PROP_GROUP1`.
const GROUP1: u8 = 1 << 1;

/// The property table: one byte per LPI, for all redistributors.
#[derive(Debug)]
pub struct Properties<D> {
    buf: D,
    bits: u8,
    priority: u8,
}
impl<D: DmaBuffer> Properties<D> {
    /// All LPIs off, with one priority. `bits` is the size of an interrupt
    /// number, `GICD_TYPER.IDbits` plus one, of which at most 16 are used.
    /// `buf` has 64 KiB, aligned to that. One that does not fit comes back.
    /// linux: `gic_reset_prop_table()`.
    pub fn new(mut buf: D, bits: u8, priority: u8) -> core::result::Result<Self, (Error, D)> {
        if priority & (ENABLED | GROUP1) != 0 {
            return Err((Invalid::Priority.into(), buf));
        }
        if bits < 14 {
            return Err((Unsupported::Lpis.into(), buf));
        }
        if usable(Some(&mut buf), TABLE as u64, TABLE as u64).is_err() {
            return Err((Invalid::Buffer.into(), buf));
        }
        let chunk = [priority | GROUP1; 64];
        for at in (0..TABLE).step_by(chunk.len()) {
            buf.write_bytes(at, &chunk);
        }
        buf.sync_for_device(0, TABLE);
        Ok(Self {
            buf,
            bits: bits.min(16),
            priority,
        })
    }
    /// One past the last LPI.
    pub const fn end(&self) -> u32 {
        1 << self.bits
    }
    /// Turn an LPI on or off. The redistributor keeps a copy: follow with
    /// [`Its::invalidate`](crate::Its::invalidate) or [`Lpis::invalidate`].
    /// linux: `lpi_write_config()`.
    pub fn set<B: Barrier + ?Sized>(&mut self, hal: &B, lpi: u32, on: bool) -> Result<()> {
        if !(FIRST_LPI..self.end()).contains(&lpi) {
            return Err(Invalid::Lpi { lpi }.into());
        }
        let at = (lpi - FIRST_LPI) as usize;
        let on = if on { ENABLED } else { 0 };
        self.buf.write_u8(at, self.priority | GROUP1 | on);
        self.buf.sync_for_device(at, 1);
        hal.fence(Fence::DmaWrite);
        Ok(())
    }
    /// The memory, once every [`Lpis`] that uses it is disabled.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// The LPIs of one redistributor.
#[derive(Debug)]
pub struct Lpis<M, D> {
    regs: M,
    cfg: Config,
    typer: GicrTyper,
    pending: Option<D>,
    shareable: bool,
}
impl<M: Mmio, D: DmaBuffer> Lpis<M, D> {
    /// Attach to an `RD_base` frame.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let typer = regs.read(gicr::TYPER);
        if typer.is_all_ones() {
            return Err(Error::Gone);
        }
        if !typer.is_set(GicrTyper::PLPIS) {
            return Err(Unsupported::Lpis.into());
        }
        Ok(Self {
            regs,
            cfg,
            typer,
            pending: None,
            shareable: cfg.coherent,
        })
    }
    /// `GICR_TYPER.Processor_Number`, for a [`Target`](crate::Target).
    pub const fn processor(&self) -> u16 {
        self.typer.get(GicrTyper::CPU_NUMBER) as u16
    }
    fn ctlr(&self) -> Result<GicrCtlr> {
        let v = self.regs.read(gicr::CTLR);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(v)
    }
    /// Turn LPIs off. Some redistributors never can. linux:
    /// `redist_disable_lpis()`.
    pub async fn disable<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let v = self.ctlr()?;
        if !v.is_set(GicrCtlr::ENABLE_LPIS) {
            return Ok(());
        }
        let off = v.without(GicrCtlr::ENABLE_LPIS);
        self.regs.write(gicr::CTLR, off);
        hal.fence(Fence::Full);
        // The tables may change only after this.
        let v = wait::bit(
            hal,
            Wait::LpisOff,
            &self.regs,
            gicr::CTLR,
            GicrCtlr::RWP,
            false,
            self.cfg.timeouts.lpis_off,
        )
        .await?;
        if v.is_set(GicrCtlr::ENABLE_LPIS) {
            return Err(Fault::LpisStuck.into());
        }
        Ok(())
    }
    // Write a table register, and again without caches if it only takes
    // that. Returns whether it is shareable.
    fn table(&self, reg: hw::Reg<GicrBaser>, v: GicrBaser) -> Result<bool> {
        let (share, cache) = self.cfg.memory();
        let v = v
            .with(GicrBaser::SHAREABILITY, share)
            .with(GicrBaser::INNER_CACHE, cache);
        self.regs.write(reg, v);
        let got = self.regs.read(reg);
        if got.is_all_ones() {
            return Err(Error::Gone);
        }
        let shareable = got.get(GicrBaser::SHAREABILITY) != 0;
        if share != 0 && !shareable {
            let v = v
                .with(GicrBaser::SHAREABILITY, 0)
                .with(GicrBaser::INNER_CACHE, CACHE_NC);
            self.regs.write(reg, v);
        }
        Ok(shareable)
    }
    /// Turn LPIs on. `pending` has 64 KiB, aligned to that, and stays here
    /// also after an error. linux: `its_cpu_init_lpis()`.
    pub async fn enable<H: Hal + ?Sized, P: DmaBuffer>(
        &mut self,
        hal: &H,
        properties: &Properties<P>,
        pending: D,
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::State.into());
        }
        let buf = usable(
            Some(self.pending.insert(pending)),
            TABLE as u64,
            TABLE as u64,
        )?;
        buf.zero(0, TABLE);
        buf.sync_for_device(0, TABLE);
        let at = buf.bus_addr().0;
        hal.fence(Fence::DmaWrite);
        self.disable(hal).await?;
        let v = GicrBaser(properties.buf.bus_addr().0)
            .with(GicrBaser::IDBITS, u64::from(properties.bits) - 1);
        let first = self.table(gicr::PROPBASER, v)?;
        let second = self.table(gicr::PENDBASER, GicrBaser(at))?;
        self.shareable = first && second;
        let v = self.ctlr()?;
        self.regs
            .write(gicr::CTLR, v.with(GicrCtlr::ENABLE_LPIS, 1));
        hal.fence(Fence::Full);
        Ok(())
    }
    /// Does the redistributor snoop the caches? If not, `sync_for_device`
    /// of the property table has to clean them.
    pub const fn shareable(&self) -> bool {
        self.shareable
    }
    /// Read the properties of an LPI that goes to this redistributor
    /// again, without an ITS command. linux: `__direct_lpi_inv()`.
    pub async fn invalidate<H: Sleep + Diag + ?Sized>(&self, hal: &H, lpi: u32) -> Result<()> {
        if !self.typer.is_set(GicrTyper::DIRECT_LPIS) && !self.ctlr()?.is_set(GicrCtlr::IR) {
            return Err(Unsupported::Direct.into());
        }
        self.regs.write(gicr::INVLPIR, lpi.into());
        let regs = &self.regs;
        wait::until(hal, Wait::Sync, self.cfg.timeouts.sync, || {
            match regs.read(gicr::SYNCR) {
                u32::MAX => Some(Err(Error::Gone)),
                v => (v & 1 == 0).then_some(Ok(())),
            }
        })
        .await?
    }
    /// The pending table. Only after [`Lpis::disable`].
    pub fn into_buffer(self) -> Option<D> {
        self.pending
    }
}
