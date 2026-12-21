//! VBIF per-client QoS, halt and rollback.
//! linux: sde_rotator_base.c, sde_hw_rotator_vbif_rt_setting,
//! sde_hw_rotator_vbif_setting and sde_hw_vbif.c. The platform serializes RMW access
//! to shared words with any other VBIF or MDP user.
use crate::{Error, Fault, Interface, Invalid, Limits, Remap, Result, Wait, regs as r};
use hw::{Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep, wait};

#[derive(Clone, Copy)]
struct Save {
    reg: Reg<u32>,
    mask: u32,
    previous: u32,
}
impl Save {
    const EMPTY: Self = Self {
        reg: Reg::new(0),
        mask: 0,
        previous: 0,
    };
}
// Up to 2 clients × (2 banks × 8 remaps, memory type and OT limit)
// plus global/forced clocks, gather and halt.
const CHANGES: usize = 2 * (2 * 8 + 2) + 5;

pub(crate) struct Bus<V> {
    pub(crate) io: V,
    cfg: Interface,
    saved: [Save; CHANGES],
    count: usize,
    clocks: Option<[u32; 2]>,
    bound: Bound,
}
pub(crate) fn read<M: Mmio>(m: &M, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}
// Packed words can legitimately have all fields set, for example four
// clients with 255 outstanding transactions. Confirm against a status
// register with reserved bits before reporting surprise removal.
fn packed<M: Mmio>(m: &M, reg: Reg<u32>, sentinel: Reg<u32>) -> Result<u32> {
    let n = m.read(reg);
    if n == u32::MAX {
        read(m, sentinel)?;
    }
    Ok(n)
}
fn mdss<M: Mmio>(m: &M, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let v = packed(m, reg, r::MDSS_HW_VERSION)?;
    m.write(reg, (v & !mask) | (value & mask));
    Ok(())
}
pub(crate) const fn limit_field(x: u8, bank: Reg<u32>) -> (Reg<u32>, u8) {
    (bank.at((x / 4) as usize, 4), (x % 4) * 8)
}
impl<V: Mmio> Bus<V> {
    pub(crate) const fn new(io: V, cfg: Interface, bound: Bound) -> Self {
        Self {
            io,
            cfg,
            saved: [Save::EMPTY; CHANGES],
            count: 0,
            clocks: None,
            bound,
        }
    }
    fn fields(&self, reg: Reg<u32>) -> Result<u32> {
        packed(&self.io, reg, r::VBIF_XIN_HALT_CTRL1)
    }
    // Save each owned field on the first write. Restoring the mask preserves changes by neighboring XINs.
    fn set(&mut self, reg: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
        let old = self.fields(reg)?;
        if !self.saved[..self.count]
            .iter()
            .any(|s| s.reg == reg && s.mask == mask)
        {
            let save = self.saved.get_mut(self.count).ok_or(Invalid::Config)?;
            *save = Save {
                reg,
                mask,
                previous: old & mask,
            };
            self.count += 1;
        }
        let next = (old & !mask) | (bits & mask);
        if next != old || reg == r::VBIF_XIN_HALT_CTRL0 {
            self.io.write(reg, next);
        }
        if self.fields(reg)? & mask != next & mask {
            return Err(Fault::Control(reg.offset as u32).into());
        }
        Ok(())
    }
    const fn clients(&self) -> u32 {
        (1 << self.cfg.input) | (1 << self.cfg.output)
    }
    fn client(&mut self, x: u8, which: usize) -> Result<()> {
        let hi = usize::from(x / 8);
        let shift = (x % 8) * 4;
        if let Some(memory) = self.cfg.memory {
            self.set(
                r::VBIF_OUT_AXI_AMEMTYPE_CONF.at(hi, 4),
                7 << shift,
                u32::from(memory[which]) << shift,
            )?;
        }
        match self.cfg.remap {
            Remap::Parent => (),
            Remap::Four(levels) => {
                let shift = x * 2;
                for (i, n) in levels.into_iter().enumerate() {
                    self.set(
                        r::VBIF_QOS_REMAP.at(i, 4),
                        3 << shift,
                        u32::from(n) << shift,
                    )?;
                }
            }
            Remap::Eight(levels) => {
                for (i, n) in levels.into_iter().enumerate() {
                    for bank in [r::VBIF_QOS_RP_REMAP, r::VBIF_QOS_LVL_REMAP] {
                        self.set(bank.at(i * 2 + hi, 4), 7 << shift, u32::from(n) << shift)?;
                    }
                }
            }
        }
        Ok(())
    }
    pub(crate) fn configure<M: Mmio>(&mut self, m: &M) -> Result<()> {
        let cfg = self.cfg;
        if self.clocks.is_none() {
            self.clocks = Some([
                packed(m, r::MDP_CLK_CTRL, r::MDSS_HW_VERSION)? & 3,
                packed(m, r::ROTTOP_CLK_CTRL, r::MDSS_HW_VERSION)? & 1,
            ]);
        }
        self.set(r::VBIF_XIN_HALT_CTRL0, self.clients(), 0)?;
        if cfg.always_on {
            self.set(r::VBIF_CLKON, 3, 3)?;
            self.set(r::VBIF_CLK_FORCE_CTRL0, 3, 3)?;
            self.set(r::VBIF_CLK_FORCE_CTRL1, 0xffff, 0xffff)?;
            mdss(m, r::ROTTOP_CLK_CTRL, 1, 1)?;
        }
        if cfg.gather {
            self.set(r::VBIF_WRITE_GATHER_EN, 1 << cfg.output, 1 << cfg.output)?;
        }
        self.client(cfg.input, 0)?;
        self.client(cfg.output, 1)?;
        self.io.write(r::VBIF_XIN_CLR_ERR, self.clients());
        self.errors()
    }
    pub(crate) fn errors(&self) -> Result<()> {
        let fault = (read(&self.io, r::VBIF_XIN_PND_ERR)? | read(&self.io, r::VBIF_XIN_SRC_ERR)?)
            & self.clients();
        if fault != 0 {
            self.io.write(r::VBIF_XIN_CLR_ERR, fault);
            return Err(Fault::Bus(fault).into());
        }
        Ok(())
    }
    async fn halt<H: Sleep + Diag + ?Sized>(&mut self, h: &H, assert: bool) -> Result<()> {
        let clients = self.clients();
        let target = if assert { clients } else { 0 };
        self.set(r::VBIF_XIN_HALT_CTRL0, clients, target)?;
        wait::until(h, Wait::Halt, self.bound, || {
            match read(&self.io, r::VBIF_XIN_HALT_CTRL1) {
                Err(e) => Some(Err(e)),
                Ok(n) if n & clients == target => Some(Ok(())),
                Ok(_) => None,
            }
        })
        .await??;
        Ok(())
    }
    /// Update limits only while the sequencer is idle. A cancelled
    /// operation leaves the saved fields and clock overrides recoverable.
    pub(crate) async fn drain<M: Mmio, H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        m: &M,
        h: &H,
        limits: Limits,
    ) -> Result<()> {
        let clocks = self.clocks.ok_or(Invalid::State)?;
        mdss(m, r::MDP_CLK_CTRL, 3, 3)?;
        let read = (self.cfg.input, r::VBIF_RD_LIM_CONF, limits.read);
        let write = (self.cfg.output, r::VBIF_WR_LIM_CONF, limits.write);
        for (x, bank, n) in [read, write] {
            let (reg, shift) = limit_field(x, bank);
            let mask = 0xff << shift;
            if n != 0 {
                self.set(reg, mask, u32::from(n) << shift)?;
            } else if let Some(original) = self.saved[..self.count]
                .iter()
                .find(|s| s.reg == reg && s.mask == mask)
                .map(|s| s.previous)
            {
                self.set(reg, mask, original)?;
            }
        }
        // Re-arm an interrupted handshake before a fresh halt request.
        if (self.fields(r::VBIF_XIN_HALT_CTRL0)? | self.fields(r::VBIF_XIN_HALT_CTRL1)?)
            & self.clients()
            != 0
        {
            self.halt(h, false).await?;
        }
        self.halt(h, true).await?;
        h.fence(Fence::Full);
        self.halt(h, false).await?;
        mdss(m, r::MDP_CLK_CTRL, 3, clocks[0])?;
        Ok(())
    }
    pub(crate) fn restore<M: Mmio>(&mut self, m: &M) -> Result<()> {
        for save in self.saved[..self.count].iter().rev() {
            let v = self.fields(save.reg)?;
            self.io.write(save.reg, (v & !save.mask) | save.previous);
            if self.fields(save.reg)? & save.mask != save.previous {
                return Err(Fault::Control(save.reg.offset as u32).into());
            }
        }
        if let Some([force, top]) = self.clocks {
            mdss(m, r::MDP_CLK_CTRL, 3, force)?;
            if self.cfg.always_on {
                mdss(m, r::ROTTOP_CLK_CTRL, 1, top)?;
            }
            read(m, r::ROTTOP_STATUS)?;
        }
        self.count = 0;
        self.clocks = None;
        Ok(())
    }
}
