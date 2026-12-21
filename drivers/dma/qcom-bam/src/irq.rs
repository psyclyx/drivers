//! Interrupt snapshots for an assigned pipe pair.
//!
//! linux: bam_dma.c bam_dma_irq, process_channel_irqs and
//! sps/bam.c bam_check_irq_source. Acknowledge only locally owned bits.
use crate::{
    Config, Fault, Owner, Result,
    regs::{self, PipeIrq, v14},
};
use dma::bam::Pipe;
use hw::Mmio;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct Source {
    generation: u64,
    ee: u8,
    pipes: [u8; 2],
}

impl Source {
    pub(crate) fn new(cfg: &Config, generation: u64) -> Self {
        Self {
            generation,
            ee: cfg.ee,
            pipes: cfg.channels.map(|c| c.id),
        }
    }
}

/// W1C snapshot. The pipe fields are in consumer, producer order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    pub(crate) source: Source,
    /// Controller-wide status, only when the caller owns the BAM.
    pub global: u32,
    /// Raw status of each assigned pipe.
    pub pipes: [PipeIrq; 2],
}
impl Irq {
    /// True for any processed-descriptor, transfer-end or error event.
    #[must_use]
    pub fn any(self) -> bool {
        self.global != 0 || self.pipes.iter().any(|p| p.0 != 0)
    }
    /// Classify fatal controller and pipe interrupts.
    pub fn check(self, cfg: &Config) -> Result<()> {
        if self.global & 6 != 0 {
            return Err(Fault::Global(self.global).into());
        }
        for (channel, event) in cfg.channels.iter().zip(self.pipes) {
            if event.0 & 0xd0 != 0 {
                return Err(Fault::Pipe((u32::from(channel.id) << 24) | event.0).into());
            }
        }
        Ok(())
    }
}

/// Movable top half. Serialize snapshots with controller reset and
/// pass each snapshot to the owner before polling its completions.
#[derive(Clone)]
pub struct IrqHandle<M> {
    pub(crate) m: M,
    pub(crate) cfg: Config,
    pub(crate) generation: u64,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and clear the enabled sources for this pair.
    pub fn take_irq(&self) -> Result<Irq> {
        let mut irq = take(&self.m, &self.cfg)?;
        irq.source = Source::new(&self.cfg, self.generation);
        Ok(irq)
    }
}
pub(crate) fn accessible(m: &impl Mmio, cfg: &Config) -> Result<()> {
    match cfg.owner {
        Owner::Local => {}
        Owner::Remote => {
            if !regs::read(m, v14::CTRL)?.is_set(regs::Control::EN) {
                return Err(Fault::Denied.into());
            }
        }
        Owner::Granted => {
            let env = cfg.layout.environment(cfg.ee);
            let attr = env.bitmap(m, env.attr)?;
            if attr >> 31 == 0 || attr & cfg.mask() != cfg.mask() {
                return Err(Fault::Denied.into());
            }
        }
    }
    Ok(())
}
pub(crate) fn take(m: &impl Mmio, cfg: &Config) -> Result<Irq> {
    accessible(m, cfg)?;
    let env = cfg.layout.environment(cfg.ee);
    let sources = env.bitmap(m, env.sources)?;
    let mut result = Irq::default();
    if cfg.owner == Owner::Local && sources & (1 << 31) != 0 {
        result.global = regs::read(m, v14::IRQ_STTS)?;
        m.write(v14::IRQ_CLR, result.global);
    }
    for pipe in Pipe::BOTH {
        let id = cfg.channels[pipe.index()].id;
        if sources & (1 << id) != 0 {
            let regs = cfg.layout.channel(id);
            let status = regs::read(m, regs.status)?;
            m.write(regs.clear, status);
            result.pipes[pipe.index()] = status;
        }
    }
    if result.any() {
        // Flush W1C to this execution environment before the host
        // completes its level interrupt. New sources remain pending.
        regs::read(m, env.revision)?;
    }
    Ok(result)
}
