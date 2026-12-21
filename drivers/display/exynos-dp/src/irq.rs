//! Shared interrupt handling. HPD on Type-C is delivered separately.
//! linux: `exynos_drm_dp.c` dp_irq_handler and `dp_reg.c` dp_hw_get_intr_source.
use crate::{Controller, Invalid, Result, State, ctrl::read, regs as r};
use hw::Mmio;

/// Enabled video interrupt causes.
pub const VIDEO_IRQS: u32 = 0x780;
/// Audio underflow and overflow.
pub const AUDIO_IRQS: u32 = 0xc0;
/// Defined common interrupt causes.
pub const COMMON_IRQS: u32 = 0x7f_0f33;

/// LINK event bits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Events {
    /// Common interrupt events.
    pub common: u32,
    /// Video interrupt events.
    pub video: u32,
    /// Audio interrupt events.
    pub audio: u32,
    /// PCS requires separate handling by a compliance-test owner.
    pub pcs: bool,
}
impl Events {
    /// Whether any source in this mapping asserted the interrupt.
    #[must_use]
    pub const fn any(self) -> bool {
        self.common | self.video | self.audio != 0 || self.pcs
    }
}

/// Locally acknowledged events tied to one LINK or video start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    /// Hardware indications captured by the top half.
    pub events: Events,
    generation: u64,
}

/// Status to deliver outside interrupt context.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice {
    /// A vertical sync was observed.
    pub vsync: bool,
    /// Pixel FIFO, secondary packet or fail-safe event.
    pub video_error: bool,
    /// Audio FIFO overrun or underrun.
    pub audio_error: bool,
    /// A local PLL or HPD event calls for a receiver check.
    pub check_link: bool,
    /// Authentication interrupt bits.
    pub authentication: u8,
}
/// Register subset for the interrupt top half.
#[derive(Debug, Clone, Copy)]
pub struct Interrupts<M> {
    m: M,
    generation: Option<u64>,
}
impl<M: Mmio> Interrupts<M> {
    /// Read the source bitmap and acknowledge only captured, defined
    /// W1C bits. Do not poll AUX or touch the sleeping PHY from IRQ.
    pub fn take_irq(&self) -> Result<Snapshot> {
        let generation = self.generation.ok_or(Invalid::State)?;
        let m = &self.m;
        let req = read(m, r::IRQ_REQUEST)?;
        let mut e = Events {
            pcs: req.is_set(r::Interrupt::PCS),
            ..Events::default()
        };
        if req.is_set(r::Interrupt::COMMON) {
            e.common = read(m, r::IRQ_STATUS)?.0 & COMMON_IRQS;
            if e.common != 0 {
                m.write(r::IRQ_STATUS, r::Events(e.common));
            }
        }
        if req.is_set(r::Interrupt::STREAM) {
            e.video = read(m, r::VIDEO_IRQ)?.0 & VIDEO_IRQS;
            e.audio = read(m, r::AUDIO_IRQ)?.0 & AUDIO_IRQS;
            if e.video != 0 {
                m.write(r::VIDEO_IRQ, r::VideoIrq(e.video));
            }
            if e.audio != 0 {
                m.write(r::AUDIO_IRQ, r::AudioIrq(e.audio));
            }
        }
        if e.common | e.video | e.audio != 0 {
            // Complete the posted W1C writes before the parent EOI.
            // A cause arriving during the readback stays pending.
            read(m, r::IRQ_REQUEST)?;
        }
        Ok(Snapshot {
            events: e,
            generation,
        })
    }
}
impl<M: Mmio> Controller<M> {
    /// Clone only the mapping required by the hard interrupt handler.
    /// Bind after `start` and after each successful `video`. Synchronize
    /// the parent IRQ and drain outstanding snapshots before switching
    /// modes, changing audio ownership or turning clocks off.
    pub fn irq_handle(&self) -> Interrupts<M>
    where
        M: Clone,
    {
        Interrupts {
            m: self.m.clone(),
            generation: self.check_aux().is_ok().then_some(self.generation),
        }
    }
    /// Select common sources for platforms that also route these events
    /// to the LINK interrupt. By default only SST events are enabled.
    pub fn common_irqs(&mut self, mask: u32) -> Result<()> {
        self.check_aux()?;
        self.m.write(r::IRQ_MASK, mask & COMMON_IRQS);
        Ok(())
    }
    /// Classify an acknowledged snapshot against current ownership.
    pub fn on_irq(&mut self, snapshot: Snapshot) -> Result<Notice> {
        self.check_aux()?;
        if self.generation != snapshot.generation {
            return Err(Invalid::State.into());
        }
        let e = snapshot.events;
        let running = self.state == State::Running;
        let common = r::Events(e.common);
        Ok(Notice {
            vsync: running && r::VideoIrq(e.video).is_set(r::VideoIrq::VSYNC),
            video_error: running && e.video & 0x700 != 0,
            audio_error: self.audio != crate::AudioState::Idle && e.audio & AUDIO_IRQS != 0,
            check_link: e.common & 0xf02 != 0,
            authentication: common.get(r::Events::HDCP).to_le_bytes()[0],
        })
    }
}
