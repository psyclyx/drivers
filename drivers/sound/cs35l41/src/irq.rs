//! Threaded protection and DSP IRQ service. No serial transfer runs in
//! the host hard interrupt context. linux: cs35l41_irq.
use crate::{
    Controller, Error, Fault, Invalid, Result, Sharing, State,
    ctrl::{checked, live},
    regs::{
        AMP_OUT_MUTE, DSP_VIRT2_MBOX_3, GPIO_PAD_CONTROL, IRQ1_MASK1, IRQ1_MASK4, IRQ1_STATUS1,
        IRQ1_STATUS2, IRQ1_STATUS3, PROTECT_REL_ERR_IGN, PWR_CTRL2, PWR_CTRL3,
    },
};
use cirrus_dsp::Transport;
use hw::{Diag, Sleep, lifecycle::enter};

/// GPIO2 source selector to native level at the parent controller.
/// Includes open-drain (2), active-low (4) and active-high (5) outputs.
/// Other functions leave interrupt polarity to the host.
pub const fn trigger(source: u8) -> Option<gpio::Trigger> {
    match source {
        2 | 4 => Some(gpio::Trigger::Low),
        5 => Some(gpio::Trigger::High),
        _ => None,
    }
}
/// Linux's first interrupt mask.
pub const INT1_MASK_DEFAULT: u32 = 0x7ffc_fe3f;
/// Amplifier short.
pub const AMP_SHORT: u32 = 1 << 31;
/// Boost short.
pub const BST_SHORT: u32 = 1 << 8;
/// Boost overvoltage.
pub const BST_OVP: u32 = 1 << 6;
/// Boost DCM undervoltage.
pub const BST_UVP: u32 = 1 << 7;
/// Temperature warning.
pub const TEMP_WARN: u32 = 1 << 15;
/// Thermal shutdown.
pub const TEMP_ERR: u32 = 1 << 17;
/// All protective reports.
pub const PROTECTION: u32 = AMP_SHORT | BST_SHORT | BST_OVP | BST_UVP | TEMP_WARN | TEMP_ERR;
/// Power-down completion.
pub const PDN_DONE: u32 = 1 << 23;
/// DSP event in mailbox 3.
pub const MBOX_WR: u32 = 1 << 21;
/// CSPL-generated report. linux: cs35l41_dsp_events.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Speaker port obstruction.
    PortBlocked(u32),
    /// Speaker open/short diagnostics, flags in bits 0..2.
    Speaker(u32),
    /// Other firmware-specific payload left intact.
    Other(u32),
}
impl Event {
    /// Command ID is the low byte.
    pub const fn decode(word: u32) -> Self {
        match word & 255 {
            0x65 => Self::PortBlocked(word >> 8),
            0x66 => Self::Speaker(word >> 8),
            _ => Self::Other(word),
        }
    }
}
/// Snapshot before acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Raw latched status words.
    pub status: [u32; 4],
    /// Unmasked sources.
    pub active: [u32; 4],
    /// Mailbox payload, when present.
    pub event: Option<Event>,
}
impl Irq {
    /// Active sources outside the release, DSP, PLL and OTP handlers.
    /// They remain latched but masked to avoid retriggering a shared line.
    pub const fn unhandled(self) -> [u32; 4] {
        [
            self.active[0] & !PROTECTION,
            self.active[1] & !MBOX_WR,
            self.active[2] & !2,
            self.active[3] & !2,
        ]
    }
    /// Hardware protection flags before release.
    pub const fn protection(self) -> u32 {
        self.status[0] & PROTECTION
    }
}
impl Controller {
    /// Run with the parent IRQ masked, then unmask after draining.
    /// Returns None for a shared line with no active local source.
    /// During acknowledgement [State::Starting] excludes further playback.
    /// On cancellation in that state, assert external mute and reset.
    /// Check [Irq::unhandled] before unmasking the parent.
    pub async fn service_irq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<Option<Irq>> {
        if !matches!(
            self.state,
            State::Ready | State::Configured | State::Running
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        let mut status = [0; 4];
        let mut active = [0; 4];
        for i in 0..4 {
            status[i] = live(io.read(h, IRQ1_STATUS1.at(i, 4)).await?)?;
            active[i] = status[i] & !io.read(h, IRQ1_MASK1.at(i, 4)).await?;
        }
        if active == [0; 4] {
            return Ok(None);
        }
        let mut report = Irq {
            status,
            active,
            event: None,
        };
        let next = self.state;
        enter(h, &mut self.state, State::Starting);
        let result = self.acknowledge_irq(io, h, &mut report).await;
        self.finish(h, next, result)?;
        Ok(Some(report))
    }
    async fn acknowledge_irq<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        io: &mut T,
        h: &H,
        report: &mut Irq,
    ) -> Result<()> {
        let status = report.status;
        // Keep the analogue output muted after a shutdown until the
        // caller checks the fault and explicitly decides to unmute.
        if status[0] & (PROTECTION & !TEMP_WARN) != 0 {
            checked(io, h, AMP_OUT_MUTE, 0x10, 0x10).await?;
        }
        for (i, bits) in report.unhandled().into_iter().enumerate() {
            if bits != 0 {
                let reg = IRQ1_MASK1.at(i, 4);
                io.update(h, reg, bits, bits).await?;
                if io.read(h, reg).await? & bits != bits {
                    return Err(Error::Device(Fault::Readback(reg.offset)));
                }
            }
        }
        if status[3] & 2 != 0 {
            io.update(h, IRQ1_MASK4, 2, 2).await?;
        }
        if status[2] & 2 != 0 {
            io.write(h, IRQ1_STATUS3, 2).await?;
            if self.cfg.boost.sharing == Sharing::Passive {
                io.write(h, GPIO_PAD_CONTROL, 0x0202_0000).await?;
                io.update(h, PWR_CTRL3, 0x100, 0x100).await?;
            }
        }
        for (bit, release) in [
            (AMP_SHORT, 2),
            (TEMP_WARN, 0x20),
            (TEMP_ERR, 0x40),
            (BST_OVP, 8),
            (BST_UVP, 0x10),
            (BST_SHORT, 4),
        ] {
            if status[0] & bit == 0 {
                continue;
            }
            let boost = bit & (BST_OVP | BST_UVP | BST_SHORT) != 0;
            if boost {
                checked(io, h, PWR_CTRL2, 0x30, 0).await?;
            }
            io.write(h, IRQ1_STATUS1, bit).await?;
            for v in [0, release, 0] {
                io.write(h, PROTECT_REL_ERR_IGN, v).await?;
            }
            if live(io.read(h, PROTECT_REL_ERR_IGN).await?)? & release != 0 {
                return Err(Error::Device(Fault::Readback(PROTECT_REL_ERR_IGN.offset)));
            }
            if boost && self.cfg.boost.sharing != Sharing::Passive {
                checked(io, h, PWR_CTRL2, 0x30, 0x20).await?;
            }
        }
        report.event = if status[1] & MBOX_WR != 0 {
            let message = io.read(h, DSP_VIRT2_MBOX_3).await?;
            io.write(h, IRQ1_STATUS2, MBOX_WR).await?;
            Some(Event::decode(message))
        } else {
            None
        };
        Ok(())
    }
}
