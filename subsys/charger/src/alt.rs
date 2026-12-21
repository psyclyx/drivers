//! Structured DisplayPort Alt Mode negotiation on an existing PD port.
//! The host controls lane isolation, the mux, AUX and HPD delivery.
//! Use [`Worker::discover_display`] and [`Display`] for the managed
//! path, or the individual VDM helpers when sequencing externally.
//! linux: `drivers/usb/typec/altmodes/displayport.c`.
use crate::{
    Fault, Invalid, Result, Unsupported,
    error::peer,
    pd::{Phy, Worker},
};
use dp::alt::{Attention, CONFIGURE, Capability, Pin, STATUS_UPDATE, SVID};
use hw::{Diag, Sleep, wait};
use usb_pd::{
    Frame, Message, Revision, Sop,
    vdm::{self, Identity, Kind, Vdm, Version},
};

mod session;
pub use session::{Action, Applied, Config, Display, State};

/// Discovered mode, including the target and one-based mode index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    /// Port or cable destination.
    pub target: Sop,
    /// Version negotiated with this destination.
    pub version: Version,
    /// Enter / Exit mode position.
    pub position: u8,
    /// Partner mode VDO.
    pub capability: Capability,
}
impl Mode {
    /// Pin mask for this destination's role in a source-to-sink link.
    pub const fn pins(self) -> u8 {
        match self.target {
            Sop::Partner => self.capability.sink_pins(),
            Sop::Prime => self.capability.cable_pins(),
            _ => 0,
        }
    }
    fn command(self, command: u8) -> Vdm {
        Vdm {
            svid: SVID,
            position: self.position,
            version: self.version,
            kind: Kind::Init,
            command,
        }
    }
    /// Check target, SVID, command and position before delivering HPD.
    pub fn attention(self, f: &Frame) -> Result<Attention> {
        let v = Vdm::parse(&f.message).map_err(peer)?;
        if f.target != self.target || v != self.command(vdm::ATTENTION) || f.message.count() != 2 {
            return Err(Fault::Vendor.into());
        }
        Ok(Attention(f.message.object(1).ok_or(Fault::Vendor)?))
    }
}

struct Modes {
    target: Sop,
    version: Version,
    message: Message,
}
impl Modes {
    fn supporting(&self, pin: Pin) -> Option<Mode> {
        (1..self.message.count()).find_map(|position| {
            let mode = Mode {
                target: self.target,
                version: self.version,
                position,
                capability: Capability(self.message.object(usize::from(position))?),
            };
            (mode.pins() & pin as u8 != 0).then_some(mode)
        })
    }
}

/// Repeated SVID requests are permitted when a response has twelve
/// entries and no terminator. Bound these and BUSY responses even for
/// a broken peer.
#[derive(Debug, Clone, Copy)]
pub struct Retries {
    /// Maximum complete SVID pages.
    pub pages: u8,
    /// Maximum retransmissions of a single command after VDM BUSY.
    pub busy: u8,
}
impl Retries {
    /// linux: `SVID_DISCOVERY_MAX` and `VDM_STATE_WAIT_RSP_BUSY`.
    /// Limit repeated delayed retries to two.
    pub const LINUX: Self = Self { pages: 2, busy: 2 };
}

impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    async fn ack(
        &mut self,
        target: Sop,
        v: Vdm,
        objects: &[u32],
        retries: Retries,
    ) -> Result<Message> {
        for attempt in 0..=retries.busy {
            match self.vendor(target, v, objects).await {
                Err(crate::Error::Device(Fault::Wait)) if attempt < retries.busy => {
                    wait::delay(self.h, self.port.vdm_busy()).await;
                }
                r => return r?.ok_or(Fault::Vendor.into()),
            }
        }
        Err(Fault::Wait.into())
    }

    /// Discover a port or cable plug. Preserve the negotiated structured
    /// VDM version for subsequent SVID and mode commands.
    pub async fn identity(&mut self, target: Sop) -> Result<(Identity, Version)> {
        self.discover_identity(target, Retries::LINUX).await
    }
    async fn discover_identity(
        &mut self,
        target: Sop,
        retries: Retries,
    ) -> Result<(Identity, Version)> {
        let roles = self.port().roles();
        if target == Sop::Partner && !roles.host {
            return Err(Invalid::Role.into());
        }
        let version = if roles.revision == Revision::R3 {
            Version::V2
        } else {
            Version::V1
        };
        let q = Vdm {
            svid: vdm::USB_PD,
            version,
            position: 0,
            kind: Kind::Init,
            command: vdm::IDENTITY,
        };
        let m = self.ack(target, q, &[], retries).await?;
        let id = Identity::parse(&Frame { target, message: m }).map_err(peer)?;
        Ok((id, Vdm::parse(&m).map_err(peer)?.version))
    }

    async fn display_modes(&mut self, target: Sop, retries: Retries) -> Result<Modes> {
        if retries.pages == 0 {
            return Err(Invalid::Mode.into());
        }
        let (id, version) = self.discover_identity(target, retries).await?;
        if !id.modal() || target == Sop::Prime && id.cable.is_none() {
            return Err(Unsupported::Mode.into());
        }
        let mut q = Vdm {
            svid: vdm::USB_PD,
            version,
            position: 0,
            kind: Kind::Init,
            command: vdm::SVIDS,
        };
        for _ in 0..retries.pages {
            let m = self.ack(target, q, &[], retries).await?;
            q.version = Vdm::parse(&m).map_err(peer)?.version;
            if vdm::svids(&m).map_err(peer)?.any(|v| v == SVID) {
                let v = Vdm {
                    svid: SVID,
                    command: vdm::MODES,
                    ..q
                };
                let list = self.ack(target, v, &[], retries).await?;
                let version = Vdm::parse(&list).map_err(peer)?.version;
                return Ok(Modes {
                    target,
                    version,
                    message: list,
                });
            }
            if vdm::svids(&m).map_err(peer)?.count() != 12 {
                break;
            }
        }
        Err(Unsupported::Mode.into())
    }
    /// Discover an alternate mode usable by a DP source. Select the first
    /// common pin in the caller's routing preference order.
    pub async fn display(&mut self, preference: &[Pin], retries: Retries) -> Result<(Mode, Pin)> {
        if preference.is_empty() {
            return Err(Invalid::Mode.into());
        }
        let modes = self.display_modes(Sop::Partner, retries).await?;
        preference
            .iter()
            .find_map(|&pin| modes.supporting(pin).map(|mode| (mode, pin)))
            .ok_or(Unsupported::Mode.into())
    }

    // linux: dp_altmode_work. Enter, Exit and DP Configure acknowledgements
    // have just the structured header. Status carries a single status VDO.
    async fn display_command(
        &mut self,
        mode: Mode,
        command: u8,
        objects: &[u32],
        retries: Retries,
    ) -> Result<Message> {
        if !(1..=6).contains(&mode.position) || mode.pins() == 0 {
            return Err(Invalid::Mode.into());
        }
        let m = self
            .ack(mode.target, mode.command(command), objects, retries)
            .await?;
        if m.count() != 1 + u8::from(command == STATUS_UPDATE) {
            return Err(Fault::Vendor.into());
        }
        Ok(m)
    }
    /// Enter the discovered mode. Keep the multiplexer safe until the
    /// Configure response. Exit if later status or configuration fails.
    pub async fn enter_display(&mut self, mode: Mode) -> Result<()> {
        self.display_command(mode, vdm::ENTER, &[], Retries::LINUX)
            .await?;
        Ok(())
    }
    /// Report the local DFP_D connection and query status.
    pub async fn display_status(&mut self, mode: Mode) -> Result<Attention> {
        let m = self
            .display_command(mode, STATUS_UPDATE, &[1], Retries::LINUX)
            .await?;
        Ok(Attention(m.object(1).ok_or(Fault::Vendor)?))
    }
    /// Set a compatible DP pin assignment or return to USB with `None`.
    /// Reconfigure a physical mux only after acknowledgement.
    pub async fn configure_display(&mut self, mode: Mode, pin: Option<Pin>) -> Result<()> {
        if pin.is_some_and(|p| mode.pins() & p as u8 == 0) {
            return Err(Invalid::Mode.into());
        }
        let value = pin.map_or(0, Pin::configure_sink);
        self.display_command(mode, CONFIGURE, &[value], Retries::LINUX)
            .await?;
        Ok(())
    }
    /// Exit after disabling the display and isolating its physical lanes.
    pub async fn exit_display(&mut self, mode: Mode) -> Result<()> {
        self.display_command(mode, vdm::EXIT, &[], Retries::LINUX)
            .await?;
        Ok(())
    }
}
