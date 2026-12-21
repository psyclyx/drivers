//! Broadcom UART identification, PatchRAM and runtime configuration.
//!
//! linux: btbcm.c, btbcm_initialize, btbcm_patchram and btbcm_finalize.
//! The platform chooses and authenticates the HCD after identification.
//! hci_bcm.c, bcm_setup supplies the speed, PCM and sleep ordering.
mod power;
pub use power::{Event, Irq, IrqHandle, Pins, Power, PowerState, PowerTiming, WakeLines};

use crate::{
    Controller, Detected, Fault, Identity as Device, Invalid, Result, State,
    error::serial,
    transport::Power as Runtime,
    wire::{
        Protocol,
        bcm::{Hcd, Pcm, SleepMode, speed, unprovisioned},
    },
};
use bt_hci::{
    BdAddr, Opcode, Quirks,
    wire::{MAX_NAME_LENGTH, rp::LocalVersion},
};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use uart::{Line, Uart};

/// Hardware identity before or after a patch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Local HCI version and revision.
    pub version: LocalVersion,
    /// Chip ID reported by Read Verbose Config.
    pub chip: u8,
    /// Vendor feature bits.
    pub features: [u8; 8],
}
/// Configuration selected after identifying the controller.
#[derive(Debug, Clone, Copy)]
pub struct Options {
    /// Operational line rate.
    pub baud: u32,
    /// Skip the optional 48 MHz clock command above 3 Mbaud.
    pub no_uart_clock_set: bool,
    /// Program PCM routing when provided.
    pub pcm: Option<Pcm>,
    /// Enable external wake pins for runtime sleep.
    pub sleep: Option<SleepMode>,
    /// Platform-authorized device address when supplied.
    pub address: Option<BdAddr>,
}
impl Options {
    /// Keep native PCM routing, address and continuous power.
    #[must_use]
    pub const fn linux(baud: u32) -> Self {
        Self {
            baud,
            no_uart_clock_set: false,
            pcm: None,
            sleep: None,
            address: None,
        }
    }
}
impl Controller<'_> {
    /// Reset and probe firmware. Supply a local-name buffer if the
    /// loader uses the controller's name as a selection key.
    pub async fn probe_bcm<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        name: Option<&mut [u8; MAX_NAME_LENGTH]>,
    ) -> Result<Identity> {
        self.begin(h, Protocol::Broadcom)?;
        let id = self.bcm_identity(u, h, name).await;
        self.identified(h, id.map(Device::Broadcom))?;
        id
    }
    async fn bcm_identity<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        name: Option<&mut [u8; MAX_NAME_LENGTH]>,
    ) -> Result<Identity> {
        u.set_line(h, self.cfg.line).await.map_err(serial)?;
        let version = self.bcm_reset(u, h).await?;
        let info = self.command(u, h, Opcode(0xfc79), &[]).await?;
        if info.len() != 7 {
            return Err(Fault::Reply.into());
        }
        let chip = info[1];
        let features = self.bcm_features(u, h).await?;
        if let Some(out) = name {
            let p = self.command(u, h, Opcode::READ_LOCAL_NAME, &[]).await?;
            if p.len() != 1 + out.len() {
                return Err(Fault::Reply.into());
            }
            out.copy_from_slice(&p[1..]);
        }
        Ok(Identity {
            version,
            chip,
            features,
        })
    }
    async fn bcm_reset<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<LocalVersion> {
        self.command(u, h, Opcode::RESET, &[]).await?;
        wait::delay(h, self.cfg.timeouts.reset).await;
        let version = self.command(u, h, Opcode::READ_LOCAL_VERSION, &[]).await?;
        LocalVersion::parse(version)
            .filter(|_| version.len() == LocalVersion::SIZE)
            .ok_or_else(|| Fault::Reply.into())
    }
    async fn bcm_features<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<[u8; 8]> {
        let features = self.command(u, h, Opcode(0xfc6e), &[]).await?;
        features[1..].try_into().map_err(|_| Fault::Reply.into())
    }
    /// Load an optional authenticated HCD and configure the operational
    /// interface. On success a [`crate::Port`] can open the transport.
    pub async fn load_bcm<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        patch: Option<Hcd<'_>>,
        options: Options,
    ) -> Result<Detected> {
        let Some(Device::Broadcom(id)) = self.id else {
            return Err(Invalid::State.into());
        };
        if self.state != State::Identified {
            return Err(Invalid::State.into());
        }
        if options.baud == 0 {
            return Err(Invalid::Baud.into());
        }
        if options.address.is_some_and(unprovisioned) {
            return Err(Invalid::Address.into());
        }
        enter(h, &mut self.state, State::Loading);
        let r = self.bcm_setup(u, h, id, patch, options).await;
        self.finish(h, r)
    }
    async fn bcm_setup<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        mut id: Identity,
        patch: Option<Hcd<'_>>,
        options: Options,
    ) -> Result<Detected> {
        if let Some(image) = patch {
            self.command(u, h, Opcode(0xfc2e), &[]).await?;
            wait::delay(h, self.cfg.timeouts.mini).await;
            for (opcode, params) in image.commands() {
                self.command(u, h, opcode, params).await?;
            }
            wait::delay(h, self.cfg.timeouts.patch).await;
            u.set_line(h, self.cfg.line).await.map_err(serial)?;
        }
        let line = Line {
            baud: options.baud,
            ..self.cfg.line
        };
        if line.baud != self.cfg.line.baud {
            if line.baud > 3_000_000 && !options.no_uart_clock_set {
                self.command(u, h, Opcode(0xfc45), &[1]).await?;
            }
            self.command(u, h, Opcode(0xfc18), &speed(line.baud))
                .await?;
            u.set_line(h, line).await.map_err(serial)?;
        }
        if let Some(pcm) = options.pcm {
            if self.command(u, h, Opcode(0xfc1d), &[]).await?.len() != 6 {
                return Err(Fault::Reply.into());
            }
            self.command(u, h, Opcode(0xfc1c), &pcm.bytes()).await?;
        }
        if patch.is_some() {
            id.version = self.bcm_reset(u, h).await?;
            id.features = self.bcm_features(u, h).await?;
        }
        if let Some(public) = options.address {
            self.command(u, h, Opcode(0xfc01), &public.0).await?;
        }
        let address = self.address(u, h).await?;
        if options.address.is_some_and(|a| a != address) {
            return Err(Fault::Address.into());
        }
        let mut quirks = Quirks::STRICT_DUPLICATE_FILTER;
        if unprovisioned(address) {
            quirks = quirks
                .with(Quirks::INVALID_BDADDR)
                .with(Quirks::USE_BDADDR_PROPERTY);
        }
        if let Some(sleep) = options.sleep {
            self.command(u, h, Opcode(0xfc27), &sleep.bytes()).await?;
            self.power = Runtime::OutOfBand {
                awake: true,
                ready: h.now(),
                idle: h.now().saturating_add(self.cfg.timeouts.tx_idle),
            };
        }
        Ok(Detected {
            identity: Device::Broadcom(id),
            address: Some(address),
            quirks,
            line,
        })
    }
}
