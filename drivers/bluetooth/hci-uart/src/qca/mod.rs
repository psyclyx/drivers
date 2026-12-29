//! WCN3990 UART setup over Qualcomm's EDL command protocol. The later
//! radios have their own path in the items of `wcn`.
//!
//! linux: hci_qca.c, qca_setup, qca_set_speed and qca_recv_event,
//! btqca.c, qca_read_soc_version, qca_tlv_send_segment and qca_uart_setup.
mod peri;
mod power;
mod wcn;
pub use peri::{Shared, Started};
pub use power::{Level, Plan, Power, PowerState, PowerTiming, Supply};
pub use wcn::{Board, Booted, Carried, Chip, Files, Image, Label, Versions, WCN786X};

use crate::{
    Controller, Detected, Fault, Identity, Invalid, Result, State,
    ctrl::{Reply, drain},
    error::serial,
    ibs::Ibs,
    transport::Power as Runtime,
    wire::{
        Protocol,
        qca::{Baud, Layout, Mode, Nvm, Patch, SEGMENT, Version},
    },
};
use bt_hci::{BdAddr, Opcode, Quirks};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use uart::{Flow, Line, Uart};

pub(crate) const EDL: Opcode = Opcode(0xfc00);
const BAUD: Opcode = Opcode(0xfc48);
const BOOT: Line = Line::new(Baud::BOOT.rate(), Flow::RtsCts);

/// Firmware policy after reading the ROM revision.
#[derive(Debug, Clone, Copy)]
pub enum Firmware<'a> {
    /// Keep the ROM firmware with no in-band sleep.
    Rom(Baud),
    /// Send the paired, caller-authenticated files. NVM determines
    /// operational speed and sleep policy.
    Download {
        /// Bluetooth RAM patch matching the ROM.
        patch: Patch<'a>,
        /// Prepared Bluetooth NVM.
        nvm: Nvm<'a>,
    },
}
impl Controller<'_> {
    /// Query version at the power-on baud. The host supplies a clean RX
    /// FIFO after the power sequence, as on qca_port_reopen.
    pub async fn probe_qca<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<Version> {
        self.begin(h, Protocol::Qca)?;
        let version = self.read_qca_version(u, h).await;
        self.identified(h, version.map(Identity::Qca))?;
        version
    }
    async fn read_qca_version<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<Version> {
        u.set_line(h, BOOT).await.map_err(serial)?;
        self.emit(u, h, EDL, &[], &[0x19]).await?;
        Version::parse(self.response(u, h, Reply::Vendor(EDL)).await?)
    }
    /// Baud transition, firmware download, HCI Reset and optional
    /// platform address provisioning. In-band sleep starts only after
    /// the last setup command has completed.
    pub async fn load_qca<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        fw: Firmware<'_>,
        public: Option<BdAddr>,
    ) -> Result<Detected> {
        let Some(Identity::Qca(version)) = self.id else {
            return Err(Invalid::State.into());
        };
        if self.state != State::Identified {
            return Err(Invalid::State.into());
        }
        if public.is_some_and(|a| a.is_any() || a == BdAddr::NONE) {
            return Err(Invalid::Address.into());
        }
        if let Firmware::Download { patch, .. } = fw {
            patch.tlv()?;
        }
        if let Firmware::Download { patch, nvm } = fw
            && (!patch.matches(version) || nvm.layout() != Layout::Wcn3990)
        {
            return Err(Invalid::Version.into());
        }
        enter(h, &mut self.state, State::Loading);
        let r = self.qca_setup(u, h, version, fw, public).await;
        self.finish(h, r)
    }
    async fn qca_setup<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        mut version: Version,
        fw: Firmware<'_>,
        public: Option<BdAddr>,
    ) -> Result<Detected> {
        let (baud, ibs, factory) = match fw {
            Firmware::Rom(speed) => (speed, false, None),
            Firmware::Download { nvm, .. } => (nvm.baud(), nvm.ibs(), nvm.factory()),
        };
        if baud != Baud::BOOT {
            self.baud_qca(u, h, baud).await?;
        }
        if let Firmware::Download { patch, nvm } = fw {
            self.download(u, h, patch.bytes(), patch.mode()).await?;
            self.download(u, h, nvm.bytes(), Mode::Both).await?;
            version.patch = patch.revision();
        }
        self.command(u, h, Opcode::RESET, &[]).await?;
        if let Some(addr) = public {
            // linux: qca_set_bdaddr sends the address in display order.
            self.command(u, h, Opcode(0xfc14), &addr.swapped().0)
                .await?;
        }
        let address = self.address(u, h).await?;
        if public.is_some_and(|a| a != address) {
            return Err(Fault::Address.into());
        }
        let mut quirks = Quirks::NONE;
        if address.is_any()
            || address == BdAddr::NONE
            || (public.is_none() && Some(address) == factory)
        {
            quirks = Quirks::USE_BDADDR_PROPERTY;
        }
        if ibs {
            self.power = Runtime::InBand(Ibs::new(self.cfg.ibs()));
        }
        Ok(Detected {
            identity: Identity::Qca(version),
            address: Some(address),
            quirks,
            line: Line::new(baud.rate(), Flow::RtsCts),
        })
    }
    async fn baud_qca<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        baud: Baud,
    ) -> Result<()> {
        // The version event is followed by a completion. Changing speed
        // under it would lose a part and leave the rest to the decoder.
        self.quiesce(u, h).await?;
        // WCN3990 answers at the new baud. Deassert RTS before sending
        // and keep it inactive until the host can receive that speed.
        u.set_line(
            h,
            Line {
                flow: Flow::Hold,
                ..BOOT
            },
        )
        .await
        .map_err(serial)?;
        self.emit(u, h, BAUD, &[], &[baud.code()]).await?;
        drain(u, h, self.cfg.timeouts.output).await?;
        wait::delay(h, self.cfg.timeouts.speed_change).await;
        u.set_line(h, Line::new(baud.rate(), Flow::Hold))
            .await
            .map_err(serial)?;
        u.set_line(h, Line::new(baud.rate(), Flow::RtsCts))
            .await
            .map_err(serial)?;
        let reply = self.response(u, h, Reply::Speed).await?;
        match reply {
            [0x92, 1, ..] | [0, 0x92, ..] => Ok(()),
            [0x92, status, ..] => Err(Fault::Status(*status).into()),
            _ => Err(Fault::Reply.into()),
        }
    }
    async fn download<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        bytes: &[u8],
        mode: Mode,
    ) -> Result<()> {
        let mut chunks = bytes.chunks(SEGMENT);
        while let Some(chunk) = chunks.next() {
            self.emit(u, h, EDL, &[0x1e, chunk.len() as u8], chunk)
                .await?;
            if mode.vendor(chunks.len() == 0) {
                match self.response(u, h, Reply::Vendor(EDL)).await? {
                    [0, 4, 0] => {}
                    [0, 4, code] => return Err(Fault::Status(*code).into()),
                    _ => return Err(Fault::Reply.into()),
                }
            } else if mode == Mode::SkipVendor {
                self.response(u, h, Reply::Complete(EDL)).await?;
            }
        }
        Ok(())
    }
}
