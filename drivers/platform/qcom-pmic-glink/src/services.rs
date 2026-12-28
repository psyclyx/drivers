//! UCSI mailbox, alternate modes, charger ADC and charger log.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    events::exact,
    link::{Client, PORTS, Role},
    wire::{Frame, HEADER, Header, LOG, op, owner, word},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use ucsi::{
    Command, Mailbox, Version,
    wire::{CONTROL, SIZE_V1, SIZE_V2, VERSION},
};

/// PAN_EN, start alternate mode notifications.
const PAN_EN: u32 = 0x10;
/// PAN_ACK, acknowledge one notification.
const PAN_ACK: u32 = 0x11;

impl<P: Packet + ?Sized> Mailbox for Client<'_, '_, P> {
    type Error = Error;
    /// The firmware returns its whole mailbox for each read. Linux
    /// `pmic_glink_ucsi_read_ack`.
    async fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        offset: usize,
        out: &mut [u8],
    ) -> Result<()> {
        self.require(Role::Router)?;
        let f = Frame::<HEADER>::new(Header::request(owner::UCSI, op::UCSI_READ));
        let bound = self.c.timeouts.ucsi;
        let known = self.c.ucsi_version;
        let b = self.request(h, f.bytes(), None, Wait::Ucsi, bound).await?;
        let size = b.len().wrapping_sub(4);
        if !matches!(size, SIZE_V1 | SIZE_V2) || known.is_some_and(|v| v.mailbox() != size) {
            return Err(Fault::Response.into());
        }
        let (mailbox, status) = b.split_at(size);
        match word(status, 0) {
            Some(0) => (),
            Some(code) => return Err(Fault::Status(code).into()),
            None => return Err(Fault::Response.into()),
        }
        let end = offset.checked_add(out.len());
        let src = end
            .and_then(|end| mailbox.get(offset..end))
            .ok_or(Error::Device(Fault::Response))?;
        out.copy_from_slice(src);
        if offset == VERSION
            && let [low, high, ..] = *out
        {
            let v = Version(u16::from_le_bytes([low, high]));
            // The write size follows the version, so refuse to guess it.
            if !v.known() || v.mailbox() != size {
                return Err(Unsupported::Ucsi(v.0).into());
            }
            self.c.ucsi_version = Some(v);
        }
        Ok(())
    }
    async fn command<H: Sleep + Diag + ?Sized>(&mut self, h: &H, command: Command) -> Result<()> {
        self.require(Role::Router)?;
        let v = self.c.ucsi_version.ok_or(Error::Invalid(Invalid::State))?;
        let mut f =
            Frame::<{ HEADER + SIZE_V2 + 4 }>::new(Header::request(owner::UCSI, op::UCSI_WRITE));
        f.put(HEADER + CONTROL, &command.raw().to_le_bytes());
        // Linux clears earlier completions before a command.
        self.poll(h)?;
        self.c.ucsi_event = false;
        let bound = self.c.timeouts.ucsi;
        let len = HEADER + v.mailbox() + 4;
        let b = self
            .request(h, &f.bytes()[..len], None, Wait::Ucsi, bound)
            .await?;
        status(b)
    }
    fn notified<H: Diag + ?Sized>(&mut self, h: &H) -> Result<bool> {
        self.require(Role::Router)?;
        self.poll(h)?;
        Ok(core::mem::take(&mut self.c.ucsi_event))
    }
}
fn status(b: &[u8]) -> Result<()> {
    match word(exact(b, 4)?, 0) {
        Some(0) => Ok(()),
        Some(code) => Err(Fault::Status(code).into()),
        None => Err(Fault::Response.into()),
    }
}

/// Charger ADC channel, `<bus << 16 | pmic << 8 | channel>` in the device tree.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdcChannel {
    /// PMIC bus.
    pub bus: u32,
    /// PMIC number.
    pub pmic: u32,
    /// Channel number.
    pub channel: u32,
}
/// One conversion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Conversion {
    /// ADC code.
    pub raw: u32,
    /// Firmware conversion of the code.
    pub value: u32,
}

impl<P: Packet + ?Sized> Client<'_, '_, P> {
    async fn altmode<H: Sleep + Diag + ?Sized>(&mut self, h: &H, payload: [u32; 2]) -> Result<()> {
        self.require(Role::Router)?;
        let head = Header::request(owner::ALTMODE, op::ALTMODE_WRITE);
        let f = Frame::<24>::words(head, &payload);
        let bound = self.c.timeouts.altmode;
        self.request(h, f.bytes(), None, Wait::Altmode, bound)
            .await
            .map(|_| ())
    }
    /// Start alternate mode notifications. Repeat after every start.
    /// Linux `pmic_glink_altmode_enable`.
    pub async fn enable_altmode<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.altmode(h, [PAN_EN, 0]).await
    }
    /// Acknowledge a notice after the switches and the display have
    /// followed it. Linux `pmic_glink_altmode_worker`.
    pub async fn ack_altmode<H: Sleep + Diag + ?Sized>(&mut self, h: &H, port: u8) -> Result<()> {
        if usize::from(port) >= PORTS {
            return Err(Invalid::Port(port).into());
        }
        self.altmode(h, [PAN_ACK, u32::from(port)]).await
    }
    /// Convert one ADC channel. `glink-adc.c` runs on the logs channel.
    pub async fn adc<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ch: AdcChannel,
    ) -> Result<Conversion> {
        self.require(Role::Logs)?;
        let head = Header::request(owner::ADC, op::ADC);
        let f = Frame::<24>::words(head, &[ch.bus, ch.pmic, ch.channel]);
        let bound = self.c.timeouts.adc;
        let b = self
            .request(h, f.bytes(), Some(ch.bus), Wait::Adc, bound)
            .await?;
        let b = exact(b, 24)?;
        if word(b, 1) != Some(ch.pmic) || word(b, 2) != Some(ch.channel) {
            return Err(Fault::Response.into());
        }
        match (word(b, 3), word(b, 4), word(b, 5)) {
            (Some(raw), Some(value), Some(0)) => Ok(Conversion { raw, value }),
            (_, _, Some(code)) => Err(Fault::Status(code).into()),
            _ => Err(Fault::Response.into()),
        }
    }
    /// Read a page of the charger log, or of the log kept from start-up.
    /// The text ends at the first zero. An empty slice means no new text.
    pub async fn log<H: Sleep + Diag + ?Sized>(&mut self, h: &H, startup: bool) -> Result<&[u8]> {
        self.require(Role::Logs)?;
        let opcode = if startup { op::LOG_INIT } else { op::LOG_GET };
        let head = Header::request(owner::BATTERY, opcode);
        let f = Frame::<16>::words(head, &[LOG as u32]);
        let bound = self.c.timeouts.log;
        let b = exact(
            self.request(h, f.bytes(), None, Wait::Log, bound).await?,
            LOG,
        )?;
        let end = b.iter().position(|c| *c == 0).unwrap_or(b.len());
        Ok(&b[..end])
    }
    /// Select log categories and level.
    pub async fn set_log<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        categories: u64,
        level: u32,
    ) -> Result<()> {
        self.require(Role::Logs)?;
        // The 64-bit category is aligned to 16 bytes from the start and
        // the structure ends on an 8-byte boundary.
        let mut f = Frame::<32>::new(Header::request(owner::BATTERY, op::LOG_SET));
        f.put(16, &categories.to_le_bytes());
        f.put(24, &level.to_le_bytes());
        let bound = self.c.timeouts.log;
        self.request(h, f.bytes(), None, Wait::Log, bound)
            .await
            .map(|_| ())
    }
}
