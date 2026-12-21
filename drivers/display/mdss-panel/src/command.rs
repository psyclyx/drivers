//! Borrowed MDSS packet sets. linux: dsi_panel_create_cmd_packets.
use crate::{Error, Invalid, Result, Unsupported, error::bus};
use dsi::{Channel, Dsi, Flags, Message};
use hw::{Diag, Sleep, time::ms};

/// One validated packet and its post-transfer delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command<'a> {
    /// On-wire transaction.
    pub message: Message<'a>,
    /// Minimum delay before issuing the next command.
    pub wait_ms: u8,
}
/// A command table from a panel description, including its signaling mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Set<'a> {
    /// Sequence of seven-byte descriptors and their payloads.
    pub bytes: &'a [u8],
    /// Send all commands in low-power mode.
    pub lp: bool,
}
pub(crate) const fn count(hi: u8, lo: u8) -> usize {
    u16::from_be_bytes([hi, lo]) as usize
}
impl<'a> Set<'a> {
    /// No packets.
    pub const EMPTY: Self = Self {
        bytes: &[],
        lp: false,
    };
    /// Decode one descriptor and hand back the unconsumed tail.
    pub fn split(self) -> Result<Option<(Command<'a>, Self)>> {
        if self.bytes.is_empty() {
            return Ok(None);
        }
        let (h, body) = self
            .bytes
            .split_first_chunk::<7>()
            .ok_or(Error::Invalid(Invalid::Header))?;
        let [kind, last, vc, flags, wait_ms, hi, lo] = *h;
        if last > 1 {
            return Err(Error::Invalid(Invalid::Header));
        }
        let channel = Channel::new(vc).ok_or(Error::Invalid(Invalid::Header))?;
        if flags & !0xb != 0 {
            return Err(Error::Unsupported(Unsupported::Flags(flags)));
        }
        let (bytes, tail) = body
            .split_at_checked(count(hi, lo))
            .ok_or(Error::Invalid(Invalid::Header))?;
        let flags = Flags {
            lp: self.lp || flags & 2 != 0,
            ack: flags & 1 != 0,
            last: last == 1 || flags & 8 != 0,
        };
        let message = Message {
            channel,
            kind,
            bytes,
            flags,
        };
        message
            .header(usize::from(message.read()))
            .map_err(|_| Error::Invalid(Invalid::Packet))?;
        Ok(Some((
            Command { message, wait_ms },
            Self {
                bytes: tail,
                ..self
            },
        )))
    }
    /// Validate an entire write program before any hardware changes.
    pub fn validate(mut self) -> Result<usize> {
        let mut n = 0;
        while let Some((cmd, tail)) = self.split()? {
            if cmd.message.read() {
                return Err(Error::Invalid(Invalid::Packet));
            }
            n += 1;
            self = tail;
        }
        Ok(n)
    }
    /// A single read command with its own signaling and acknowledgment flags.
    pub fn reader(self) -> Result<Command<'a>> {
        match self.split()? {
            Some((cmd, tail)) if cmd.message.read() && tail.bytes.is_empty() => Ok(cmd),
            _ => Err(Error::Invalid(Invalid::Check)),
        }
    }
    /// Validate and send all packets. Delays use a clock deadline so an
    /// unrelated interrupt cannot shorten a panel's minimum settling time.
    /// For cancellation or transport recovery use [Self::send_with].
    pub async fn send<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.send_with(b, h, &mut dsi::Dwell::default()).await
    }
    /// Like [Self::send] but keep outstanding post-transfer delays across
    /// cancellation. Settle the same guard before external reset.
    pub async fn send_with<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        mut self,
        b: &mut B,
        h: &H,
        dwell: &mut dsi::Dwell,
    ) -> Result<()> {
        self.validate()?;
        while let Some((mut cmd, tail)) = self.split()? {
            // Closed programs cannot leave writes buffered across a sleep,
            // a turnaround or the boundary with an unrelated command set.
            cmd.message.flags.last |= tail.bytes.is_empty();
            cmd.execute_with(b, h, &mut [], dwell).await?;
            self = tail;
        }
        Ok(())
    }
}
impl Command<'_> {
    /// Run a single command with an exactly sized output for reads.
    /// For cancellation or transport recovery use [Self::execute_with].
    pub async fn execute<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        rx: &mut [u8],
    ) -> Result<()> {
        self.execute_with(b, h, rx, &mut dsi::Dwell::default())
            .await
    }
    /// Execute using a persistent guard for cancellation recovery.
    pub async fn execute_with<B: Dsi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        rx: &mut [u8],
        dwell: &mut dsi::Dwell,
    ) -> Result<()> {
        self.message
            .header(rx.len())
            .map_err(|_| Error::Invalid(Invalid::Packet))?;
        let mut message = self.message;
        message.flags.last |= message.flags.ack;
        let n = dwell
            .transfer(b, h, message, rx, ms(u64::from(self.wait_ms)))
            .await
            .map_err(bus)?;
        if n != rx.len() {
            return Err(Error::Device(crate::Fault::Short));
        }
        Ok(())
    }
}
