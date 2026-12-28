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
    /// Send this packet in the blanking of a running panel. Set up the
    /// command window of the host for programs which use it.
    /// linux: MIPI_DSI_MSG_CMD_DMA_SCHED.
    pub blanked: bool,
}
/// Meaning of the second and fourth descriptor bytes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Dialect {
    /// The second byte or flag 3 ends a batch.
    #[default]
    Last,
    /// Every packet ends a batch unless flag 6 is set. The second byte
    /// selects the controller of a split link and has to be zero.
    /// Flag 5 asks for a transfer between two frames, see [Command::blanked].
    /// linux: sm8850 dsi_panel_create_cmd_packets, MIPI_DSI_MSG_BATCH_COMMAND.
    Batch,
}
impl Dialect {
    /// Whether the packet ends its batch.
    const fn last(self, second: u8, flags: u8) -> Result<bool> {
        let (limit, known) = match self {
            Self::Last => (1, 0xb),
            Self::Batch => (0, 0x63),
        };
        if second > limit {
            return Err(Error::Invalid(Invalid::Header));
        }
        if flags & !known != 0 {
            return Err(Error::Unsupported(Unsupported::Flags(flags)));
        }
        Ok(match self {
            Self::Last => second == 1 || flags & 8 != 0,
            Self::Batch => flags & 0x40 == 0,
        })
    }
}
/// A command table from a panel description, including its signaling mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Set<'a> {
    /// Sequence of seven-byte descriptors and their payloads.
    pub bytes: &'a [u8],
    /// Send all commands in low-power mode.
    pub lp: bool,
    /// Descriptor revision.
    pub dialect: Dialect,
}
pub(crate) const fn count(hi: u8, lo: u8) -> usize {
    u16::from_be_bytes([hi, lo]) as usize
}
impl<'a> Set<'a> {
    /// No packets.
    pub const EMPTY: Self = Self {
        bytes: &[],
        lp: false,
        dialect: Dialect::Last,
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
        let [kind, second, vc, raw, wait_ms, hi, lo] = *h;
        let channel = Channel::new(vc).ok_or(Error::Invalid(Invalid::Header))?;
        let last = self.dialect.last(second, raw)?;
        let (bytes, tail) = body
            .split_at_checked(count(hi, lo))
            .ok_or(Error::Invalid(Invalid::Header))?;
        let flags = Flags {
            lp: self.lp || raw & 2 != 0,
            ack: raw & 1 != 0,
            last,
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
            Command {
                message,
                wait_ms,
                blanked: self.dialect == Dialect::Batch && raw & 0x20 != 0,
            },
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
