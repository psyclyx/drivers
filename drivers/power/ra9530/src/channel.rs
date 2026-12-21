//! Bidirectional communication channel and short proprietary packets.
use crate::{
    Controller, Error, Fault, Invalid, Mode, Result, State, Wait,
    regs::{
        CC_ERROR, CC_READ_SIZE, CC_RECEIVED, CC_SENT, CC_WRITE_SIZE, CC_WRITE_TYPE, CHARGE_STAT,
        COM_CCACTIVATE, COM_PACKET_TYPE, COM_SEND_CSP, COM_SEND_PP, DATA_BUF_READ_START,
        DATA_BUF_WRITE_START, INT, PP_RECEIVED, PP_RECV, PP_SEND, PP_SENT, PROTECTION,
        RX_CONNECTED, STATUS, TX_CONFLICT, TX_PING_OCP,
    },
    wire,
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait::Paced};
use i2c::I2c;
/// One data RAM window.
pub const CAPACITY: usize = 1024;
/// Payload type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Bidirectional communication.
    Data = 0x13,
    /// Authentication data transfer.
    Authentication = 2,
}

/// CC_WRITE_TYPE packs a five-bit type followed by an eleven-bit
/// big-endian length. CC_WRITE_SIZE holds the same length little-endian.
pub const fn header(kind: Kind, len: usize) -> Option<[u8; 2]> {
    if len == 0 || len > CAPACITY {
        return None;
    }
    Some([((kind as u8) << 3) | ((len >> 8) as u8), len as u8])
}
impl Controller {
    async fn complete<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        expected: u16,
        bound: Bound,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Message, bound);
        loop {
            let flags = self.word(b, h, INT).await?;
            let faults = flags
                & if expected == PP_SENT {
                    PROTECTION | TX_CONFLICT | TX_PING_OCP
                } else {
                    PROTECTION
                };
            if faults != 0 {
                return Err(Error::Device(Fault::Protection(faults)));
            }
            if flags & CC_ERROR != 0 {
                return Err(Error::Device(Fault::Channel));
            }
            if flags & expected != 0 {
                self.clear(b, h, expected).await?;
                return poll.ready(Ok(()));
            }
            poll.not_yet(flags).await?;
        }
    }
    /// Stage the entire message before activating the channel. A partial
    /// RAM write cannot publish a packet. Consume only the completion bit.
    pub async fn send<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        kind: Kind,
        input: &[u8],
    ) -> Result<()> {
        self.rx()?;
        let size = header(kind, input.len()).ok_or(Error::Invalid(Invalid::Buffer))?;
        if !self.read_mode(b, h).await?.receiving() {
            return Err(Error::Device(Fault::Lost));
        }
        let success = self.state;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.clear(b, h, CC_SENT | CC_ERROR).await?;
            for (idx, part) in input.chunks(32).enumerate() {
                self.write(b, h, DATA_BUF_WRITE_START + (idx * 32) as u16, part)
                    .await?;
            }
            self.write(b, h, CC_WRITE_TYPE, &size).await?;
            self.set(b, h, CC_WRITE_SIZE, input.len() as u16).await?;
            self.command(b, h, COM_CCACTIVATE).await?;
            self.complete(b, h, CC_SENT, self.cfg.timeouts.channel)
                .await
        }
        .await;
        self.finish(h, r, success)
    }
    /// Reset the bidirectional communication channel if the peer supports it.
    pub async fn reset_channel<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.rx()?;
        let success = self.state;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.clear(b, h, CC_SENT | CC_ERROR).await?;
            self.write(b, h, CC_WRITE_TYPE, &[0xa8, 0]).await?;
            self.set(b, h, CC_WRITE_SIZE, 0).await?;
            self.command(b, h, COM_CCACTIVATE).await?;
            self.complete(b, h, CC_SENT, self.cfg.timeouts.reset).await
        }
        .await;
        self.finish(h, r, success)
    }
    /// Read the inbound data window before acknowledging CC_RECEIVED.
    /// A short output buffer consumes nothing.
    pub async fn message<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        out: &mut [u8],
    ) -> Result<usize> {
        self.rx()?;
        if self.word(b, h, INT).await? & CC_RECEIVED == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        let length = self.word(b, h, CC_READ_SIZE).await?;
        let n = usize::from(length);
        if n == 0 || n > CAPACITY {
            return Err(Error::Device(Fault::Length(length)));
        }
        let buf = out.get_mut(..n).ok_or(Error::Invalid(Invalid::Buffer))?;
        for (idx, part) in buf.chunks_mut(32).enumerate() {
            self.bytes(b, h, DATA_BUF_READ_START + (idx * 32) as u16, part)
                .await?;
        }
        Ok(n)
    }
    /// Read one proprietary packet. The receiver strips the Qi checksum.
    /// Proprietary payload CRCs, if present, are retained.
    pub async fn packet<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        out: &mut [u8],
    ) -> Result<usize> {
        self.active()?;
        if self.word(b, h, INT).await? & PP_RECEIVED == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        let mut packet = [0; 16];
        self.bytes(b, h, PP_RECV, &mut packet).await?;
        let n = wire::message_len(packet[0]) + 1;
        if n > packet.len() {
            return Err(Error::Device(Fault::Length(n as u16)));
        }
        out.get_mut(..n)
            .ok_or(Error::Invalid(Invalid::Buffer))?
            .copy_from_slice(&packet[..n]);
        Ok(n)
    }
    /// Transmit a complete short proprietary packet. The six-byte TX
    /// window ends immediately before the transmitter current limit.
    pub async fn send_packet<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        packet: &[u8],
    ) -> Result<()> {
        if self.state != State::Transmitting {
            return Err(Error::Invalid(Invalid::State));
        }
        if packet.is_empty() || packet.len() > 6 || packet.len() != wire::message_len(packet[0]) + 1
        {
            return Err(Error::Invalid(Invalid::Packet));
        }
        if self.read_mode(b, h).await? != Mode::Transmit
            || self.word(b, h, STATUS).await? & RX_CONNECTED == 0
        {
            return Err(Error::Device(Fault::Lost));
        }
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.clear(b, h, PP_SENT | CC_ERROR).await?;
            self.write(b, h, COM_PACKET_TYPE, &[0x80]).await?;
            self.write(b, h, PP_SEND, packet).await?;
            self.command(b, h, COM_SEND_PP).await?;
            self.complete(b, h, PP_SENT, self.cfg.timeouts.channel)
                .await
        }
        .await;
        self.finish(h, r, State::Transmitting)
    }
    /// Report charge percentage to the peer. In transmit mode use the
    /// proprietary charge-status packet with payload CRC.
    pub async fn charge_status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        percent: u8,
    ) -> Result<()> {
        self.active()?;
        if percent > 100 {
            return Err(Error::Invalid(Invalid::Packet));
        }
        if self.state == State::Transmitting {
            return self.send_packet(b, h, &wire::charge_packet(percent)?).await;
        }
        self.write(b, h, CHARGE_STAT, &[percent]).await?;
        self.command(b, h, COM_SEND_CSP).await
    }
}
