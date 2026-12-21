//! Host-primary TouchComm read and command state machines. Firmware
//! payloads go directly into caller memory, including continued reads.
use crate::endpoint::{Config, Endpoint};
use crate::{Error, Fault, Invalid, Result, Unsupported, Wait, wire};
use core::time::Duration;
use hw::{Diag, Sleep, wait::Paced};

/// Protocol selected from the startup packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// Marker and padding with optional CRC and extra return code.
    V1,
    /// Header CRC6, sequence toggle, CRC16 and GET_REPORT.
    V2,
}

const MARKER: u8 = 0xa5;
const ACK: u8 = 7;
const GET_REPORT: u8 = 10;
const IDENTIFY: u8 = 2;
const STARTUP: u8 = 0x10;
const MAX_READ: usize = 2048;
const PACKET: Error = Error::Device(Fault::Packet);
const SMALL: Error = Error::Invalid(Invalid::Buffer);

pub(crate) struct Session {
    pub config: Config,
    pub max_write: usize,
    pub protocol: Protocol,
    sequence: bool,
    crc: bool,
    rc: bool,
    size: usize,
}
impl Session {
    pub(crate) const fn new(config: Config) -> Self {
        Self {
            config,
            max_write: MAX_READ,
            protocol: Protocol::V1,
            sequence: false,
            crc: false,
            rc: false,
            size: MAX_READ,
        }
    }
}
pub(crate) struct Link<'a, E, B: ?Sized, H: ?Sized> {
    pub session: &'a mut Session,
    pub endpoint: &'a mut E,
    pub adapter: &'a mut B,
    pub h: &'a H,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Message {
    pub code: u8,
    pub len: usize,
}

impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    async fn read(&mut self, parts: [&mut [u8]; 3]) -> Result<()> {
        self.endpoint
            .receive(self.adapter, self.h, parts, &self.session.config)
            .await
    }
    async fn send(&mut self, parts: [&[u8]; 3]) -> Result<()> {
        self.endpoint
            .send(self.adapter, self.h, parts, &self.session.config)
            .await
    }
    async fn header(&mut self) -> Result<[u8; 4]> {
        let mut h = [0; 4];
        self.read([&mut h, &mut [], &mut []]).await?;
        if h == [255; 4] {
            return Err(Error::Gone);
        }
        Ok(h)
    }
    async fn v1_send(&mut self, cmd: u8, payload: &[u8]) -> Result<()> {
        let [lo, hi] = u16::try_from(payload.len())
            .map_err(|_| SMALL)?
            .to_le_bytes();
        let header = [cmd, lo, hi];
        let crc = wire::crc16(wire::crc16(0xffff, &header), payload).to_le_bytes();
        let trailer = if self.session.crc { &crc[..] } else { &[] };
        let limit = self.session.max_write;
        // Reserve space for the trailer even when a command needs
        // continuation packets. The CRC covers the original message.
        if limit < header.len() + trailer.len() {
            return Err(SMALL);
        }
        let mut cfg = self.session.config;
        if matches!(cmd, 4 | 0x11 | 0x12 | 0x14 | 0x1f) {
            // A transfer failure can occur after an unknown prefix.
            cfg.retries.i2c = 0;
        }
        let mut head = &header[..];
        let mut left = payload;
        loop {
            let n = left.len().min(limit - head.len() - trailer.len());
            let (now, next) = left.split_at(n);
            let last = next.is_empty();
            self.endpoint
                .send(
                    self.adapter,
                    self.h,
                    [head, now, if last { trailer } else { &[] }],
                    &cfg,
                )
                .await?;
            if last {
                return Ok(());
            }
            left = next;
            head = &[1];
            hw::wait::delay(self.h, self.session.config.timeouts.continuation).await;
        }
    }
    async fn v1_receive(
        &mut self,
        header: [u8; 4],
        out: &mut [u8],
        detect: bool,
    ) -> Result<Message> {
        let [marker, code, lo, hi] = header;
        if marker != MARKER {
            return Err(PACKET);
        }
        let len = usize::from(u16::from_le_bytes([lo, hi]));
        let payload = out.get_mut(..len).ok_or(SMALL)?;
        if len != 0 {
            let mut end = [0; 5];
            let tail = if detect {
                5
            } else {
                let flags = 2 * usize::from(self.session.crc) + usize::from(self.session.rc);
                1 + flags + usize::from(flags != 0)
            };
            let mut offset = 0;
            while offset < len + tail {
                // Legacy firmware omits a lone padding byte.
                if E::LEGACY && offset == len && tail == 1 {
                    end[0] = 0x5a;
                    break;
                }
                let (body, trailer) = wire::continuation(self.session.size, len, tail, offset);
                let mut prefix = [0; 2];
                offset = body.end + trailer.end;
                self.read([&mut prefix, &mut payload[body], &mut end[trailer]])
                    .await?;
                if prefix != [MARKER, 3] {
                    return Err(PACKET);
                }
            }
            if end[0] != 0x5a {
                return Err(PACKET);
            }
            if detect {
                self.session.crc = end[1..3] != [0x5a; 2];
                self.session.rc = end[3] != 0x5a;
            }
        }
        Ok(Message { code, len })
    }

    fn check(&self, h: [u8; 4]) -> Result<()> {
        if !wire::valid(h) {
            return Err(Error::Device(Fault::Crc));
        }
        if (h[3] & 64 != 0) != self.session.sequence {
            return Err(Error::Device(Fault::Sequence));
        }
        Ok(())
    }
    async fn v2_write(&mut self, cmd: u8, data: &[u8], repeat: bool) -> Result<()> {
        if !repeat {
            self.session.sequence = !self.session.sequence;
        }
        let head = wire::header(cmd, data.len() as u16, self.session.sequence);
        let crc = wire::crc16(wire::crc16(0xffff, &head), data).to_be_bytes();
        let tail = if data.is_empty() { &[][..] } else { &crc };
        self.send([&head, data, tail]).await
    }
    async fn v2_head(&mut self, cmd: u8, payload: &[u8]) -> Result<[u8; 4]> {
        // Retry the same command with the same sequence bit.
        if payload.len().saturating_add(6) > self.session.max_write {
            return Err(Unsupported::Geometry.into());
        }
        // A lost acknowledgement can leave a destructive command in
        // flight. Never reissue reset, switch, erase or flash writes.
        let retries = if matches!(cmd, 4 | 0x11 | 0x12 | 0x14 | 0x1f) {
            0
        } else {
            self.session.config.retries.response
        };
        for retry in 0..=retries {
            self.v2_write(cmd, payload, retry != 0).await?;
            hw::wait::delay(self.h, self.session.config.timeouts.v2).await;
            let h = self.header().await?;
            let r = self.check(h);
            if retry < retries && (r.is_err() || matches!(h[0], 8 | 0xfe)) {
                continue;
            }
            r?;
            return Ok(h);
        }
        Err(PACKET)
    }
    async fn v2_chunk(&mut self, chunk: &mut [u8], ack: bool) -> Result<()> {
        let retries = self.session.config.retries.response;
        for retry in 0..=retries {
            if ack || retry != 0 {
                self.v2_write(ACK, &[], retry != 0).await?;
            }
            let mut h = [0; 4];
            let mut crc = [0; 2];
            self.read([&mut h, chunk, &mut crc]).await?;
            if h == [255; 4] {
                return Err(Error::Gone);
            }
            let expected = wire::crc16(wire::crc16(0xffff, &h), chunk);
            if self.check(h).is_ok()
                && h[0] == 3
                && wire::length(h) >= chunk.len()
                && expected == u16::from_be_bytes(crc)
            {
                return Ok(());
            }
            if retry == retries {
                self.check(h)?;
                return Err(Error::Device(Fault::Crc));
            }
        }
        Err(PACKET)
    }

    async fn request(
        &mut self,
        cmd: u8,
        data: &[u8],
        out: &mut [u8],
        initial: Duration,
    ) -> Result<Message> {
        if self.session.protocol == Protocol::V1 {
            if cmd != GET_REPORT {
                self.v1_send(cmd, data).await?;
                hw::wait::delay(self.h, self.session.config.timeouts.v1.max(initial)).await;
            }
            let h = self.header().await?;
            return self.v1_receive(h, out, false).await;
        }
        let header = self.v2_head(cmd, data).await?;
        let len = wire::length(header);
        let dest = out.get_mut(..len).ok_or(SMALL)?;
        for (i, chunk) in dest.chunks_mut(self.session.size - 6).enumerate() {
            self.v2_chunk(chunk, i != 0).await?;
        }
        Ok(Message {
            code: header[0],
            len,
        })
    }

    /// Consume a pending identify after an external reset on this bus.
    pub(crate) async fn startup(&mut self, out: &mut [u8]) -> Result<usize> {
        let reply = self.request(GET_REPORT, &[], out, Duration::ZERO).await?;
        if reply.code != STARTUP {
            return Err(Fault::Status(reply.code).into());
        }
        Ok(reply.len)
    }

    pub(crate) async fn report(&mut self, out: &mut [u8]) -> Result<Message> {
        let reply = self.request(GET_REPORT, &[], out, Duration::ZERO).await?;
        match reply.code {
            STARTUP => Err(Error::Device(Fault::Reset)),
            0 | 4 | 0x11..=0xfd => Ok(reply),
            other => Err(Error::Device(Fault::Status(other))),
        }
    }
    pub(crate) async fn command(&mut self, cmd: u8, data: &[u8], out: &mut [u8]) -> Result<usize> {
        self.command_after(cmd, data, out, Duration::ZERO).await
    }

    pub(crate) async fn command_after(
        &mut self,
        cmd: u8,
        data: &[u8],
        out: &mut [u8],
        initial: Duration,
    ) -> Result<usize> {
        self.response(cmd, data, out, initial).await.map(|m| m.len)
    }

    pub(crate) async fn response(
        &mut self,
        cmd: u8,
        data: &[u8],
        out: &mut [u8],
        initial: Duration,
    ) -> Result<Message> {
        let bound = self.session.config.timeouts.response;
        let mut poll = Paced::start(
            self.h,
            Wait::Response,
            bound.with_limit(bound.limit.saturating_add(initial)),
        );
        let mut msg = self.request(cmd, data, out, initial).await?;
        if self.session.protocol == Protocol::V2 && matches!(msg.code, 0 | 4 | 7) {
            hw::wait::delay(self.h, initial).await;
        }
        loop {
            match msg.code {
                1 => return poll.ready(Ok(msg)),
                // Legacy host-download config replies can retain a
                // retryable firmware status in a STATUS_ERROR packet.
                0x0f if cmd == 0x30 && msg.len >= 2 => return poll.ready(Ok(msg)),
                STARTUP if matches!(cmd, IDENTIFY | 4 | 0x14 | 0x1f) => {
                    return poll.ready(Ok(msg));
                }
                STARTUP => return Err(Error::Device(Fault::Reset)),
                0 | 4 | 7 | 0x11..=0xfd => poll.not_yet(msg.code).await?,
                other => return Err(Error::Device(Fault::Status(other))),
            }
            msg = self.request(GET_REPORT, &[], out, Duration::ZERO).await?;
        }
    }

    pub(crate) async fn detect(&mut self, out: &mut [u8]) -> Result<usize> {
        let cap = self.endpoint.capacity().min(MAX_READ);
        if cap < 4 || !E::LEGACY && cap <= 6 {
            return Err(SMALL);
        }
        self.session.size = cap;
        self.session.max_write = cap;
        // SPI probes with a single byte. The I²C part has an
        // unsolicited startup report after the external reset.
        if !E::LEGACY {
            self.send([&[IDENTIFY], &[], &[]]).await?;
        }
        let h = self.header().await?;
        if !E::LEGACY && wire::valid(h) {
            self.session.protocol = Protocol::V2;
            let msg = self.request(GET_REPORT, &[], out, Duration::ZERO).await?;
            if msg.code == STARTUP {
                return Ok(msg.len);
            }
        } else if h[0] == MARKER {
            self.session.protocol = Protocol::V1;
            let msg = self.v1_receive(h, out, !E::LEGACY).await?;
            if msg.code == STARTUP {
                return Ok(msg.len);
            }
        } else {
            return Err(PACKET);
        }
        self.command(IDENTIFY, &[], out).await
    }

    pub(crate) async fn limit(&mut self, read: u16, out: &mut [u8]) -> Result<()> {
        if self.session.protocol == Protocol::V2 && read != 0 {
            let limit = usize::from(read).min(self.session.size);
            if limit <= 6 {
                return Err(Error::Unsupported(Unsupported::Geometry));
            }
            self.session.size = limit;
            if limit != MAX_READ {
                self.command(9, &(limit as u16).to_le_bytes(), out).await?;
            }
        }
        Ok(())
    }
}
