//! Independent decoding of both actframe layouts on the DMA ring.
use super::{DISCOVERY, Reply, Station, address};
use hw::ByteSource;

/// One action actually read through a command descriptor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Transmission {
    /// Packet ID in the firmware command.
    pub packet: u32,
    /// Channel number or chanspec as received.
    pub channel: u16,
    /// Dwell in milliseconds.
    pub dwell: u32,
    /// Destination address.
    pub peer: [u8; 6],
    /// BSSID.
    pub bssid: [u8; 6],
    /// Complete Public Action body.
    pub body: Vec<u8>,
}

impl Transmission {
    fn parse(data: &[u8], legacy: bool, chanspec: bool, own: [u8; 6]) -> Result<Self, i16> {
        let (header, peer, packet, body) = if legacy {
            if data.len() != 1828 {
                return Err(-2);
            }
            let n = usize::from(data.u16_at(22));
            if n > 1800 || data[28 + n..].iter().any(|v| *v != 0) {
                return Err(-2);
            }
            (
                &data[..16],
                address(&data[16..])?,
                data.u32_at(24),
                &data[28..28 + n],
            )
        } else {
            if !(52..=1852).contains(&data.len())
                || data.u16_at(0) != 2
                || usize::from(data.u16_at(2)) != data.len()
                || data.u16_at(20) != 0
                || usize::from(data.u16_at(22)) != data.len() - 20
                || data.u16_at(24) != 32
                || data[36..50] != [0; 14]
                || usize::from(data.u16_at(50)) != data.len() - 52
            {
                return Err(-2);
            }
            (
                &data[4..20],
                address(&data[26..])?,
                data.u32_at(32),
                &data[52..],
            )
        };
        let channel = header.u16_at(0);
        let dwell = header.u32_at(4);
        let bssid = header.array_at(8);
        if packet == 0
            || peer == own
            || header.u16_at(2) != 0
            || header.u16_at(14) != 0
            || channel.trailing_zeros() >= 8
            || (chanspec && !matches!(channel >> 8, 0x10 | 0xd0))
            || (!chanspec && channel > 255)
            || body.len() < 14
            || body[..6] != [4, 9, 0x50, 0x6f, 0x9a, 9]
            || body[7] == 0
            || !matches!((body[6], dwell), (0, 400) | (1, 500) | (2, 100))
            || bssid != if body[6] == 1 { own } else { peer }
        {
            return Err(-2);
        }
        let mut rest = &body[8..];
        let mut p2p = false;
        let mut wps = false;
        while !rest.is_empty() {
            let (&[id, n], tail) = rest.split_first_chunk().ok_or(-2i16)?;
            let (value, next) = tail.split_at_checked(usize::from(n)).ok_or(-2i16)?;
            match (id, value) {
                (221, [0x50, 0x6f, 0x9a, 9, ..]) => p2p = true,
                (221, [0, 0x50, 0xf2, 4, ..]) => wps = true,
                _ => return Err(-2),
            }
            rest = next;
        }
        if !p2p || wps != (body[6] != 2) {
            return Err(-2);
        }
        Ok(Self {
            packet,
            channel,
            dwell,
            peer,
            bssid,
            body: body.to_vec(),
        })
    }
}

/// Synthetic discovery-BSS transmitter. By default emits both events
/// for each accepted command and supports the v2 format.
#[derive(Debug, Default)]
pub struct Actions {
    /// Version query returns BCME_UNSUPPORTED. Require v1 layout.
    pub legacy: bool,
    /// ACK status for unicast transmissions. Five means no ACK.
    pub status: u32,
    /// Hold the radio until abort or explicit release.
    pub hold: bool,
    /// Suppress the transmit status to exercise timeouts.
    pub drop_status: bool,
    /// Emit the channel-release event before TX status.
    pub reverse: bool,
    /// History of accepted commands.
    pub sent: Vec<Transmission>,
    /// Number of accepted early dwell releases.
    pub aborts: usize,
    active: bool,
}
impl Actions {
    pub(super) fn new(legacy: bool) -> Self {
        Self {
            legacy,
            ..Self::default()
        }
    }
    pub(super) fn version(&self) -> Reply {
        if self.legacy {
            return Err(-23);
        }
        Ok(vec![1, 0, 6, 0, 2, 0])
    }
    /// A unicast dwell still holds the radio.
    pub const fn active(&self) -> bool {
        self.active
    }
    pub(super) fn transmit(&mut self, s: &mut Station, own: [u8; 6], data: &[u8]) -> Reply {
        if self.active {
            return Err(-16);
        }
        let tx = Transmission::parse(data, self.legacy, s.wlc_version[0] >= 14, own)?;
        let peer = tx.peer;
        self.sent.push(tx);
        self.active = true;
        if self.reverse && !self.hold {
            self.release(s);
        }
        if !self.drop_status {
            s.emit_at((0, DISCOVERY), 60, (self.status, 0), 0, peer, &[]);
        }
        if !self.reverse && !self.hold {
            self.release(s);
        }
        Ok(vec![])
    }
    pub(super) fn abort(&mut self, s: &mut Station) -> Reply {
        if !self.release(s) {
            return Err(-30);
        }
        self.aborts += 1;
        Ok(vec![])
    }
    fn release(&mut self, s: &mut Station) -> bool {
        if !self.active {
            return false;
        }
        self.active = false;
        s.emit_at((0, DISCOVERY), 70, (0, 0), 0, [0; 6], &[]);
        true
    }
}

impl Station {
    /// End a held dwell without a host request.
    pub fn release_action(&mut self) -> bool {
        let Some(mut direct) = self.direct.take() else {
            return false;
        };
        let result = direct.actions.release(self);
        self.direct = Some(direct);
        result
    }
}
