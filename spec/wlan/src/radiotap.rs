//! Radiotap v0 receive metadata.
//!
//! linux: `include/net/ieee80211_radiotap.h`, `net/wireless/radiotap.c`
//! ieee80211_radiotap_iterator_init and ieee80211_radiotap_iterator_next,
//! `net/mac80211/rx.c` ieee80211_add_rx_radiotap_header.
//!
//! Parse a stable copy. Align fields relative to the first byte of the
//! radiotap header. Skip vendor namespaces and unrecognized TLVs using
//! their own lengths. Unknown fixed fields have no length on the wire
//! and are rejected. The packet parser removes data padding and any
//! reported FCS, retaining its value for the caller.
use crate::{Channel, Error, Result, Width, frame::Frame};
use hw::ByteSource;
mod encode;
pub use encode::MAX_HEADER;

hw::flags! {
    /// Common packet flags.
    pub struct Flags(u8){
        /// Sent during a contention-free period.
        CFP=0,"CFP";
        /// Short preamble.
        SHORT=1,"SHORTPRE";
        /// Encrypted on the air.
        WEP=2,"WEP";
        /// Fragment indication.
        FRAGMENT=3,"FRAG";
        /// Last four bytes contain the FCS.
        FCS=4,"FCS";
        /// Header padded to a 32-bit boundary.
        PAD=5,"DATAPAD";
        /// Hardware reported an incorrect FCS.
        BAD_FCS=6,"BADFCS";
    }
}

/// Physical layer rate indication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Encoding {
    /// High throughput.
    Ht,
    /// Very high throughput.
    Vht,
    /// High efficiency.
    He,
}
/// Known modulation parameters. Multi-user VHT reports user zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rate {
    /// Modulation family.
    pub encoding: Encoding,
    /// HT index includes the stream count for values 0 through 31.
    pub mcs: Option<u8>,
    /// Spatial streams, if present.
    pub streams: Option<u8>,
    /// Nominal channel width, absent for HE resource units.
    pub width: Option<Width>,
    /// Guard interval in nanoseconds.
    pub guard_ns: Option<u16>,
}
impl Rate {
    fn ht(data: &[u8]) -> Self {
        let (known, flags) = (data[0], data[1]);
        let mcs = (known & 2 != 0).then_some(data[2]);
        Self {
            encoding: Encoding::Ht,
            mcs,
            streams: mcs.filter(|i| *i < 32).map(|i| i / 8 + 1),
            width: (known & 1 != 0).then_some(if flags & 3 == 1 {
                Width::Mhz40
            } else {
                Width::Mhz20
            }),
            guard_ns: (known & 4 != 0).then_some(if flags & 4 != 0 { 400 } else { 800 }),
        }
    }
    fn vht(data: &[u8]) -> Self {
        let (known, flags, user) = (data.u16_at(0), data[2], data[4]);
        let streams = user & 15;
        Self {
            encoding: Encoding::Vht,
            mcs: (streams != 0).then_some(user >> 4),
            streams: (streams != 0).then_some(streams),
            width: if known & 0x40 == 0 {
                None
            } else {
                match data[3] {
                    0 | 2 | 3 | 7..=10 | 18..=25 => Some(Width::Mhz20),
                    1 | 5 | 6 | 14..=17 => Some(Width::Mhz40),
                    4 | 12 | 13 => Some(Width::Mhz80),
                    11 => Some(Width::Mhz160),
                    _ => None,
                }
            },
            guard_ns: (known & 4 != 0).then_some(if flags & 4 != 0 { 400 } else { 800 }),
        }
    }
    fn he(data: &[u8]) -> Self {
        let (known, known2, phy, ru) = (
            data.u16_at(0),
            data.u16_at(2),
            data.u16_at(4),
            data.u16_at(8),
        );
        let streams = data[10] & 15;
        Self {
            encoding: Encoding::He,
            mcs: (known & 32 != 0).then_some((phy >> 8) as u8 & 15),
            streams: (streams != 0 && phy & 0x8000 == 0).then_some(streams),
            width: if known & 0x4000 == 0 {
                None
            } else {
                match ru & 15 {
                    0 => Some(Width::Mhz20),
                    1 => Some(Width::Mhz40),
                    2 => Some(Width::Mhz80),
                    3 => Some(Width::Mhz160),
                    _ => None,
                }
            },
            guard_ns: if known2 & 2 == 0 {
                None
            } else {
                match (ru >> 4) & 3 {
                    0 => Some(800),
                    1 => Some(1600),
                    2 => Some(3200),
                    _ => None,
                }
            },
        }
    }
}

/// Aggregation metadata from the A-MPDU status field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ampdu {
    /// Reference shared by packets from the same aggregate.
    pub reference: u32,
    /// Delimiter and position flags.
    pub flags: u16,
    /// Delimiter CRC when reported.
    pub crc: Option<u8>,
}

/// Decoded receive metadata. Repeated antenna and signal fields
/// report the last entry in the standard namespace.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Status {
    /// TSFT in microseconds.
    pub tsf: Option<u64>,
    /// Common packet flags.
    pub flags: Flags,
    /// Receive flags, including the PLCP failure indication.
    pub rx_flags: u16,
    /// Legacy rate in units of 500 kb/s.
    pub legacy: Option<u8>,
    /// Channel frequency in MHz.
    pub frequency: Option<u16>,
    /// Channel flags.
    pub channel_flags: u16,
    /// Received power, dBm.
    pub signal: Option<i8>,
    /// Noise, dBm.
    pub noise: Option<i8>,
    /// Antenna index.
    pub antenna: Option<u8>,
    /// HT, VHT or HE rate.
    pub rate: Option<Rate>,
    /// A-MPDU status.
    pub ampdu: Option<Ampdu>,
}
impl Status {
    /// Hardware reported a failed FCS or PLCP check.
    pub const fn corrupt(self) -> bool {
        self.flags.contains(Flags::BAD_FCS) || self.rx_flags & 2 != 0
    }
    /// Exact supported channel, when available.
    pub fn channel(self) -> Option<Channel> {
        self.frequency.and_then(Channel::from_mhz)
    }
    fn field(&mut self, id: u32, data: &[u8]) {
        match id {
            0 => self.tsf = Some(data.u64_at(0)),
            1 => self.flags = self.flags.with(Flags(data[0])),
            2 => self.legacy = Some(data[0]),
            3 => {
                self.frequency = Some(data.u16_at(0));
                self.channel_flags = data.u16_at(2);
            }
            5 => self.signal = Some(data[0].cast_signed()),
            6 => self.noise = Some(data[0].cast_signed()),
            11 => self.antenna = Some(data[0]),
            14 => self.rx_flags |= data.u16_at(0),
            19 => self.rate = Some(Rate::ht(data)),
            20 => {
                self.ampdu = Some(Ampdu {
                    reference: data.u32_at(0),
                    flags: data.u16_at(4),
                    crc: (data[4] & 32 != 0).then_some(data[6]),
                });
            }
            21 => self.rate = Some(Rate::vht(data)),
            23 => self.rate = Some(Rate::he(data)),
            _ => {}
        }
    }
    /// Parse one radiotap header. Returns the status and all bytes
    /// following the declared header, including any FCS.
    pub fn parse(bytes: &[u8]) -> Result<(Self, &[u8])> {
        if bytes.len() < 8 {
            return Err(Error::Short);
        }
        if bytes[0] != 0 {
            return Err(Error::Unsupported);
        }
        let n = usize::from(bytes.u16_at(2));
        if n < 8 {
            return Err(Error::Malformed);
        }
        let (header, tail) = bytes.split_at_checked(n).ok_or(Error::Short)?;
        let mut offset = 8;
        while header.u32_at(offset - 4) & EXT != 0 {
            if n - offset < 4 {
                return Err(Error::Short);
            }
            offset += 4;
        }
        let mut status = Self::default();
        let mut vendor = false;
        let mut base = 0;
        for bitmap in header[4..offset].as_chunks::<4>().0 {
            let word = bitmap.u32_at(0);
            if !vendor {
                let mut mask = word & ((1 << 29) - 1);
                while mask != 0 {
                    let id = base + mask.trailing_zeros();
                    mask &= mask - 1;
                    if id == 28 {
                        if word & (EXT | VENDOR) != 0 {
                            return Err(Error::Malformed);
                        }
                        status.tlvs(
                            header
                                .get(offset.next_multiple_of(4)..)
                                .ok_or(Error::Short)?,
                        )?;
                    } else {
                        let (align, size) = shape(id).ok_or(Error::Unsupported)?;
                        status.field(id, take(header, &mut offset, align, size)?);
                    }
                }
            }
            if word & VENDOR != 0 {
                let h = take(header, &mut offset, 2, 6)?;
                take(header, &mut offset, 1, usize::from(h.u16_at(4)))?;
                vendor = true;
            } else if word & RESET != 0 {
                vendor = false;
            }
            base = if word & (RESET | VENDOR) != 0 {
                0
            } else {
                base + 32
            };
        }
        Ok((status, tail))
    }
    fn tlvs(&mut self, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            let (h, tail) = bytes.split_first_chunk::<4>().ok_or(Error::Short)?;
            let id = u32::from(h.u16_at(0));
            let n = usize::from(h.u16_at(2));
            let data = tail.get(..n).ok_or(Error::Short)?;
            if let Some((_, size)) = shape(id) {
                if size != n {
                    return Err(Error::Malformed);
                }
                self.field(id, data);
            }
            bytes = tail.get(n.next_multiple_of(4)..).ok_or(Error::Short)?;
        }
        Ok(())
    }
}
const RESET: u32 = 1 << 29;
const VENDOR: u32 = 1 << 30;
const EXT: u32 = 1 << 31;
const fn shape(id: u32) -> Option<(usize, usize)> {
    Some(match id {
        0 => (8, 8),
        1 | 2 | 5 | 6 | 10..=13 | 16 | 17 | 26 => (1, 1),
        3 | 27 => (2, 4),
        4 | 7..=9 | 14 | 15 => (2, 2),
        18 | 20 => (4, 8),
        19 => (1, 3),
        21 | 23 | 24 => (2, 12),
        22 => (8, 12),
        _ => return None,
    })
}
fn take<'a>(header: &'a [u8], offset: &mut usize, align: usize, size: usize) -> Result<&'a [u8]> {
    let start = offset.next_multiple_of(align);
    let end = start + size;
    let bytes = header.get(start..end).ok_or(Error::Short)?;
    *offset = end;
    Ok(bytes)
}

/// One complete packet. A failed hardware checksum remains visible
/// through [`Status::corrupt`] and is never treated as successful.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Decoded receive metadata.
    pub status: Status,
    /// MPDU excluding padding and FCS.
    pub frame: Frame<'a>,
    /// FCS included by the sender. The codec leaves CRC validation to
    /// the radio or host.
    pub fcs: Option<u32>,
}
impl<'a> Packet<'a> {
    /// Check the complete envelope and MAC header.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (status, body) = Status::parse(bytes)?;
        Self::from_status(status, body)
    }
    /// Check a body paired with separately supplied radio metadata.
    /// Includes any alignment padding and trailing FCS indicated by
    /// [`Status::flags`].
    pub fn from_status(status: Status, body: &'a [u8]) -> Result<Self> {
        let (payload, fcs) = if status.flags.contains(Flags::FCS) {
            let (payload, crc) = body.split_last_chunk::<4>().ok_or(Error::Short)?;
            (payload, Some(u32::from_le_bytes(*crc)))
        } else {
            (body, None)
        };
        let frame = Frame::with_padding(payload, status.flags.contains(Flags::PAD))?;
        Ok(Self { status, frame, fcs })
    }
}
