//! WLAN_CFG. linux: icnss_send_wlan_enable_to_fw and ath10k_qmi_cfg_send_sync_msg.
use super::{MAX_CE, MAX_SERVICES, MAX_SHADOW, MAX_SHADOW_V2, get_string, id, number, put_string};
use crate::{Builder, Header, Kind, Message, ServiceError, ServiceResult, service};

/// Target pipe direction as seen from the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Direction {
    /// Unused.
    None = 0,
    /// Target to host.
    In = 1,
    /// Host to target.
    Out = 2,
    /// Bidirectional.
    Both = 3,
    /// Bidirectional host-only pipe, including CE7 on WCN3990.
    /// linux: ath10k/snoc.c target_ce_config_wlan, PIPEDIR_INOUT_H2H.
    HostOnly = 4,
}

impl Direction {
    fn decode(v: u32, tag: u8) -> ServiceResult<Self> {
        match v {
            0 => Ok(Self::None),
            1 => Ok(Self::In),
            2 => Ok(Self::Out),
            3 => Ok(Self::Both),
            4 => Ok(Self::HostOnly),
            _ => Err(ServiceError::Value(tag)),
        }
    }
}

/// One firmware copy engine configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pipe {
    /// Copy engine number.
    pub number: u32,
    /// Transfer direction.
    pub direction: Direction,
    /// Target descriptor count.
    pub entries: u32,
    /// Maximum transfer size in octets.
    pub max_bytes: u32,
    /// CE_ATTR flags as used by firmware.
    pub flags: u32,
}

/// Mapping of one service and direction to a copy engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServicePipe {
    /// HTC service identifier.
    pub service: u32,
    /// Transfer direction.
    pub direction: Direction,
    /// Copy engine number.
    pub pipe: u32,
}

/// Firmware shadow register pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shadow {
    /// Copy engine number.
    pub engine: u16,
    /// Register offset within the copy engine.
    pub offset: u16,
}

/// Mapping between a copy engine and an MSI vector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Msi {
    /// Copy engine number.
    pub engine: u16,
    /// Message number.
    pub vector: u16,
}

/// Borrowed host configuration. The caller checks device-specific routing
/// and owns the mapping for an optional DDR read-index table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Configuration<'a> {
    /// Optional driver version without a terminator, at most 16 bytes.
    pub version: Option<&'a [u8]>,
    /// Target copy engines.
    pub engines: &'a [Pipe],
    /// Service routing table.
    pub routes: &'a [ServicePipe],
    /// First generation register pairs.
    pub shadow: Option<&'a [Shadow]>,
    /// Second generation register addresses.
    pub shadow_v2: Option<&'a [u32]>,
    /// Base address of read indices in DDR.
    pub read_indices: Option<u64>,
    /// Per-engine MSI mapping.
    pub msi: Option<&'a [Msi]>,
}

fn encode_array<T, const N: u8>(
    w: &mut Builder<'_>,
    tag: u8,
    max: u8,
    data: &[T],
    encode: impl Fn(&mut [u8], &T),
) -> ServiceResult<()> {
    let bytes = service::reserve_array(w, tag, max, N, data.len())?;
    for (dst, item) in bytes.chunks_exact_mut(usize::from(N)).zip(data) {
        encode(dst, item);
    }
    Ok(())
}
fn dwords(bytes: &mut [u8], values: &[u32]) {
    for (dst, value) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(values) {
        dst.copy_from_slice(&value.to_le_bytes());
    }
}
fn pair(bytes: &mut [u8], first: u16, second: u16) {
    bytes[..2].copy_from_slice(&first.to_le_bytes());
    bytes[2..].copy_from_slice(&second.to_le_bytes());
}
impl Configuration<'_> {
    /// Write a complete WLAN_CFG request. Arrays have a one-byte element count.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, id::WLAN_CFG))?;
        put_string(&mut w, 0x10, self.version, 16)?;
        encode_array::<_, 20>(&mut w, 0x11, MAX_CE, self.engines, |b, p| {
            dwords(
                b,
                &[
                    p.number,
                    p.direction as u32,
                    p.entries,
                    p.max_bytes,
                    p.flags,
                ],
            );
        })?;
        encode_array::<_, 12>(&mut w, 0x12, MAX_SERVICES, self.routes, |b, p| {
            dwords(b, &[p.service, p.direction as u32, p.pipe]);
        })?;
        if let Some(table) = self.shadow {
            encode_array::<_, 4>(&mut w, 0x13, MAX_SHADOW, table, |b, s| {
                pair(b, s.engine, s.offset);
            })?;
        }
        if let Some(table) = self.shadow_v2 {
            encode_array::<_, 4>(&mut w, 0x14, MAX_SHADOW_V2, table, |b, v| {
                b.copy_from_slice(&v.to_le_bytes());
            })?;
        }
        if let Some(addr) = self.read_indices {
            w.u64(0x15, addr)?;
        }
        if let Some(table) = self.msi {
            encode_array::<_, 4>(&mut w, 0x16, MAX_CE, table, |b, v| {
                pair(b, v.engine, v.vector);
            })?;
        }
        Ok(w.finish()?)
    }
}

/// Decoded WLAN_CFG. Iterator records borrow validated array storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConfigView<'a> {
    /// Host version.
    pub version: Option<&'a [u8]>,
    /// DDR read-index address.
    pub read_indices: Option<u64>,
    engines: &'a [u8],
    routes: &'a [u8],
    shadow: Option<&'a [u8]>,
    shadow_v2: Option<&'a [u8]>,
    msi: Option<&'a [u8]>,
}

fn word(record: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([
        record[off],
        record[off + 1],
        record[off + 2],
        record[off + 3],
    ])
}
fn half(record: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([record[off], record[off + 1]])
}
fn direction(record: &[u8]) -> Direction {
    // ConfigView::parse rejects every value outside 0..=4.
    match record[4] {
        0 => Direction::None,
        1 => Direction::In,
        2 => Direction::Out,
        3 => Direction::Both,
        _ => Direction::HostOnly,
    }
}
impl<'a> ConfigView<'a> {
    /// Validate counts, record boundaries and every direction code.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, id::WLAN_CFG)?;
        msg.validate(&[0x11, 0x12], &[0x10, 0x13, 0x14, 0x15, 0x16])?;
        let table = |tag, max| -> ServiceResult<_> {
            msg.get(tag)?
                .map(|v| service::counted(v, tag, max, 4))
                .transpose()
        };
        let engines = service::counted(msg.bytes(0x11)?, 0x11, MAX_CE, 20)?;
        let routes = service::counted(msg.bytes(0x12)?, 0x12, MAX_SERVICES, 12)?;
        for (tag, rows, n) in [(0x11, engines, 20), (0x12, routes, 12)] {
            for item in rows.chunks_exact(n) {
                Direction::decode(word(item, 4), tag)?;
            }
        }
        Ok(Self {
            version: get_string(msg, 0x10, 16)?,
            read_indices: number(msg, 0x15, u64::from_le_bytes)?,
            engines,
            routes,
            shadow: table(0x13, MAX_SHADOW)?,
            shadow_v2: table(0x14, MAX_SHADOW_V2)?,
            msi: table(0x16, MAX_CE)?,
        })
    }
    /// Target copy engines in wire order.
    pub fn engines(self) -> impl ExactSizeIterator<Item = Pipe> + 'a {
        self.engines.as_chunks::<20>().0.iter().map(|r| Pipe {
            number: word(r, 0),
            direction: direction(r),
            entries: word(r, 8),
            max_bytes: word(r, 12),
            flags: word(r, 16),
        })
    }
    /// Service mappings in wire order.
    pub fn routes(self) -> impl ExactSizeIterator<Item = ServicePipe> + 'a {
        self.routes.as_chunks::<12>().0.iter().map(|r| ServicePipe {
            service: word(r, 0),
            direction: direction(r),
            pipe: word(r, 8),
        })
    }
    /// Optional shadow register pairs.
    pub fn shadow(self) -> Option<impl ExactSizeIterator<Item = Shadow> + 'a> {
        self.shadow.map(|bytes| {
            bytes.as_chunks::<4>().0.iter().map(|r| Shadow {
                engine: half(r, 0),
                offset: half(r, 2),
            })
        })
    }
    /// Optional second generation shadow register addresses.
    pub fn shadow_v2(self) -> Option<impl ExactSizeIterator<Item = u32> + 'a> {
        self.shadow_v2
            .map(|bytes| bytes.as_chunks::<4>().0.iter().map(|r| word(r, 0)))
    }
    /// Optional MSI mapping.
    pub fn msi(self) -> Option<impl ExactSizeIterator<Item = Msi> + 'a> {
        self.msi.map(|bytes| {
            bytes.as_chunks::<4>().0.iter().map(|r| Msi {
                engine: half(r, 0),
                vector: half(r, 2),
            })
        })
    }
}
