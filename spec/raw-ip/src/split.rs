//! Rebuild packets from a shared IP and transport header.
use crate::{Error, Headers, Result, Sum, Transport, Version, packet::half, pseudo};
use hw::ByteSource;
/// Transport checksum output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Checksum {
    /// Calculate the complete checksum.
    Full,
    /// Leave a missing IPv4 UDP checksum absent. Otherwise calculate as usual.
    Preserve,
    /// Supply the uncomplemented pseudo-header seed to a checksum offload engine.
    Partial,
}
/// Adjustments relative to the original template.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    /// IPv4 identification increment, wrapping at 16 bits.
    pub id: u16,
    /// TCP sequence increment in payload bytes.
    pub offset: u32,
    /// Last segment retains FIN and PSH.
    pub last: bool,
    /// Requested transport checksum output.
    pub checksum: Checksum,
}
impl Segment {
    /// Single packet with complete checksums.
    pub const SINGLE: Self = Self {
        id: 0,
        offset: 0,
        last: true,
        checksum: Checksum::Full,
    };
}
fn store(b: &mut [u8], i: usize, value: u16) {
    b[i..i + 2].copy_from_slice(&value.to_be_bytes());
}
fn apply(
    h: Headers,
    header: &mut [u8],
    payload: &(impl ByteSource + ?Sized),
    part: Segment,
) -> Result<usize> {
    let total = h.size(payload.len())?;
    let pos = h.ip_len();
    let checksum = h.checksum();
    let absent = part.checksum == Checksum::Preserve
        && h.version() == Version::V4
        && h.transport() == Transport::Udp
        && half(header, checksum) == 0;
    match h.version() {
        Version::V4 => {
            let id = half(header, 4).wrapping_add(part.id);
            store(header, 2, total as u16);
            store(header, 4, id);
            store(header, 10, 0);
            let mut sum = Sum::default();
            sum.add(&header[..pos]);
            store(header, 10, sum.checksum());
        }
        Version::V6 => store(header, 4, (total - 40) as u16),
    }
    match h.transport() {
        Transport::Tcp => {
            let seq = u32::from_be_bytes(header.array_at(pos + 4)).wrapping_add(part.offset);
            header[pos + 4..pos + 8].copy_from_slice(&seq.to_be_bytes());
            if !part.last {
                header[pos + 13] &= !0x09;
            }
            if part.offset != 0 {
                header[pos + 13] &= !0x80;
            }
        }
        Transport::Udp => store(header, pos + 4, (total - pos) as u16),
    }
    if !absent {
        let seed = pseudo(header, h, payload.len())?;
        let value = if part.checksum == Checksum::Partial {
            seed
        } else {
            store(header, checksum, 0);
            let mut sum = Sum::new(seed);
            sum.add(&header[pos..h.header_len()]);
            sum.range(payload, 0, payload.len())?;
            let n = sum.checksum();
            if n == 0 && h.transport() == Transport::Udp {
                u16::MAX
            } else {
                n
            }
        };
        store(header, checksum, value);
    }
    Ok(total)
}
/// Rewrite copied headers over separate payload memory and return the
/// complete IP packet length. The caller owns the original template.
pub fn rewrite(
    header: &mut [u8],
    payload: &(impl ByteSource + ?Sized),
    part: Segment,
) -> Result<usize> {
    let h = Headers::template(header)?;
    apply(h, header, payload, part)
}
/// Copy a template's headers and a separate payload, adjusting lengths,
/// IDs, TCP sequence and flags, and checksums. Returns bytes written.
pub fn segment(
    template: &(impl ByteSource + ?Sized),
    payload: &(impl ByteSource + ?Sized),
    part: Segment,
    dst: &mut [u8],
) -> Result<usize> {
    let h = Headers::template(template)?;
    let total = h.size(payload.len())?;
    let out = dst.get_mut(..total).ok_or(Error::Space)?;
    let (header, data) = out.split_at_mut(h.header_len());
    template.read_into(0, header);
    payload.read_into(0, data);
    apply(h, header, data, part)
}
/// Recompute lengths and checksums of one packet in place. All bytes
/// following the header are part of the payload.
pub fn repair(packet: &mut [u8], checksum: Checksum) -> Result<()> {
    let h = Headers::template(packet)?;
    let (header, data) = packet.split_at_mut(h.header_len());
    apply(
        h,
        header,
        data,
        Segment {
            checksum,
            ..Segment::SINGLE
        },
    )?;
    Ok(())
}
