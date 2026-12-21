//! linux: gsa_mbox.h and gsa_gsc.c.
use crate::{Error, Fault, Invalid, Result};
pub use gsa::{HEADER, Image};
/// Maximum GSC TPM datagram transfer in either direction.
pub const MAX_DATA: usize = 2048;
/// Security chip reset.
pub const GSC_RESET: u32 = 60;
/// TPM transport.
pub const DATAGRAM: u32 = 61;
/// Security chip application protocol.
pub const NOS: u32 = 65;
/// KDN software child derivation.
pub const KDN_DERIVE: u32 = 72;
/// KDN storage-key installation or eviction.
pub const KDN_PROGRAM: u32 = 73;
/// Reload retained KDN slots.
pub const KDN_RESTORE: u32 = 74;
/// Select the KDN operating mode.
pub const KDN_MODE: u32 = 75;
/// Sample debug consent, hardware state and timer.
pub const SJTAG_STATUS: u32 = 100;
/// Take a wake reference.
pub const ACQUIRE: u32 = 150;
/// Release a wake reference.
pub const RELEASE: u32 = 151;
/// A response has the command number with bit 31 set.
pub const RESPONSE: u32 = 1 << 31;

/// Little-endian register pair.
pub const fn address(a: u64) -> [u32; 2] {
    [a as u32, (a >> 32) as u32]
}
/// Header IOVA and image body physical address.
pub const fn image(header: u64, body: u64) -> [u32; 4] {
    let [a, b] = address(header);
    let [c, d] = address(body);
    [a, b, c, d]
}
/// Encode request with two header words.
pub fn request(cmd: u32, args: &[u32]) -> Result<[u32; 16]> {
    if args.len() > 14 || cmd & RESPONSE != 0 {
        return Err(Error::Invalid(Invalid::Length));
    }
    let mut words = [0; 16];
    words[0] = cmd;
    words[1] = args.len() as u32;
    words[2..2 + args.len()].copy_from_slice(args);
    Ok(words)
}
/// Require a matching command tag and bounded argument count. Preserve
/// the full firmware status code, including unfamiliar values.
pub fn reply(cmd: u32, words: &[u32]) -> Result<&[u32]> {
    let Some((&[tag, err, n], payload)) = words.split_first_chunk::<3>() else {
        return Err(Error::Device(Fault::Reply));
    };
    if tag != cmd | RESPONSE || n > 13 {
        return Err(Error::Device(Fault::Reply));
    }
    if err != 0 {
        return Err(Error::Device(Fault::Remote(err)));
    }
    payload.get(..n as usize).ok_or(Error::Device(Fault::Reply))
}

/// Encode linux `send_kdn_cmd`. A slot selects program/evict, a missing
/// slot selects derivation. The shared page is mapped in GSA's 36-bit DMA
/// address space. The firmware only receives the occupied span.
pub fn kdn_data(addr: u64, n: usize, slot: Option<gsa::kdn::Slot>) -> Result<[u32; 5]> {
    if n > gsa::kdn::MAX_WRAPPED || (n == 0 && slot.is_none()) {
        return Err(Invalid::Length.into());
    }
    let cap = if slot.is_some() {
        n
    } else {
        n.max(gsa::kdn::SOFTWARE)
    };
    if addr >= 1 << 36 || addr + cap as u64 > 1 << 36 {
        return Err(Invalid::Buffer.into());
    }
    let [lo, hi] = address(addr);
    Ok([
        lo,
        hi,
        cap as u32,
        n as u32,
        slot.map_or(0, |s| u32::from(s.index())),
    ])
}

/// Check the number of returned words and the in-place output length.
/// A program operation never returns bytes, even for eviction.
pub(crate) fn shape(cmd: u32, data: &[u32]) -> bool {
    match cmd {
        NOS => data.len() == 2,
        SJTAG_STATUS => data.len() == 3,
        KDN_DERIVE => data == [gsa::kdn::SOFTWARE as u32],
        KDN_PROGRAM => data == [0],
        _ => data.is_empty(),
    }
}
