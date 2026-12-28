//! Address translation for the user-space packet service.
//! linux: audio-pkt.c audpkt_chk_and_update_physical_addr and
//! audpkt_chk_and_update_handle.
use crate::{
    Result,
    error::{header, request},
};
use audioreach::apm;
/// Largest packet the vendor service passes. linux: MAX_PACKET_SIZE.
pub const MAX_PACKET: usize = 4096;
/// Check one packet between user space and the DSP. If it maps a region
/// that is named by a buffer handle, replace the address field with the
/// result of `lookup(field, bytes)`. On the way to the DSP the field holds
/// the handle and `lookup` returns the DSP address. On the way back it is
/// the reverse. None rejects the packet, which then stays unchanged.
///
/// `lookup` must check that the buffer covers `bytes` and must keep it
/// pinned until the DSP has unmapped it or was reset. Only the first
/// region is translated, as in Linux. So a request with several regions
/// is refused.
pub fn translate(packet: &mut [u8], lookup: impl FnOnce(u64, u32) -> Option<u64>) -> Result<bool> {
    if packet.len() > MAX_PACKET {
        return Err(header(gpr::Error::Length));
    }
    let message = gpr::Packet::parse(packet).map_err(header)?;
    let Some(t) = apm::translation(message.header.opcode, message.payload).map_err(request)? else {
        return Ok(false);
    };
    let head = packet.len() - message.payload.len();
    let regions = message
        .payload
        .get(t.offset - 6..)
        .and_then(<[u8]>::first_chunk);
    if regions.is_none_or(|n| u16::from_le_bytes(*n) != 1) {
        return Err(request(audioreach::Error::Range));
    }
    let address = lookup(t.address, t.bytes).ok_or(crate::error::MEMORY)?;
    let at = head + t.offset;
    packet
        .get_mut(at..)
        .and_then(<[u8]>::first_chunk_mut)
        .ok_or(request(audioreach::Error::Short))
        .map(|field: &mut [u8; 8]| *field = address.to_le_bytes())?;
    Ok(true)
}
