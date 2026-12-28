//! Frame of a message. linux: struct spcom_msg_hdr.
use crate::{Invalid, Result};
use core::time::Duration;
use hw::ByteSource;
/// Reserved word and transaction number.
pub const HEADER: usize = 8;
/// Longest content. linux: SPCOM_MAX_RESPONSE_SIZE.
pub const BODY: usize = 268;
/// Longest frame that Linux accepts. linux: SPCOM_RX_BUF_SIZE.
pub const RX: usize = 300;
/// Longest frame this driver sends.
pub const TX: usize = HEADER + BODY;
/// Buffers in one message. linux: SPCOM_MAX_DMA_BUF.
pub const BUFFERS: usize = 4;
/// Transaction number of a fresh channel. The first request has the
/// next one. linux: INITIAL_TXN_ID.
pub const FIRST: u32 = 0x1234_5678;
/// How long a message may keep the system awake.
/// linux: SPCOM_PM_PACKET_HANDLE_TIMEOUT.
pub const HOLD: Duration = Duration::from_secs(2);
/// Channels that exist without an application. linux: qcom,spcom-ch-names.
pub const CHANNELS: [&str; 2] = ["sp_kernel", "sp_ssr"];
/// Address of a buffer to put into a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    /// Byte offset in the content.
    pub offset: usize,
    /// Address as the processor sees it.
    pub address: u64,
}
/// Compose a frame and return its length.
/// linux: spcom_send_message, modify_dma_buf_addr.
pub fn frame(dst: &mut [u8; TX], number: u32, body: &[u8], buffers: &[Buffer]) -> Result<usize> {
    if body.is_empty() || body.len() > BODY {
        return Err(Invalid::Length.into());
    }
    if buffers.len() > BUFFERS {
        return Err(Invalid::Offset.into());
    }
    dst[..4].fill(0);
    dst[4..HEADER].copy_from_slice(&number.to_le_bytes());
    let content = &mut dst[HEADER..HEADER + body.len()];
    content.copy_from_slice(body);
    for b in buffers {
        let end = b.offset.checked_add(8).ok_or(Invalid::Offset)?;
        content
            .get_mut(b.offset..end)
            .ok_or(Invalid::Offset)?
            .copy_from_slice(&b.address.to_le_bytes());
    }
    Ok(HEADER + body.len())
}
/// Transaction number and content of a frame, None without content.
pub fn parse(frame: &[u8]) -> Option<(u32, &[u8])> {
    match frame.get(HEADER..) {
        Some(body) if !body.is_empty() => Some((frame.u32_at(4), body)),
        _ => None,
    }
}
