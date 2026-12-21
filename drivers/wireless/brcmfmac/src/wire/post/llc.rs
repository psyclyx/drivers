//! Host-provided 802.3 subframe header and LLC/SNAP (host_sfhllc).
//!
//! linux: `dhd_common.c` dhd_ether_to_8023_hdr and `dhd_msgbuf.c`
//! dhd_sync_with_dongle and dhd_prot_txdata. Keep the Ethernet II
//! header unchanged in the work item. The DMA segment starts at the
//! destination address of an independently written 802.3 frame.
use super::Checksum;
use crate::{Invalid, Result, wire::wl};
use eth::frame::Header;
use hw::{DmaBuffer, Segment};

/// Firmware features announced via the `cap` iovar. These are
/// separate from the extended descriptor tags in PCIe shared RAM.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Offloads {
    /// Firmware accepts host-provided 802.3 and LLC/SNAP headers.
    pub host_llc: bool,
    /// Firmware advertises hardware RX checksum reporting.
    pub rx_checksum: bool,
}
impl Offloads {
    /// Parse the NUL-terminated list, ignoring unknown tokens. A
    /// truncated last word cannot establish support.
    pub fn parse(reply: &[u8]) -> Result<Self> {
        let mut result = Self::default();
        for token in wl::capabilities(reply)? {
            match token {
                b"host_sfhllc" => result.host_llc = true,
                b"rco" => result.rx_checksum = true,
                _ => (),
            }
        }
        Ok(result)
    }
}

/// Checked mapping of one Ethernet payload with its DMA prefix.
/// Retain the entire segment unchanged until a matching completion.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HostFrame {
    pub(crate) header: Header,
    pub(crate) checksum: Option<Checksum>,
    segment: Segment,
}

impl HostFrame {
    /// Bytes before the original Ethernet II payload.
    pub const PREFIX: usize = 22;

    /// Describe a prepared mapping beginning at the 802.3 header.
    /// For external DMA, write [`Self::prefix`] at its start and
    /// synchronize the whole mapping before submission. The optional
    /// checksum metadata covers only the following network packet.
    pub fn new(header: Header, segment: Segment, checksum: Option<Checksum>) -> Result<Self> {
        if header.ethertype < 0x600
            || segment.len <= Self::PREFIX as u32
            || segment.len > u32::from(u16::MAX)
            || segment.addr.0.checked_add(u64::from(segment.len)).is_none()
            || checksum.is_some_and(|c| !c.matches(&header, segment.len - Self::PREFIX as u32))
        {
            return Err(Invalid::Frame.into());
        }
        Ok(Self {
            header,
            checksum,
            segment,
        })
    }

    /// Write and synchronize one frame in exclusively owned DMA memory.
    /// `offset` points at the reserved prefix. The caller has already
    /// filled `body` bytes beginning at `offset + Self::PREFIX`.
    /// Validation failure leaves the entire buffer unchanged.
    pub fn prepare(
        header: Header,
        dma: &mut (impl DmaBuffer + ?Sized),
        offset: usize,
        body: usize,
        checksum: Option<Checksum>,
    ) -> Result<Self> {
        let len = body.checked_add(Self::PREFIX).ok_or(Invalid::Frame)?;
        let total = u32::try_from(len).map_err(|_| Invalid::Frame)?;
        if offset > dma.len()
            || len > dma.len() - offset
            || dma.bus_addr().0.checked_add(offset as u64).is_none()
        {
            return Err(Invalid::Dma.into());
        }
        let frame = Self::new(
            header,
            Segment::new(dma.bus_addr_at(offset), total),
            checksum,
        )?;
        dma.write_bytes(offset, &frame.prefix());
        dma.sync_for_device(offset, len);
        Ok(frame)
    }

    /// Entire DMA mapping retained by this transmission.
    pub const fn segment(self) -> Segment {
        self.segment
    }

    /// Ethernet addresses, big-endian length and standard LLC/SNAP.
    /// IPX and AARP select the 802.1H bridge-tunnel OUI.
    #[must_use]
    pub fn prefix(self) -> [u8; Self::PREFIX] {
        let mut prefix = [0; Self::PREFIX];
        let header = Header {
            ethertype: (self.segment.len - 14) as u16,
            ..self.header
        };
        prefix[..14].copy_from_slice(&header.encode());
        prefix[14..].copy_from_slice(&wlan::frame::snap(self.header.ethertype));
        prefix
    }
}
