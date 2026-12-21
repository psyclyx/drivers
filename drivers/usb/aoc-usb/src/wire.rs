//! USB service v2 commands.
//! linux: `aoc-interface-zuma.h` CMD_USB_CONTROL_* and `aoc_usb_dev.c`.
use crate::{Invalid, Result, Unsupported};
use aoc_command::{HEADER, Header};
use hw::BusAddr;
use usb::{Configuration, wire::TransferKind};

/// Packed SETUP includes an inline page fragment even at end of setup.
pub const MAX_COMMAND: usize = HEADER + 4 + 3 + 2048 + 4 + 4;
/// Storage shared by outgoing commands and replies.
pub type Scratch = [u8; MAX_COMMAND];
/// TRBs per segment including the Link TRB.
pub const TRBS_PER_SEGMENT: u32 = 256;

/// Audio-class interface with an isochronous endpoint on any alternate.
/// linux: `xhci_hooks_impl_whi.c is_compatible_with_usb_audio_offload`.
#[must_use]
pub fn compatible<const I: usize, const E: usize, const R: usize>(
    cfg: &Configuration<I, E, R>,
) -> bool {
    cfg.interfaces().iter().any(|i| {
        i.desc.class == 1
            && cfg
                .endpoints_of(i.desc.interface_number, i.desc.alternate_setting)
                .any(|e| e.desc.kind() == TransferKind::Isochronous)
    })
}

/// A real device. Bus zero, device zero and slot zero together encode
/// host notifications and cannot identify an audio peripheral.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Device {
    /// USB bus number.
    pub bus: u16,
    /// Device number assigned by the host.
    pub number: u8,
    /// xHCI slot, numbered from one.
    pub slot: u8,
}

impl Device {
    /// Check that all three identifiers are in their respective ranges.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.bus != 0 && self.number != 0 && self.number <= 127 && self.slot != 0
    }
}

/// AoC assigns zero to an isochronous IN endpoint and one to OUT.
/// linux: `xhci_hooks_impl_whi.c setup_transfer_ring`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Direction {
    /// Device to host.
    Capture = 0,
    /// Host to device.
    Playback = 1,
}

/// Empty, contiguous xHCI transfer ring with enqueue and dequeue at the
/// first TRB. The firmware follows the Link TRBs. All segments and their
/// pointers must be mapped into both devices' address spaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ring {
    /// AoC-visible DMA base, also the address used by xHCI.
    pub first: BusAddr,
    /// Number of linked segments.
    pub segments: u32,
    /// Actual number of TRBs in each segment.
    pub per_segment: u32,
    /// Endpoint maximum packet size in bytes.
    pub max_packet: u16,
    /// Producer cycle state.
    pub cycle: bool,
    /// Available TRBs, after excluding all Link TRBs and the reserved slot.
    pub free: u32,
}

impl Direction {
    /// Direction of a non-control endpoint. IN is capture.
    #[must_use]
    pub const fn from_endpoint(endpoint: u8) -> Option<Self> {
        if endpoint & 0x70 != 0 || endpoint.trailing_zeros() >= 4 {
            return None;
        }
        Some(if endpoint & 0x80 == 0 {
            Self::Playback
        } else {
            Self::Capture
        })
    }
}

impl Ring {
    /// Convert an exclusive HCD handoff to the AoC firmware ABI.
    /// The controller and the service must see the same ring address.
    pub fn from_host<S>(host: &usb::host::IsochRing<S>) -> Result<Self> {
        if host.mapping().is_none()
            || !host.matches(usb::host::DeviceHandle(host.slot), host.endpoint)
        {
            return Err(Invalid::Ring.into());
        }
        let ring = Self {
            first: host.first,
            segments: host.segments,
            per_segment: host.per_segment,
            max_packet: host.max_packet,
            cycle: host.cycle,
            free: host.free,
        };
        ring.validate()?;
        Ok(ring)
    }
    /// Check the implicit firmware segment geometry, packet size, 64 KiB
    /// boundaries, aperture and free count without truncation.
    /// linux: `xhci-mem.c xhci_initialize_ring_info`.
    pub fn validate(self) -> Result<()> {
        let base = self.first.0;
        let n = u64::from(self.segments);
        let bytes = u64::from(TRBS_PER_SEGMENT) * 16;
        if base > u64::from(u32::MAX) || base + n * bytes > 1_u64 << 32 {
            return Err(Unsupported::Address.into());
        }
        if n == 0
            || base == 0
            || !base.is_multiple_of(64)
            || self.per_segment != TRBS_PER_SEGMENT
            || base % 65536 + n * bytes > 65536 && !base.is_multiple_of(bytes)
            || !(1..=1024).contains(&self.max_packet)
            || u64::from(self.free) + 1 != n * u64::from(TRBS_PER_SEGMENT - 1)
        {
            return Err(Invalid::Ring.into());
        }

        Ok(())
    }
}

/// Commands issued by the USB host service. All carry a matching, same-size
/// reply. The setup and transfer-ring reserved fields are always zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Command 235, TYPE_END_OF_SETUP.
    Setup,
    /// Command 272, address of the device context base address array.
    Dcbaa(BusAddr),
    /// Command 273, host's isochronous ring. The firmware uses endpoint
    /// zero and identifies the stream by direction.
    Isoch(Direction, Ring),
    /// Command 275, host or peripheral connection.
    Connection(Option<Device>, bool),
    /// Command 280, USB offload enable.
    Offload(bool),
}

impl Command {
    /// Service command ID and the size excluding the envelope.
    #[must_use]
    pub const fn layout(self) -> (u16, usize) {
        match self {
            Self::Setup => (235, MAX_COMMAND - HEADER),
            Self::Dcbaa(_) => (272, 8),
            Self::Isoch(..) => (273, 36),
            Self::Connection(..) => (275, 10),
            Self::Offload(_) => (280, 1),
        }
    }
    /// Check a command before starting a queue operation.
    pub fn validate(self) -> Result<()> {
        match self {
            Self::Dcbaa(a) if a.0 == 0 || !a.0.is_multiple_of(64) => Err(Invalid::Dcbaa.into()),
            Self::Connection(Some(d), _) if !d.valid() => Err(Invalid::Device.into()),
            Self::Isoch(_, ring) => ring.validate(),
            _ => Ok(()),
        }
    }

    /// Encode exactly one datagram, leaving the destination intact on error.
    pub fn encode(self, counter: u8, dst: &mut [u8]) -> Result<Header> {
        self.validate()?;
        let (id, n) = self.layout();
        let hdr = Header::command(counter, id, n).map_err(|_| Invalid::Buffer)?;
        let len = hdr.write(dst).map_err(|_| Invalid::Buffer)?;
        let bytes = &mut dst[HEADER..len];
        bytes.fill(0);
        match self {
            Self::Setup => bytes[4] = 2,
            Self::Dcbaa(a) => bytes.copy_from_slice(&a.0.to_le_bytes()),
            Self::Isoch(dir, ring) => {
                bytes[2..4].copy_from_slice(&(dir as u16).to_le_bytes());
                bytes[4..8].copy_from_slice(&1_u32.to_le_bytes()); // TYPE_ISOC
                bytes[8..12].copy_from_slice(&ring.segments.to_le_bytes());
                bytes[12..16].copy_from_slice(&(ring.first.0 as u32).to_le_bytes());
                bytes[16..20].copy_from_slice(&u32::from(ring.max_packet).to_le_bytes());
                bytes[28..32].copy_from_slice(&u32::from(ring.cycle).to_le_bytes());
                bytes[32..36].copy_from_slice(&ring.free.to_le_bytes());
            }
            Self::Connection(device, connected) => {
                if let Some(d) = device {
                    bytes[0..2].copy_from_slice(&d.bus.to_le_bytes());
                    bytes[2..4].copy_from_slice(&u16::from(d.number).to_le_bytes());
                    bytes[4..6].copy_from_slice(&u16::from(d.slot).to_le_bytes());
                }
                bytes[6..10].copy_from_slice(&u32::from(connected).to_le_bytes());
            }
            Self::Offload(on) => bytes[0] = u8::from(on),
        }
        Ok(hdr)
    }
}
