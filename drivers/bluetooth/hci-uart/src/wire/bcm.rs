//! Broadcom HCD records and UART command parameters.
//!
//! linux: btbcm.c, btbcm_patchram and btbcm_check_bdaddr. Sleep and
//! alternate clock fields come from btbcm.h and hci_bcm.c.
use crate::{Invalid, Result};
use bt_hci::{BdAddr, Opcode, wire::cmd::CommandHeader};

/// Fully framed, caller-authenticated PatchRAM file. Validation of every
/// record happens before the mini-driver request.
#[derive(Clone, Copy, Debug)]
pub struct Hcd<'a>(&'a [u8]);
impl<'a> Hcd<'a> {
    /// Validate every command extent, rejecting partial trailing headers.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.is_empty() {
            return Err(Invalid::Firmware.into());
        }
        let mut input = bytes;
        while !input.is_empty() {
            let (cmd, _, rest) = record(input).ok_or(Invalid::Firmware)?;
            if cmd.0 == 0 {
                return Err(Invalid::Firmware.into());
            }
            input = rest;
        }
        Ok(Self(bytes))
    }
    /// Commands in file order, without UART indicators.
    #[must_use]
    pub const fn commands(self) -> Commands<'a> {
        Commands(self.0)
    }
}
fn record(data: &[u8]) -> Option<(Opcode, &[u8], &[u8])> {
    let h = CommandHeader::parse(data)?;
    let (params, rest) = data.get(3..)?.split_at_checked(h.plen.into())?;
    Some((h.opcode, params, rest))
}
/// Borrowed iterator over validated HCD commands.
pub struct Commands<'a>(&'a [u8]);
impl<'a> Iterator for Commands<'a> {
    type Item = (Opcode, &'a [u8]);
    fn next(&mut self) -> Option<Self::Item> {
        let (opcode, params, rest) = record(self.0)?;
        self.0 = rest;
        Some((opcode, params))
    }
}
/// HCI_UPDATE_UART_BAUD_RATE parameters.
#[must_use]
pub const fn speed(baud: u32) -> [u8; 6] {
    let b = baud.to_le_bytes();
    [0, 0, b[0], b[1], b[2], b[3]]
}

/// PCM pin routing, `brcm,bt-pcm-int-params`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pcm {
    /// Audio routing selection.
    pub routing: u8,
    /// Clock rate selector.
    pub rate: u8,
    /// Frame sync format.
    pub frame_sync: u8,
    /// Frame sync direction.
    pub sync_mode: u8,
    /// Clock direction.
    pub clock_mode: u8,
}
impl Pcm {
    /// Decode one five-byte parameter block.
    #[must_use]
    pub const fn from_bytes(b: [u8; 5]) -> Self {
        Self {
            routing: b[0],
            rate: b[1],
            frame_sync: b[2],
            sync_mode: b[3],
            clock_mode: b[4],
        }
    }
    /// Command parameter order.
    #[must_use]
    pub const fn bytes(self) -> [u8; 5] {
        [
            self.routing,
            self.rate,
            self.frame_sync,
            self.sync_mode,
            self.clock_mode,
        ]
    }
}

/// Out-of-band wake configuration for HCI_SET_SLEEP_MODE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SleepMode {
    /// Host inactivity threshold in firmware units.
    pub idle_host: u8,
    /// Controller inactivity threshold in firmware units.
    pub idle_device: u8,
    /// Physical active level for host-to-controller wake.
    pub device_active_high: bool,
    /// Physical active level for controller-to-host wake.
    pub host_active_high: bool,
    /// Permit suspend with SCO active.
    pub sleep_in_sco: bool,
    /// Pulse HOST_WAKE instead of level signaling.
    pub pulsed: bool,
}
impl SleepMode {
    /// Linux out-of-band defaults with externally specified polarities.
    #[must_use]
    pub const fn linux(device_active_high: bool, host_active_high: bool) -> Self {
        Self {
            idle_host: 2,
            idle_device: 2,
            device_active_high,
            host_active_high,
            sleep_in_sco: true,
            pulsed: true,
        }
    }
    /// Twelve-byte vendor command payload.
    #[must_use]
    pub const fn bytes(self) -> [u8; 12] {
        [
            1,
            self.idle_host,
            self.idle_device,
            self.device_active_high as u8,
            self.host_active_high as u8,
            self.sleep_in_sco as u8,
            1,
            0,
            0,
            0,
            0,
            self.pulsed as u8,
        ]
    }
}

/// Detect erased addresses and known chip defaults. These values
/// identify unprovisioned silicon, never the local device's address.
// linux: btbcm.c, BDADDR_BCM* and btbcm_check_bdaddr.
#[must_use]
pub fn unprovisioned(addr: BdAddr) -> bool {
    matches!(
        addr.0,
        [0, 0, 0, 0, 0, 0]
            | [255, 255, 255, 255, 255, 255]
            | [0, 0xa0, 2, 0x70, 0x20, 0]
            | [0, 0, 0xa0, 2, 0x70, 0x20]
            | [0x79, 0x56, 0, 0xa0, 0x76, 0x20]
            | [0xac, 0x1f, 0x12, 0xa0, 0x43, 0x43]
            | [0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa]
            | [0, 0, 0, 0xb3, 0x24, 0x43]
            | [0, 0, 0, 0xb1, 0x30, 0x43]
            | [0, 0, 0, 0xb0, 0x34, 0x43]
            | [0xac, 0x1f, 0, 0xc5, 0x45, 0x43]
            | [0xac, 0x1f, 0, 0x1b, 0x34, 0x43]
            | [0x93, 0x76, 0, 0xb0, 0x84, 0x43]
    )
}
