//! Firmware-independent identification and mode changes.
//! linux: synaptics_touchcom_core_dev.h tcm_identification_info,
//! synaptics_touchcom_func_base.c syna_tcm_switch_fw_mode.

use crate::{Endpoint, Fault, Protocol, Result, Unsupported, transport::Link};
use core::time::Duration;
use hw::{Diag, Sleep};

/// Identity advertised by a startup report or CMD_IDENTIFY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Wire protocol negotiated with the sensor.
    pub protocol: Protocol,
    /// Device firmware mode.
    pub mode: u8,
    /// Manufacturer part number, padded.
    pub part: [u8; 16],
    /// Firmware build identifier.
    pub build: u32,
    /// Maximum write packet length. Zero leaves the host limit in force.
    pub max_write: u16,
    /// Maximum read packet length, if advertised.
    pub max_read: u16,
}

impl Identity {
    /// Parse one complete identification payload.
    pub fn parse(protocol: Protocol, data: &[u8]) -> Result<Self> {
        let (&header, tail) = data.split_first_chunk::<24>().ok_or(Fault::Packet)?;
        let mut part = [0; 16];
        part.copy_from_slice(&header[2..18]);
        let mut max_read = 0;
        if let Some((&word, rest)) = tail.split_first_chunk::<2>() {
            max_read = u16::from_le_bytes(word);
            if let Some(&max) = rest.first_chunk::<2>() {
                let possible = u16::from_le_bytes(max);
                if possible != 0 {
                    max_read = max_read.min(possible);
                }
            }
        }
        Ok(Self {
            protocol,
            mode: header[1],
            part,
            build: u32::from_le_bytes([header[18], header[19], header[20], header[21]]),
            max_write: u16::from_le_bytes([header[22], header[23]]),
            max_read,
        })
    }
    /// The application command set is available.
    pub const fn application(self) -> bool {
        self.mode == 1
    }
    /// Bootloader modes accepting CMD_RUN_APPLICATION_FIRMWARE.
    pub const fn bootloader(self) -> bool {
        matches!(self.mode, 0x0b..=0x0d | 0xab)
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum Identify {
    Detect,
    Pending,
    Command(u8, Duration),
}

impl<E: Endpoint<B>, B: ?Sized, H: Sleep + Diag + ?Sized> Link<'_, E, B, H> {
    pub(crate) async fn identity(&mut self, how: Identify, out: &mut [u8]) -> Result<Identity> {
        let n = match how {
            Identify::Detect => self.detect(out).await?,
            Identify::Pending => self.startup(out).await?,
            Identify::Command(cmd, initial) => {
                let n = self.command_after(cmd, &[], out, initial).await?;
                if n == 0 && cmd != 2 {
                    self.command(2, &[], out).await?
                } else {
                    n
                }
            }
        };
        let id = Identity::parse(self.session.protocol, &out[..n])?;
        if id.max_write != 0 {
            if id.max_write < if E::LEGACY { 3 } else { 9 } {
                return Err(Unsupported::Geometry.into());
            }
            self.session.max_write = self.session.max_write.min(usize::from(id.max_write));
        }
        self.limit(id.max_read, out).await?;
        Ok(id)
    }
}
