//! Frame Information Structures (SATA 3.x §10.3; Linux `ata_tf_to_fis()`,
//! `ata_tf_from_fis()`, `ahci_qc_fill_rtf()`) and the received-FIS area
//! the HBA writes them into (AHCI 1.3.1 §4.2.1, Linux `RX_FIS_*`).
//!
//! The host builds exactly one FIS type, Register Host to Device (20
//! bytes, five dwords, `cmd_fis_len = 5`). It reads three: Register Device
//! to Host (status, error, the result task file), PIO Setup (the status
//! after a PIO data-in command, which the device does not follow with a
//! D2H FIS) and Set Device Bits (NCQ completions: a bitmask of finished
//! tags plus a shared status/error).

use super::taskfile::{Status, Taskfile};

/// FIS type codes (SATA 3.x table 142).
pub mod fis_type {
    /// Register - Host to Device.
    pub const REG_H2D: u8 = 0x27;
    /// Register - Device to Host.
    pub const REG_D2H: u8 = 0x34;
    /// DMA Activate - Device to Host.
    pub const DMA_ACTIVATE: u8 = 0x39;
    /// DMA Setup - bidirectional.
    pub const DMA_SETUP: u8 = 0x41;
    /// Data - bidirectional.
    pub const DATA: u8 = 0x46;
    /// BIST Activate - bidirectional.
    pub const BIST: u8 = 0x58;
    /// PIO Setup - Device to Host.
    pub const PIO_SETUP: u8 = 0x5f;
    /// Set Device Bits - Device to Host.
    pub const SET_DEVICE_BITS: u8 = 0xa1;
}

/// Byte offsets inside the 256-byte received-FIS area (AHCI §4.2.1,
/// Linux `RX_FIS_*`).
pub mod rx_fis {
    /// DMA Setup FIS (28 bytes).
    pub const DMA_SETUP: usize = 0x00;
    /// PIO Setup FIS (20 bytes) (`RX_FIS_PIO_SETUP`).
    pub const PIO_SETUP: usize = 0x20;
    /// Register D2H FIS (20 bytes) (`RX_FIS_D2H_REG`).
    pub const D2H_REG: usize = 0x40;
    /// Set Device Bits FIS (8 bytes) (`RX_FIS_SDB`).
    pub const SDB: usize = 0x58;
    /// Unknown FIS (up to 64 bytes) (`RX_FIS_UNK`).
    pub const UNKNOWN: usize = 0x60;
    /// Size of the area (`AHCI_RX_FIS_SZ`); its base must be 256-byte
    /// aligned (PxFB bits 7:0 are reserved).
    pub const SIZE: usize = 256;
    /// Required alignment of the area.
    pub const ALIGN: u64 = 256;
}

/// Length of a Register H2D FIS in bytes.
pub const H2D_FIS_LEN: usize = 20;
/// Length of a Register H2D FIS in dwords, what the command header's CFL
/// field takes (`cmd_fis_len = 5`).
pub const H2D_FIS_DWORDS: u8 = 5;

/// A Register Host to Device FIS (SATA 3.x §10.3.4), 20 bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct H2dFis(pub [u8; H2D_FIS_LEN]);

impl H2dFis {
    /// Bit 7 of byte 1: this FIS carries a command (C); clear for a
    /// Device Control register write such as SRST.
    pub const C_BIT: u8 = 1 << 7;

    /// Encode `tf` for port multiplier port `pmp` (`ata_tf_to_fis()`).
    /// `is_cmd` sets the C bit; a software reset FIS clears it.
    #[inline]
    #[must_use]
    pub const fn encode(tf: &Taskfile, pmp: u8, is_cmd: bool) -> Self {
        let mut f = [0u8; H2D_FIS_LEN];
        f[0] = fis_type::REG_H2D;
        f[1] = pmp & 0xf;
        if is_cmd {
            f[1] |= Self::C_BIT;
        }
        f[2] = tf.command;
        f[3] = tf.feature;
        f[4] = tf.lbal;
        f[5] = tf.lbam;
        f[6] = tf.lbah;
        f[7] = tf.device;
        f[8] = tf.hob_lbal;
        f[9] = tf.hob_lbam;
        f[10] = tf.hob_lbah;
        f[11] = tf.hob_feature;
        f[12] = tf.nsect;
        f[13] = tf.hob_nsect;
        f[14] = 0;
        f[15] = tf.ctl;
        f[16] = tf.auxiliary as u8;
        f[17] = (tf.auxiliary >> 8) as u8;
        f[18] = (tf.auxiliary >> 16) as u8;
        f[19] = (tf.auxiliary >> 24) as u8;
        Self(f)
    }

    /// Decode back into a task file (for the model and for tests). The
    /// `lba48` flag is set because the FIS always carries the HOB bytes.
    #[inline]
    #[must_use]
    pub const fn decode(&self) -> Taskfile {
        let f = &self.0;
        Taskfile {
            command: f[2],
            feature: f[3],
            lbal: f[4],
            lbam: f[5],
            lbah: f[6],
            device: f[7],
            hob_lbal: f[8],
            hob_lbam: f[9],
            hob_lbah: f[10],
            hob_feature: f[11],
            nsect: f[12],
            hob_nsect: f[13],
            ctl: f[15],
            auxiliary: f[16] as u32
                | (f[17] as u32) << 8
                | (f[18] as u32) << 16
                | (f[19] as u32) << 24,
            lba48: true,
        }
    }

    /// Port multiplier port (byte 1 bits 3:0).
    #[inline(always)]
    #[must_use]
    pub const fn pmp(&self) -> u8 {
        self.0[1] & 0xf
    }
    /// Is the C bit set (command, not control)?
    #[inline(always)]
    #[must_use]
    pub const fn is_command(&self) -> bool {
        self.0[1] & Self::C_BIT != 0
    }
    /// Is this a well-formed H2D FIS (type byte)?
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.0[0] == fis_type::REG_H2D
    }
    /// The bytes.
    #[inline(always)]
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; H2D_FIS_LEN] {
        &self.0
    }
}

impl core::fmt::Debug for H2dFis {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "H2dFis(cmd={:#04x} feat={:#04x} pmp={} c={})",
            self.0[2],
            self.0[3],
            self.pmp(),
            self.is_command()
        )
    }
}

/// Length of a Register D2H FIS in bytes.
pub const D2H_FIS_LEN: usize = 20;

/// A Register Device to Host FIS (SATA 3.x §10.3.5), 20 bytes, as found
/// at [`rx_fis::D2H_REG`].
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct D2hFis(pub [u8; D2H_FIS_LEN]);

impl D2hFis {
    /// Bit 6 of byte 1: the FIS requests an interrupt (I).
    pub const I_BIT: u8 = 1 << 6;

    /// Build one from a result task file (what the model sends after a
    /// command). `interrupt` sets the I bit.
    #[must_use]
    pub const fn encode(tf: &Taskfile, pmp: u8, interrupt: bool) -> Self {
        let mut f = [0u8; D2H_FIS_LEN];
        f[0] = fis_type::REG_D2H;
        f[1] = pmp & 0xf;
        if interrupt {
            f[1] |= Self::I_BIT;
        }
        f[2] = tf.command; // status
        f[3] = tf.feature; // error
        f[4] = tf.lbal;
        f[5] = tf.lbam;
        f[6] = tf.lbah;
        f[7] = tf.device;
        f[8] = tf.hob_lbal;
        f[9] = tf.hob_lbam;
        f[10] = tf.hob_lbah;
        f[12] = tf.nsect;
        f[13] = tf.hob_nsect;
        Self(f)
    }

    /// Decode the result task file (`ata_tf_from_fis()`): status in
    /// `command`, error in `feature`.
    #[inline]
    #[must_use]
    pub const fn decode(&self) -> Taskfile {
        let f = &self.0;
        Taskfile {
            command: f[2],
            feature: f[3],
            lbal: f[4],
            lbam: f[5],
            lbah: f[6],
            device: f[7],
            hob_lbal: f[8],
            hob_lbam: f[9],
            hob_lbah: f[10],
            nsect: f[12],
            hob_nsect: f[13],
            lba48: true,
            ..Taskfile::ZERO
        }
    }

    /// The status byte.
    #[inline(always)]
    #[must_use]
    pub const fn status(&self) -> Status {
        Status(self.0[2])
    }
    /// The error byte.
    #[inline(always)]
    #[must_use]
    pub const fn error(&self) -> u8 {
        self.0[3]
    }
    /// The signature a device presents in its first D2H FIS, in PxSIG
    /// layout (`lbah:lbam:lbal:nsect`).
    #[inline]
    #[must_use]
    pub const fn signature(&self) -> u32 {
        (self.0[6] as u32) << 24
            | (self.0[5] as u32) << 16
            | (self.0[4] as u32) << 8
            | self.0[12] as u32
    }
    /// Does the type byte say D2H?
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.0[0] == fis_type::REG_D2H
    }
}

impl core::fmt::Debug for D2hFis {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "D2hFis(status={:#04x} error={:#04x})",
            self.0[2], self.0[3]
        )
    }
}

/// Length of a PIO Setup FIS in bytes.
pub const PIO_SETUP_FIS_LEN: usize = 20;

/// A PIO Setup FIS (SATA 3.x §10.3.9), 20 bytes, at [`rx_fis::PIO_SETUP`].
///
/// "After a successful execution of an ATA PIO data-in command, the device
/// doesn't send D2H Reg FIS to update the TF and the host should take TF
/// and E_Status from the preceding PIO Setup FIS" (`ahci_qc_fill_rtf()`).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct PioSetupFis(pub [u8; PIO_SETUP_FIS_LEN]);

impl PioSetupFis {
    /// Bit 5 of byte 1: data direction, 1 = device to host (D).
    pub const D_BIT: u8 = 1 << 5;
    /// Bit 6 of byte 1: interrupt (I).
    pub const I_BIT: u8 = 1 << 6;

    /// Build one (model side). `e_status` is the status after the data
    /// transfer, `count` the transfer byte count.
    #[must_use]
    pub const fn encode(tf: &Taskfile, to_host: bool, e_status: u8, count: u16) -> Self {
        let mut f = [0u8; PIO_SETUP_FIS_LEN];
        f[0] = fis_type::PIO_SETUP;
        f[1] = Self::I_BIT;
        if to_host {
            f[1] |= Self::D_BIT;
        }
        f[2] = tf.command;
        f[3] = tf.feature;
        f[4] = tf.lbal;
        f[5] = tf.lbam;
        f[6] = tf.lbah;
        f[7] = tf.device;
        f[8] = tf.hob_lbal;
        f[9] = tf.hob_lbam;
        f[10] = tf.hob_lbah;
        f[12] = tf.nsect;
        f[13] = tf.hob_nsect;
        f[15] = e_status;
        f[16] = count as u8;
        f[17] = (count >> 8) as u8;
        Self(f)
    }

    /// The result task file with `E_Status` (byte 15) as the status, as
    /// `ahci_qc_fill_rtf()` does for PIO data-in.
    #[inline]
    #[must_use]
    pub const fn decode(&self) -> Taskfile {
        let f = &self.0;
        Taskfile {
            command: f[15],
            feature: f[3],
            lbal: f[4],
            lbam: f[5],
            lbah: f[6],
            device: f[7],
            hob_lbal: f[8],
            hob_lbam: f[9],
            hob_lbah: f[10],
            nsect: f[12],
            hob_nsect: f[13],
            lba48: true,
            ..Taskfile::ZERO
        }
    }
    /// Ending status (`E_Status`).
    #[inline(always)]
    #[must_use]
    pub const fn e_status(&self) -> Status {
        Status(self.0[15])
    }
    /// Transfer count in bytes.
    #[inline(always)]
    #[must_use]
    pub const fn transfer_count(&self) -> u16 {
        self.0[16] as u16 | (self.0[17] as u16) << 8
    }
    /// Does the type byte say PIO Setup?
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.0[0] == fis_type::PIO_SETUP
    }
}

impl core::fmt::Debug for PioSetupFis {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "PioSetupFis(e_status={:#04x} error={:#04x} count={})",
            self.0[15],
            self.0[3],
            self.transfer_count()
        )
    }
}

/// Length of a Set Device Bits FIS in bytes.
pub const SDB_FIS_LEN: usize = 8;

/// A Set Device Bits FIS (SATA 3.x §10.3.7), 8 bytes, at [`rx_fis::SDB`].
///
/// Dword 0: type, `I`/`N` flags and PMP, status (bits 6:4 and 2:0; BSY is
/// never transmitted), error. Dword 1: for NCQ, the SActive bits the device
/// has completed (SATA 3.x §13.6.3.3, "SActive field").
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct SdbFis(pub [u8; SDB_FIS_LEN]);

impl SdbFis {
    /// Bit 6 of byte 1: interrupt (I).
    pub const I_BIT: u8 = 1 << 6;
    /// Bit 7 of byte 1: Notification (N): asynchronous notification,
    /// what `ahci_handle_port_interrupt()` snoops as `f0 & (1 << 15)`.
    pub const N_BIT: u8 = 1 << 7;

    /// Build one completing the tags in `sactive` with `status`/`error`.
    #[must_use]
    pub const fn encode(
        status: u8,
        error: u8,
        sactive: u32,
        interrupt: bool,
        notify: bool,
    ) -> Self {
        let mut f = [0u8; SDB_FIS_LEN];
        f[0] = fis_type::SET_DEVICE_BITS;
        if interrupt {
            f[1] |= Self::I_BIT;
        }
        if notify {
            f[1] |= Self::N_BIT;
        }
        // Status bits 7 and 3 are reserved in an SDB FIS.
        f[2] = status & 0x77;
        f[3] = error;
        f[4] = sactive as u8;
        f[5] = (sactive >> 8) as u8;
        f[6] = (sactive >> 16) as u8;
        f[7] = (sactive >> 24) as u8;
        Self(f)
    }

    /// Status byte (`ahci_qc_ncq_fill_rtf()`: `fis[2]`).
    #[inline(always)]
    #[must_use]
    pub const fn status(&self) -> Status {
        Status(self.0[2])
    }
    /// Error byte (`fis[3]`).
    #[inline(always)]
    #[must_use]
    pub const fn error(&self) -> u8 {
        self.0[3]
    }
    /// The SActive bits this FIS completes.
    #[inline(always)]
    #[must_use]
    pub const fn sactive(&self) -> u32 {
        self.0[4] as u32
            | (self.0[5] as u32) << 8
            | (self.0[6] as u32) << 16
            | (self.0[7] as u32) << 24
    }
    /// Asynchronous notification bit.
    #[inline(always)]
    #[must_use]
    pub const fn is_notification(&self) -> bool {
        self.0[1] & Self::N_BIT != 0
    }
    /// Does the type byte say SDB?
    #[inline(always)]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.0[0] == fis_type::SET_DEVICE_BITS
    }
}

impl core::fmt::Debug for SdbFis {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "SdbFis(status={:#04x} error={:#04x} sactive={:#010x} n={})",
            self.0[2],
            self.0[3],
            self.sactive(),
            self.is_notification()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn any_tf() -> impl Strategy<Value = Taskfile> {
        (any::<[u8; 13]>(), any::<u32>()).prop_map(|(b, aux)| Taskfile {
            command: b[0],
            feature: b[1],
            hob_feature: b[2],
            nsect: b[3],
            hob_nsect: b[4],
            lbal: b[5],
            lbam: b[6],
            lbah: b[7],
            hob_lbal: b[8],
            hob_lbam: b[9],
            hob_lbah: b[10],
            device: b[11],
            ctl: b[12],
            auxiliary: aux,
            lba48: true,
        })
    }

    #[test]
    fn h2d_layout_matches_ata_tf_to_fis() {
        let tf = Taskfile {
            command: 0x25,
            feature: 0x01,
            hob_feature: 0x02,
            nsect: 0x03,
            hob_nsect: 0x04,
            lbal: 0x05,
            lbam: 0x06,
            lbah: 0x07,
            hob_lbal: 0x08,
            hob_lbam: 0x09,
            hob_lbah: 0x0a,
            device: 0x40,
            ctl: 0x00,
            auxiliary: 0xdead_beef,
            lba48: true,
        };
        let f = H2dFis::encode(&tf, 0xf, true);
        assert_eq!(
            f.0,
            [
                0x27, 0x8f, 0x25, 0x01, 0x05, 0x06, 0x07, 0x40, 0x08, 0x09, 0x0a, 0x02, 0x03, 0x04,
                0x00, 0x00, 0xef, 0xbe, 0xad, 0xde
            ]
        );
        assert!(f.is_valid() && f.is_command());
        assert_eq!(f.pmp(), 0xf);
        let srst = H2dFis::encode(
            &Taskfile {
                ctl: 0x04,
                ..Taskfile::ZERO
            },
            0,
            false,
        );
        assert_eq!(srst.0[1], 0);
        assert_eq!(srst.0[15], 0x04);
    }

    #[test]
    fn d2h_signature_layout() {
        // PxSIG = lbah:lbam:lbal:nsect; the ATA signature is 0x00000101.
        let tf = Taskfile {
            command: 0x50,
            nsect: 1,
            lbal: 1,
            ..Taskfile::ZERO
        };
        let f = D2hFis::encode(&tf, 0, true);
        assert_eq!(f.signature(), 0x0000_0101);
        let atapi = Taskfile {
            nsect: 1,
            lbal: 1,
            lbam: 0x14,
            lbah: 0xeb,
            ..Taskfile::ZERO
        };
        assert_eq!(D2hFis::encode(&atapi, 0, false).signature(), 0xeb14_0101);
        assert_eq!(f.status(), Status(0x50));
        assert!(f.is_valid());
    }

    #[test]
    fn sdb_fields() {
        let f = SdbFis::encode(0xd1, 0x04, 0x8000_0005, true, true);
        assert_eq!(f.0[0], 0xa1);
        assert_eq!(f.0[1], 0xc0);
        assert_eq!(f.status(), Status(0x51)); // bit 7 stripped
        assert_eq!(f.error(), 0x04);
        assert_eq!(f.sactive(), 0x8000_0005);
        assert!(f.is_notification());
        // Linux snoops bit 15 of dword 0 for AN.
        let dw0 = u32::from_le_bytes([f.0[0], f.0[1], f.0[2], f.0[3]]);
        assert!(dw0 & (1 << 15) != 0);
    }

    #[test]
    fn pio_setup_e_status() {
        let tf = Taskfile::new(0xec);
        let f = PioSetupFis::encode(&tf, true, 0x50, 512);
        assert_eq!(f.e_status(), Status(0x50));
        assert_eq!(f.transfer_count(), 512);
        assert_eq!(f.decode().status(), Status(0x50));
        assert!(f.0[1] & PioSetupFis::D_BIT != 0);
    }

    proptest! {
        #[test]
        fn h2d_roundtrip(tf in any_tf(), pmp in 0u8..16, is_cmd: bool) {
            let f = H2dFis::encode(&tf, pmp, is_cmd);
            prop_assert_eq!(f.decode(), tf);
            prop_assert_eq!(f.pmp(), pmp);
            prop_assert_eq!(f.is_command(), is_cmd);
        }

        #[test]
        fn d2h_roundtrip(tf in any_tf()) {
            let want = Taskfile { hob_feature: 0, ctl: 0, auxiliary: 0, ..tf };
            prop_assert_eq!(D2hFis::encode(&tf, 0, true).decode(), want);
        }

        #[test]
        fn sdb_roundtrip(status: u8, error: u8, sact: u32, i: bool, n: bool) {
            let f = SdbFis::encode(status, error, sact, i, n);
            prop_assert_eq!(f.status().0, status & 0x77);
            prop_assert_eq!(f.error(), error);
            prop_assert_eq!(f.sactive(), sact);
            prop_assert_eq!(f.is_notification(), n);
        }
    }
}
