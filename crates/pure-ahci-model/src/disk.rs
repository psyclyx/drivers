//! A SATA disk behind the HBA model: IDENTIFY data, a `Vec<u8>` of
//! sectors, and the ATA command set the driver issues (ACS-3 §7; what QEMU's
//! `hw/ide/core.c` implements for `ide-hd`).
//!
//! The disk knows nothing about AHCI: it takes a task file and a data
//! buffer and returns a result task file and (for data-in) the bytes. The
//! HBA model in `lib.rs` does the FIS and PRDT plumbing.

use pure_ahci::wire::ata::{
    self, NcqErrorLog, SECTOR_SIZE, decode_trim_ranges, features, sata, smart,
};
use pure_ahci::wire::identify::{IDENTIFY_SIZE, IdentifyBuilder};
use pure_ahci::wire::taskfile::{AtaError, Status, Taskfile};

/// Static properties of a disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiskConfig {
    /// Capacity in logical sectors.
    pub sectors: u64,
    /// Logical sector size (512 or 4096).
    pub sector_size: u32,
    /// log2 of logical sectors per physical sector.
    pub log2_per_physical: u8,
    /// Model number (up to 40 chars).
    pub model: &'static str,
    /// Serial number (up to 20 chars).
    pub serial: &'static str,
    /// Firmware revision (up to 8 chars).
    pub firmware: &'static str,
    /// NCQ queue depth, 0 for no NCQ.
    pub ncq_depth: u8,
    /// LBA48 supported.
    pub lba48: bool,
    /// DATA SET MANAGEMENT / TRIM supported (reads return zero after).
    pub trim: bool,
    /// WRITE DMA FUA EXT / NCQ FUA supported.
    pub fua: bool,
    /// Device Sleep supported.
    pub devslp: bool,
    /// READ LOG DMA EXT supported.
    pub read_log_dma: bool,
    /// Power-up in standby: the first IDENTIFY returns incomplete data
    /// (word 2 = 0x37c8) until SET FEATURES - spin-up.
    pub puis: bool,
    /// Report the write cache as enabled at power-up.
    pub wcache_enabled: bool,
}

impl Default for DiskConfig {
    fn default() -> Self {
        Self {
            sectors: 16384,
            sector_size: 512,
            log2_per_physical: 0,
            model: "PURE AHCI MODEL DISK",
            serial: "PUREAHCI0000001",
            firmware: "1.0",
            ncq_depth: 32,
            lba48: true,
            trim: true,
            fua: true,
            devslp: false,
            read_log_dma: true,
            puis: false,
            wcache_enabled: true,
        }
    }
}

/// How a command moves data, as the disk sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Xfer {
    /// No data.
    None,
    /// Device to host, `len` bytes (PIO or DMA as the opcode dictates).
    In(usize),
    /// Host to device, `len` bytes.
    Out(usize),
}

/// A command's outcome.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Outcome {
    /// Result task file: status in `command`, error in `feature`.
    pub tf: Taskfile,
    /// Data for the host (data-in commands).
    pub data: Vec<u8>,
    /// Was this a PIO data-in command (result via PIO Setup FIS)?
    pub pio_in: bool,
}

impl Outcome {
    fn ok(mut tf: Taskfile) -> Self {
        tf.command = Status::DRDY | Status::DSC;
        tf.feature = 0;
        Self {
            tf,
            data: Vec::new(),
            pio_in: false,
        }
    }
    fn data(tf: Taskfile, data: Vec<u8>, pio: bool) -> Self {
        let mut o = Self::ok(tf);
        o.data = data;
        o.pio_in = pio;
        o
    }
    fn error(mut tf: Taskfile, error: u8) -> Self {
        tf.command = Status::DRDY | Status::DSC | Status::ERR;
        tf.feature = error;
        Self {
            tf,
            data: Vec::new(),
            pio_in: false,
        }
    }
    /// Did it fail?
    #[must_use]
    pub fn is_error(&self) -> bool {
        self.tf.status().is_error()
    }
}

/// The disk.
#[derive(Debug, Clone)]
pub struct Disk {
    cfg: DiskConfig,
    data: Vec<u8>,
    standby: bool,
    /// Write cache enabled.
    pub wcache: bool,
    /// DIPM enabled by the host.
    pub dipm: bool,
    /// DevSlp enabled by the host.
    pub devslp_enabled: bool,
    /// FPDMA auto-activate enabled by the host.
    pub fpdma_aa: bool,
    /// Transfer mode set (`XFER_*`), 0 if never set.
    pub xfer_mode: u8,
    /// Pending NCQ error: the aborted tag and its result task file, until
    /// log page 10h is read.
    pub ncq_error: Option<(u8, Taskfile)>,
    /// Commands executed (data path and internal), for assertions.
    pub executed: Vec<Taskfile>,
    /// FLUSH CACHE (EXT) count.
    pub flushes: u64,
}

impl Disk {
    /// A zero-filled disk.
    #[must_use]
    pub fn new(cfg: DiskConfig) -> Self {
        let bytes = (cfg.sectors * u64::from(cfg.sector_size)) as usize;
        Self {
            data: vec![0; bytes],
            standby: cfg.puis,
            wcache: cfg.wcache_enabled,
            dipm: false,
            devslp_enabled: false,
            fpdma_aa: false,
            xfer_mode: 0,
            ncq_error: None,
            executed: Vec::new(),
            flushes: 0,
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &DiskConfig {
        &self.cfg
    }
    /// The backing store.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data
    }
    /// The backing store, mutable.
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }
    /// Sector size.
    #[must_use]
    pub fn sector_size(&self) -> usize {
        self.cfg.sector_size as usize
    }

    /// The IDENTIFY DEVICE block (complete, or the PUIS-incomplete form).
    #[must_use]
    pub fn identify(&self) -> [u8; IDENTIFY_SIZE] {
        let c = &self.cfg;
        let mut b = IdentifyBuilder::new()
            .model(c.model)
            .serial(c.serial)
            .firmware(c.firmware)
            .sectors(c.sectors)
            .sector_sizes(c.sector_size, c.log2_per_physical)
            .ncq(c.ncq_depth)
            .fua(c.fua)
            .devslp(c.devslp)
            .wcache_enabled(self.wcache);
        if c.trim {
            b = b.trim(1, true);
        }
        if !c.lba48 {
            b = b.no_lba48();
        }
        if c.read_log_dma {
            // word 119 bit 3 (+ valid bit 14), word 86 bit 15
            b = b
                .word(119, 0x4008)
                .word(86, 0xc000 | (1 << 10) | (1 << 12) | (1 << 13));
        }
        if self.standby {
            // "Drive powered-up in standby mode": incomplete response
            b = b.word(2, 0x37c8);
        }
        b.build()
    }

    /// How much data the command moves and which way, from its opcode and
    /// task file; `None` for an opcode the disk does not implement.
    #[must_use]
    pub fn xfer(&self, tf: &Taskfile) -> Option<Xfer> {
        use ata::opcode as op;
        let ss = self.sector_size();
        Some(match tf.command {
            op::ID_ATA | op::ID_ATAPI => Xfer::In(SECTOR_SIZE),
            op::READ_EXT => Xfer::In(count48(tf) * ss),
            op::READ => Xfer::In(count28(tf) * ss),
            op::WRITE_EXT | op::WRITE_FUA_EXT => Xfer::Out(count48(tf) * ss),
            op::WRITE => Xfer::Out(count28(tf) * ss),
            op::FPDMA_READ => Xfer::In(tf.ncq_count() as usize * ss),
            op::FPDMA_WRITE => Xfer::Out(tf.ncq_count() as usize * ss),
            op::READ_LOG_EXT | op::READ_LOG_DMA_EXT => Xfer::In(count48(tf) * SECTOR_SIZE),
            op::DSM => Xfer::Out(count48(tf) * SECTOR_SIZE),
            op::SMART if tf.feature == smart::READ_DATA => Xfer::In(SECTOR_SIZE),
            op::FLUSH
            | op::FLUSH_EXT
            | op::SET_FEATURES
            | op::SMART
            | op::STANDBYNOW1
            | op::IDLEIMMEDIATE
            | op::STANDBY
            | op::IDLE
            | op::CHK_POWER
            | op::SLEEP
            | op::NOP => Xfer::None,
            _ => return None,
        })
    }

    /// Is the opcode an NCQ command?
    #[must_use]
    pub fn is_ncq(tf: &Taskfile) -> bool {
        matches!(
            tf.command,
            ata::opcode::FPDMA_READ
                | ata::opcode::FPDMA_WRITE
                | ata::opcode::FPDMA_SEND
                | ata::opcode::FPDMA_RECV
                | ata::opcode::NCQ_NON_DATA
        )
    }

    /// Execute `tf`; `out` is the host's data for data-out commands.
    pub fn execute(&mut self, tf: &Taskfile, out: &[u8]) -> Outcome {
        use ata::opcode as op;
        let mut tf = *tf;
        self.executed.push(tf);
        // The device-register HOB fields are only meaningful for EXT
        // commands; mark the task file so lba()/count() decode right.
        tf.lba48 = is_ext(tf.command);
        if self.ncq_error.is_some() && Self::is_ncq(&tf) {
            // ACS: after an NCQ error the device aborts queued commands
            // until the error log is read.
            return Outcome::error(tf, AtaError::ABRT);
        }
        match tf.command {
            op::ID_ATA => Outcome::data(tf, self.identify().to_vec(), true),
            // IDENTIFY PACKET DEVICE and every unknown opcode: aborted.
            op::READ | op::READ_EXT => self.read(tf, tf.lba(), tf.count() as u64),
            op::FPDMA_READ => self.read(tf, tf.lba(), u64::from(tf.ncq_count())),
            op::WRITE | op::WRITE_EXT | op::WRITE_FUA_EXT => {
                self.write(tf, tf.lba(), tf.count() as u64, out)
            }
            op::FPDMA_WRITE => self.write(tf, tf.lba(), u64::from(tf.ncq_count()), out),
            op::FLUSH | op::FLUSH_EXT => {
                self.flushes += 1;
                Outcome::ok(tf)
            }
            op::SET_FEATURES => self.set_features(tf),
            op::READ_LOG_EXT | op::READ_LOG_DMA_EXT => self.read_log(tf),
            op::DSM if tf.feature & ata::dsm::TRIM != 0 => self.trim(tf, out),
            op::SMART => Self::smart(tf),
            op::CHK_POWER => {
                let mut o = Outcome::ok(tf);
                o.tf.nsect = if self.standby { 0x00 } else { 0xff };
                o
            }
            op::STANDBYNOW1 | op::STANDBY | op::SLEEP => {
                self.standby = true;
                Outcome::ok(tf)
            }
            op::IDLEIMMEDIATE | op::IDLE => {
                self.standby = false;
                Outcome::ok(tf)
            }
            _ => Outcome::error(tf, AtaError::ABRT),
        }
    }

    fn in_range(&self, lba: u64, count: u64) -> bool {
        count > 0
            && lba
                .checked_add(count)
                .is_some_and(|end| end <= self.cfg.sectors)
    }

    fn read(&self, tf: Taskfile, lba: u64, count: u64) -> Outcome {
        if !self.in_range(lba, count) {
            return Outcome::error(tf, AtaError::IDNF);
        }
        let ss = self.sector_size() as u64;
        let start = (lba * ss) as usize;
        let end = ((lba + count) * ss) as usize;
        Outcome::data(tf, self.data[start..end].to_vec(), false)
    }

    fn write(&mut self, tf: Taskfile, lba: u64, count: u64, out: &[u8]) -> Outcome {
        if !self.in_range(lba, count) {
            return Outcome::error(tf, AtaError::IDNF);
        }
        let ss = self.sector_size() as u64;
        let start = (lba * ss) as usize;
        let len = (count * ss) as usize;
        if out.len() < len {
            // Short PRDT: the HBA would report an overflow; the disk sees a
            // truncated transfer. Treat as an aborted command.
            return Outcome::error(tf, AtaError::ABRT);
        }
        self.data[start..start + len].copy_from_slice(&out[..len]);
        Outcome::ok(tf)
    }

    fn trim(&mut self, tf: Taskfile, out: &[u8]) -> Outcome {
        if !self.cfg.trim {
            return Outcome::error(tf, AtaError::ABRT);
        }
        let ss = self.sector_size() as u64;
        for r in decode_trim_ranges(out) {
            if !self.in_range(r.lba, u64::from(r.count)) {
                return Outcome::error(tf, AtaError::IDNF);
            }
            let start = (r.lba * ss) as usize;
            let end = ((r.lba + u64::from(r.count)) * ss) as usize;
            self.data[start..end].fill(0);
        }
        Outcome::ok(tf)
    }

    fn set_features(&mut self, tf: Taskfile) -> Outcome {
        match tf.feature {
            features::XFER => {
                // UDMA0..6, MWDMA0..2, PIO0..4 are accepted; the mode is
                // recorded for assertions.
                let m = tf.nsect;
                let ok = (0x40..=0x46).contains(&m)
                    || (0x20..=0x22).contains(&m)
                    || (0x08..=0x0c).contains(&m)
                    || m == 0x01;
                if !ok {
                    return Outcome::error(tf, AtaError::ABRT);
                }
                self.xfer_mode = m;
                Outcome::ok(tf)
            }
            features::WC_ON => {
                self.wcache = true;
                Outcome::ok(tf)
            }
            features::WC_OFF => {
                self.wcache = false;
                Outcome::ok(tf)
            }
            features::SPINUP => {
                self.standby = false;
                Outcome::ok(tf)
            }
            features::SATA_ENABLE | features::SATA_DISABLE => {
                let on = tf.feature == features::SATA_ENABLE;
                match tf.nsect {
                    sata::FPDMA_AA if self.cfg.ncq_depth > 0 => self.fpdma_aa = on,
                    sata::DIPM => self.dipm = on,
                    sata::DEVSLP if self.cfg.devslp => self.devslp_enabled = on,
                    _ => return Outcome::error(tf, AtaError::ABRT),
                }
                Outcome::ok(tf)
            }
            _ => Outcome::error(tf, AtaError::ABRT),
        }
    }

    fn read_log(&mut self, tf: Taskfile) -> Outcome {
        if tf.command == ata::opcode::READ_LOG_DMA_EXT && !self.cfg.read_log_dma {
            return Outcome::error(tf, AtaError::ABRT);
        }
        let log = tf.lbal;
        let page = u16::from(tf.lbam) | u16::from(tf.lbah) << 8;
        let pages = tf.count();
        if pages != 1 {
            return Outcome::error(tf, AtaError::ABRT);
        }
        match (log, page) {
            (ata::log::SATA_NCQ, 0) => {
                let p = match self.ncq_error.take() {
                    Some((tag, rtf)) => NcqErrorLog::encode(tag, &rtf, false),
                    None => NcqErrorLog::encode(0, &Taskfile::ZERO, true),
                };
                Outcome::data(tf, p.to_vec(), tf.command == ata::opcode::READ_LOG_EXT)
            }
            (ata::log::DIRECTORY, 0) => {
                let mut p = vec![0u8; SECTOR_SIZE];
                p[0] = 1; // version
                p[2 * 0x10] = 1; // log 10h: 1 page
                p[2 * 0x30] = 9; // log 30h: 9 pages
                Outcome::data(tf, p, tf.command == ata::opcode::READ_LOG_EXT)
            }
            (ata::log::IDENTIFY_DEVICE, p) if p == u16::from(ata::log::PAGE_SATA_SETTINGS) => {
                let mut page = vec![0u8; SECTOR_SIZE];
                // DevSlp timing at 0x30: MDAT 20 ms, DETO 30 ms, valid.
                page[0x30] = 20;
                page[0x31] = 30;
                page[0x37] = 0x80;
                // NCQ priority supported (byte 9 bit 3) when NCQ is.
                if self.cfg.ncq_depth > 0 {
                    page[9] |= 1 << 3;
                }
                Outcome::data(tf, page, tf.command == ata::opcode::READ_LOG_EXT)
            }
            _ => Outcome::error(tf, AtaError::ABRT),
        }
    }

    fn smart(tf: Taskfile) -> Outcome {
        if tf.lbam != smart::LBAM_KEY || tf.lbah != smart::LBAH_KEY {
            return Outcome::error(tf, AtaError::ABRT);
        }
        match tf.feature {
            smart::READ_DATA => {
                let mut p = vec![0u8; SECTOR_SIZE];
                p[0] = 0x10; // revision
                let sum = p[..511].iter().fold(0u8, |a, b| a.wrapping_add(*b));
                p[511] = 0u8.wrapping_sub(sum);
                Outcome::data(tf, p, true)
            }
            smart::RETURN_STATUS | smart::ENABLE => Outcome::ok(tf),
            _ => Outcome::error(tf, AtaError::ABRT),
        }
    }

    /// Record an NCQ error for `tag` with result `tf` (fault injection):
    /// the device will abort further NCQ commands until log 10h is read.
    pub fn set_ncq_error(&mut self, tag: u8, tf: Taskfile) {
        self.ncq_error = Some((tag, tf));
    }

    /// Reset the device state (COMRESET / SRST): standby per PUIS, feature
    /// enables cleared, pending NCQ error forgotten.
    pub fn reset(&mut self) {
        self.standby = self.cfg.puis;
        self.ncq_error = None;
        self.fpdma_aa = false;
        self.dipm = false;
        self.devslp_enabled = false;
        self.xfer_mode = 0;
        self.wcache = self.cfg.wcache_enabled;
    }

    /// The signature a disk presents.
    #[must_use]
    pub const fn signature() -> u32 {
        0x0000_0101
    }
}

fn is_ext(op: u8) -> bool {
    use ata::opcode as o;
    matches!(
        op,
        o::READ_EXT
            | o::WRITE_EXT
            | o::WRITE_FUA_EXT
            | o::FPDMA_READ
            | o::FPDMA_WRITE
            | o::READ_LOG_EXT
            | o::READ_LOG_DMA_EXT
            | o::DSM
            | o::FLUSH_EXT
            | o::PIO_READ_EXT
            | o::PIO_WRITE_EXT
    )
}

fn count48(tf: &Taskfile) -> usize {
    let n = usize::from(tf.nsect) | usize::from(tf.hob_nsect) << 8;
    if n == 0 { 65536 } else { n }
}

fn count28(tf: &Taskfile) -> usize {
    if tf.nsect == 0 {
        256
    } else {
        usize::from(tf.nsect)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_ahci::wire::identify::Identify;

    #[test]
    fn identify_and_rw() {
        let mut disk = Disk::new(DiskConfig::default());
        let id = Identify(&disk.identify()[..]);
        assert!(id.is_ata() && id.has_lba48() && id.has_ncq() && id.has_trim());
        assert_eq!(id.sectors(), 16384);
        assert!(id.has_read_log_dma_ext());
        let write = ata::write_dma(10, 2, true).unwrap();
        let payload: Vec<u8> = (0..1024u32).map(|i| i as u8).collect();
        assert!(!disk.execute(&write.tf, &payload).is_error());
        let read = ata::read_dma(10, 2, true).unwrap();
        let out = disk.execute(&read.tf, &[]);
        assert_eq!(out.data, payload);
        let bad = ata::read_dma(16383, 2, true).unwrap();
        assert!(disk.execute(&bad.tf, &[]).error_is(AtaError::IDNF));
        // NCQ
        let queued = ata::read_fpdma(10, 1).unwrap().with_tag(7);
        assert_eq!(disk.xfer(&queued.tf), Some(Xfer::In(512)));
        assert_eq!(disk.execute(&queued.tf, &[]).data, payload[..512]);
        // TRIM zeroes
        let mut page = [0u8; 512];
        ata::encode_trim_ranges(&mut page, 10, 2).unwrap();
        assert!(
            !disk
                .execute(&ata::dsm_trim(1).unwrap().tf, &page)
                .is_error()
        );
        assert!(disk.execute(&read.tf, &[]).data.iter().all(|b| *b == 0));
        // log 10h without an error says "not queued"
        let log = ata::read_log_ext(ata::log::SATA_NCQ, 0, 1).unwrap();
        let out = disk.execute(&log.tf, &[]);
        assert!(out.data[0] & 0x80 != 0);
        assert!(out.pio_in);
        assert_eq!(
            disk.execute(&ata::flush_cache(true).tf, &[]).tf.status(),
            Status(0x50)
        );
        assert_eq!(disk.flushes, 1);
    }

    trait ErrorIs {
        fn error_is(&self, e: u8) -> bool;
    }
    impl ErrorIs for Outcome {
        fn error_is(&self, e: u8) -> bool {
            self.is_error() && self.tf.error().0 == e
        }
    }

    #[test]
    fn puis_sequence() {
        let mut d = Disk::new(DiskConfig {
            puis: true,
            ..DiskConfig::default()
        });
        let id = d.execute(&ata::identify_device().tf, &[]);
        assert_eq!(Identify(&id.data[..]).word(2), 0x37c8);
        assert!(
            !d.execute(&ata::set_features(features::SPINUP, 0).tf, &[])
                .is_error()
        );
        let id = d.execute(&ata::identify_device().tf, &[]);
        assert_ne!(Identify(&id.data[..]).word(2), 0x37c8);
        assert!(
            d.execute(&ata::set_features(0x55, 0).tf, &[])
                .error_is(AtaError::ABRT)
        );
        assert!(
            !d.execute(&ata::set_xfer_mode(ata::xfer::UDMA_6).tf, &[])
                .is_error()
        );
        assert_eq!(d.xfer_mode, 0x46);
        assert!(
            d.execute(&ata::set_xfer_mode(0x47).tf, &[])
                .error_is(AtaError::ABRT)
        );
    }
}
