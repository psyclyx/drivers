//! USB mass storage over the Bulk-Only Transport (`drivers/usb/storage`:
//! `transport.c` `usb_stor_Bulk_transport`, `usb_stor_Bulk_max_lun`,
//! `usb_stor_Bulk_reset`, `interpret_urb_result`; `usb.c`
//! `get_transport`/`get_pipes`).
//!
//! The transport carries a caller's SCSI CDB (built with `pure-scsi`,
//! [`BulkOnly::execute`]) and data segment; it knows
//! nothing about SCSI beyond the two heuristics Linux keys on opcodes
//! (INQUIRY and READ CAPACITY residues). The CBW and CSW go through the
//! caller's `iobuf` (Linux `us->iobuf`, 32 bytes of DMA memory); the data
//! stage never passes through the driver, only its [`Segment`].
//!
//! Not here: the `unusual_devs.h` table (the flags are the caller's to
//! set), CB/CBI transports, UAS, SCSI auto-sense (a `Failed` status is
//! returned and the caller issues REQUEST SENSE), and the "device
//! skipped the data phase" check, which needs to read the data buffer.

use hw::{Barrier, BusAddr, Diag, DmaBuffer, DmaBytes, Segment, Sleep, flags, log};
use scsi::opcode::{INQUIRY, READ_CAPACITY};
use scsi::{Command, Direction};

use crate::config::Configuration;
use crate::ctrl::Config;
use crate::enumerate::{Device, clear_halt, control_msg};
use crate::error::{DISCONNECTED, Error, ErrorExt, Protocol, Result, Wait};
use crate::host::{HostController, Transfer, TransferError, transfer_msg};
use crate::wire::bot::{self, Cbw, Csw, CswStatus};
use crate::wire::ch9::{DIR_IN, DIR_OUT, RECIP_INTERFACE, SetupPacket, TYPE_CLASS};

flags! {
    /// The transport-relevant `US_FL_*` flags (`include/linux/usb_usual.h`),
    /// bit-compatible with Linux. Set by the caller (Linux takes them from
    /// `unusual_devs.h` and the `quirks=` parameter).
    pub struct StorageFlags(u32) {
        /// Allow access to LUN 0 only.
        SINGLE_LUN = 0, "US_FL_SINGLE_LUN";
        /// Multiple targets: the target id goes in the CBW LUN's high nibble.
        SCM_MULT_TARG = 2, "US_FL_SCM_MULT_TARG";
        /// The device reports bogus residues.
        IGNORE_RESIDUE = 5, "US_FL_IGNORE_RESIDUE";
        /// A 32-byte CBW (one zero byte after the 31).
        BULK32 = 6, "US_FL_BULK32";
        /// Needs a 100 µs pause between command and data phase.
        GO_SLOW = 8, "US_FL_GO_SLOW";
        /// The CSW tag does not match the CBW's.
        BULK_IGNORE_TAG = 14, "US_FL_BULK_IGNORE_TAG";
    }
}

/// The data stage of a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Data {
    /// No data stage.
    None,
    /// Device to host into the segment.
    In(Segment),
    /// Host to device from the segment.
    Out(Segment),
}

impl Data {
    /// The data stage of `cmd` at `addr`: its direction and its
    /// `data_len` bytes (what `scsi_bufflen` and `sc_data_direction` hand
    /// `usb_stor_Bulk_transport`).
    #[must_use]
    pub const fn for_command(cmd: &Command, addr: BusAddr) -> Self {
        let seg = Segment::new(addr, cmd.data_len);
        match cmd.direction {
            Direction::None => Self::None,
            Direction::In => Self::In(seg),
            Direction::Out => Self::Out(seg),
        }
    }

    const fn len(self) -> u32 {
        match self {
            Self::None => 0,
            Self::In(s) | Self::Out(s) => s.len,
        }
    }
}

/// How a command ended at the transport level (`USB_STOR_TRANSPORT_GOOD`,
/// `_FAILED`, `_NO_SENSE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CommandStatus {
    /// `Passed` or `Failed` (a `Failed` command wants REQUEST SENSE).
    pub status: CswStatus,
    /// Bytes not transferred (`scsi_get_resid`), after Linux's residue rules.
    pub residue: u32,
    /// Bytes the data stage actually moved.
    pub transferred: u32,
    /// The device sent more than asked (`USB_STOR_XFER_LONG`): Linux
    /// fakes "Illegal Request, Invalid Field in CDB" sense for a passed
    /// command (`USB_STOR_TRANSPORT_NO_SENSE`).
    pub babble: bool,
}

/// `interpret_urb_result` outcomes for a bulk transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Xfer {
    Good(u32),
    Short(u32),
    Stalled,
    Long,
    Error,
}

/// One bound Bulk-Only interface: what `struct us_data` holds for the
/// transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BulkOnly {
    /// Interface number (`us->ifnum`).
    pub interface: u8,
    /// `bInterfaceSubClass` (6 = SCSI transparent).
    pub sub_class: u8,
    /// Bulk IN endpoint address.
    pub bulk_in: u8,
    /// Bulk OUT endpoint address.
    pub bulk_out: u8,
    /// Highest LUN (`us->max_lun`), 0 until [`get_max_lun`](Self::get_max_lun).
    pub max_lun: u8,
    /// Transport flags.
    pub flags: StorageFlags,
    /// Last CBW tag (`us->tag`).
    tag: u32,
    /// The CSW signature learnt from the first CSW (`us->bcs_signature`).
    signature: Option<u32>,
}

impl BulkOnly {
    /// `iobuf` bytes the transport needs (a 32-byte CBW with `BULK32`).
    pub const IOBUF_SIZE: usize = 32;

    /// `storage_probe` for altsetting 0 of a configuration: the first
    /// mass-storage interface speaking Bulk-Only, with its first bulk IN
    /// and OUT endpoints (`get_pipes`). `None` if there is none.
    #[must_use]
    pub fn probe<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
    ) -> Option<Self> {
        config.interfaces().iter().find_map(|i| {
            let d = i.desc;
            if d.alternate_setting != 0
                || d.class != bot::class::MASS_STORAGE
                || d.protocol != bot::class::PROTOCOL_BULK
            {
                return None;
            }
            let eps = config.common_endpoints(d.interface_number, 0);
            Some(Self {
                interface: d.interface_number,
                sub_class: d.sub_class,
                bulk_in: eps.bulk_in?.address,
                bulk_out: eps.bulk_out?.address,
                max_lun: 0,
                flags: StorageFlags::NONE,
                tag: 0,
                signature: None,
            })
        })
    }

    /// The tag the next CBW will carry.
    #[must_use]
    pub const fn next_tag(&self) -> u32 {
        self.tag.wrapping_add(1)
    }

    /// `usb_stor_Bulk_max_lun`: GET_MAX_LUN; any failure, an empty reply
    /// or a value above 15 means one LUN. Sets and returns `max_lun`.
    pub async fn get_max_lun<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        iobuf: &mut D,
    ) -> Result<u8> {
        iobuf.write_u8(0, 0);
        iobuf.sync_for_device(0, 1);
        let setup = SetupPacket::new(
            DIR_IN | TYPE_CLASS | RECIP_INTERFACE,
            bot::GET_MAX_LUN,
            0,
            u16::from(self.interface),
            1,
        );
        let r = control_msg(
            host,
            hal,
            cfg,
            dev,
            setup,
            Some(Segment::new(iobuf.bus_addr(), 1)),
            cfg.timeouts.storage_max_lun,
            Wait::ClassRequest,
        )
        .await;
        let lun = match r {
            Err(e) if e.is_gone() => return Err(e),
            Ok(n) if n > 0 => {
                iobuf.sync_for_cpu(0, 1);
                let v = iobuf.read_u8(0);
                if v <= bot::MAX_LUN_LIMIT {
                    v
                } else {
                    log!(hal, Info, "Max LUN {v} is not valid, using 0 instead");
                    0
                }
            }
            _ => 0,
        };
        self.max_lun = if self.flags.contains(StorageFlags::SINGLE_LUN) {
            0
        } else {
            lun
        };
        Ok(self.max_lun)
    }

    /// [`command`](Self::command) for a `pure-scsi` [`Command`]: the CDB,
    /// direction and length come from `cmd`, the data stage is
    /// `cmd.data_len` bytes at `data` (ignored when the command has no data
    /// stage). What `usb_stor_transparent_scsi_command` hands the transport.
    #[allow(clippy::too_many_arguments)]
    pub async fn execute<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        iobuf: &mut D,
        lun: u8,
        cmd: &Command,
        data: BusAddr,
    ) -> Result<CommandStatus> {
        let stage = Data::for_command(cmd, data);
        self.command(host, hal, cfg, dev, iobuf, lun, cmd.cdb.as_bytes(), stage)
            .await
    }

    /// `usb_stor_Bulk_transport` + the transport-error half of
    /// `usb_stor_invoke_transport`: send the CBW for `cdb` on `lun`, run
    /// the data stage, read the CSW (retrying once after a zero-length
    /// CSW and once after a stall), and judge it. A transport error runs
    /// [`reset_recovery`](Self::reset_recovery) and returns
    /// `Protocol::StorageTransport` (or the reset's own error). Each
    /// stage is bounded by `storage_command`; a stage that times out is
    /// cancelled and handled as a transport error.
    #[allow(clippy::too_many_arguments)]
    pub async fn command<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        iobuf: &mut D,
        lun: u8,
        cdb: &[u8],
        data: Data,
    ) -> Result<CommandStatus> {
        if iobuf.len() < Self::IOBUF_SIZE {
            return Err(crate::error::Invalid::BufferTooSmall {
                need: Self::IOBUF_SIZE,
                have: iobuf.len(),
            }
            .into());
        }
        match self
            .transport(host, hal, cfg, dev, iobuf, lun, cdb, data)
            .await
        {
            Ok(Some(s)) => Ok(s),
            Ok(None) => {
                log!(hal, Debug, "transport error, resetting");
                self.reset_recovery(host, hal, cfg, dev).await?;
                Err(Protocol::StorageTransport.into())
            }
            Err(e) => Err(e),
        }
    }

    /// `usb_stor_bulk_transfer_buf` + `interpret_urb_result`: one bulk
    /// transfer; a stall clears the halt (`usb_stor_clear_halt`).
    #[allow(clippy::too_many_arguments)]
    async fn bulk<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        endpoint: u8,
        seg: Segment,
        token: u32,
    ) -> Result<Xfer> {
        let xfer = Transfer::new(endpoint, seg, token);
        let r = transfer_msg(
            host,
            hal,
            dev.handle,
            xfer,
            cfg.timeouts.storage_command,
            cfg.timeouts.event_poll,
        )
        .await;
        Ok(match r {
            Ok(n) if n == seg.len => Xfer::Good(n),
            Ok(n) => Xfer::Short(n),
            Err(TransferError::Stall) => match clear_halt(host, hal, cfg, dev, endpoint).await {
                Ok(()) => Xfer::Stalled,
                Err(e) if e.is_gone() => return Err(e),
                Err(_) => Xfer::Error,
            },
            Err(TransferError::Babble) => Xfer::Long,
            Err(TransferError::Disconnected) => return Err(DISCONNECTED),
            Err(TransferError::ControllerGone) => return Err(Error::Gone),
            Err(_) => Xfer::Error,
        })
    }

    /// The transport proper; `Ok(None)` is `USB_STOR_TRANSPORT_ERROR`.
    #[allow(clippy::too_many_arguments)]
    async fn transport<HC: HostController, H: Sleep + Barrier + Diag, D: DmaBuffer>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        iobuf: &mut D,
        lun: u8,
        cdb: &[u8],
        data: Data,
    ) -> Result<Option<CommandStatus>> {
        let length = data.len();
        self.tag = self.tag.wrapping_add(1);
        let tag = self.tag;
        let cbw = Cbw::new(tag, lun, cdb, length, matches!(data, Data::In(_))).ok_or(
            Error::Invalid(crate::error::Invalid::BufferTooSmall {
                need: 1,
                have: cdb.len(),
            }),
        )?;
        iobuf.write_bytes(0, &cbw.to_bytes());
        // linux: usb_stor_Bulk_transport(): `if (us->fflags & US_FL_BULK32)
        // { cbwlen = 32; us->iobuf[31] = 0; }`: the pad byte is written only
        // when it is sent (and synced with the CBW).
        let cbwlen = if self.flags.contains(StorageFlags::BULK32) {
            iobuf.write_u8(Cbw::SIZE, 0);
            32
        } else {
            Cbw::SIZE
        };
        iobuf.sync_for_device(0, cbwlen);
        let seg = Segment::new(iobuf.bus_addr(), cbwlen as u32);
        match self
            .bulk(host, hal, cfg, dev, self.bulk_out, seg, tag)
            .await?
        {
            Xfer::Good(_) => {}
            _ => return Ok(None),
        }

        // DATA STAGE.
        if self.flags.contains(StorageFlags::GO_SLOW) {
            hal.sleep(cfg.timeouts.storage_go_slow).await;
        }
        let mut transferred = 0;
        let mut babble = false;
        if let Data::In(s) | Data::Out(s) = data
            && s.len > 0
        {
            let ep = if matches!(data, Data::In(_)) {
                self.bulk_in
            } else {
                self.bulk_out
            };
            match self.bulk(host, hal, cfg, dev, ep, s, tag).await? {
                Xfer::Error => return Ok(None),
                Xfer::Long => {
                    babble = true;
                    transferred = s.len;
                }
                Xfer::Good(n) | Xfer::Short(n) => transferred = n,
                Xfer::Stalled => {}
            }
        }

        // STATUS STAGE (BOT figure 2).
        let csw_seg = Segment::new(iobuf.bus_addr(), Csw::SIZE as u32);
        let mut r = self
            .bulk(host, hal, cfg, dev, self.bulk_in, csw_seg, tag)
            .await?;
        if r == Xfer::Short(0) {
            log!(hal, Debug, "received 0-length CSW; retrying...");
            r = self
                .bulk(host, hal, cfg, dev, self.bulk_in, csw_seg, tag)
                .await?;
        }
        if r == Xfer::Stalled {
            r = self
                .bulk(host, hal, cfg, dev, self.bulk_in, csw_seg, tag)
                .await?;
        }
        if !matches!(r, Xfer::Good(_)) {
            return Ok(None);
        }
        iobuf.sync_for_cpu(0, Csw::SIZE);
        let Some(csw) = Csw::parse(&DmaBytes(&*iobuf)) else {
            return Ok(None);
        };
        Ok(self.judge(
            &csw,
            cdb,
            length,
            length - transferred.min(length),
            transferred,
            babble,
        ))
    }

    /// The CSW checks of `usb_stor_Bulk_transport` after the status
    /// stage: tag and status range, the learnt signature, the residue
    /// heuristics, and the status mapping. `None` is a transport error.
    /// `resid` is what the data stage left untransferred.
    #[must_use]
    pub fn judge(
        &mut self,
        csw: &Csw,
        cdb: &[u8],
        length: u32,
        resid: u32,
        transferred: u32,
        babble: bool,
    ) -> Option<CommandStatus> {
        let tag_ok = csw.tag == self.tag || self.flags.contains(StorageFlags::BULK_IGNORE_TAG);
        if !tag_ok || matches!(csw.status, CswStatus::Invalid(_)) {
            return None;
        }
        match self.signature {
            None => self.signature = Some(csw.signature),
            Some(s) if s != csw.signature => return None,
            Some(_) => {}
        }
        let mut resid = resid;
        if csw.residue != 0 && !self.flags.contains(StorageFlags::IGNORE_RESIDUE) {
            let op = cdb.first().copied().unwrap_or(0);
            if csw.status == CswStatus::Passed
                && resid == 0
                && ((op == INQUIRY && length == 36) || (op == READ_CAPACITY && length == 8))
            {
                self.flags = self.flags.with(StorageFlags::IGNORE_RESIDUE);
            } else {
                resid = resid.max(csw.residue.min(length));
            }
        }
        match csw.status {
            CswStatus::Passed | CswStatus::Failed => Some(CommandStatus {
                status: csw.status,
                residue: resid,
                transferred,
                babble: babble && csw.status == CswStatus::Passed,
            }),
            _ => None,
        }
    }

    /// `usb_stor_Bulk_reset` (`usb_stor_reset_common`): the class reset
    /// request, `storage_reset_settle`, then clear the halt on bulk IN and
    /// bulk OUT. The first failure is returned.
    #[allow(clippy::too_many_arguments)]
    pub async fn reset_recovery<HC: HostController, H: Sleep + Barrier + Diag>(
        &mut self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
    ) -> Result<()> {
        let setup = SetupPacket::new(
            DIR_OUT | TYPE_CLASS | RECIP_INTERFACE,
            bot::RESET_REQUEST,
            0,
            u16::from(self.interface),
            0,
        );
        control_msg(
            host,
            hal,
            cfg,
            dev,
            setup,
            None,
            cfg.timeouts.ctrl_set,
            Wait::StorageReset,
        )
        .await?;
        hal.sleep(cfg.timeouts.storage_reset_settle).await;
        let a = clear_halt(host, hal, cfg, dev, self.bulk_in).await;
        let b = clear_halt(host, hal, cfg, dev, self.bulk_out).await;
        a.and(b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bo() -> BulkOnly {
        BulkOnly {
            interface: 0,
            sub_class: 6,
            bulk_in: 0x81,
            bulk_out: 0x02,
            max_lun: 0,
            flags: StorageFlags::NONE,
            tag: 7,
            signature: None,
        }
    }
    fn csw(tag: u32, residue: u32, status: u8) -> Csw {
        Csw {
            signature: bot::CSW_SIGNATURE,
            tag,
            residue,
            status: CswStatus::from_raw(status),
        }
    }

    #[test]
    fn csw_rules_follow_usb_stor_bulk_transport() {
        let cmd = Command::read10(0, 1, false, 512);
        let read10 = cmd.cdb.as_bytes();
        let mut b = bo();
        // Good.
        let s = b.judge(&csw(7, 0, 0), read10, 512, 0, 512, false).unwrap();
        assert_eq!((s.status, s.residue), (CswStatus::Passed, 0));
        // Wrong tag, status > 2, phase error: transport errors.
        assert!(b.judge(&csw(6, 0, 0), read10, 512, 0, 512, false).is_none());
        assert!(b.judge(&csw(7, 0, 3), read10, 512, 0, 512, false).is_none());
        assert!(b.judge(&csw(7, 0, 2), read10, 512, 0, 512, false).is_none());
        // Ignore-tag flag.
        b.flags = StorageFlags::BULK_IGNORE_TAG;
        assert!(b.judge(&csw(6, 0, 0), read10, 512, 0, 512, false).is_some());
        // Residue is the max of the data stage's and the device's, capped.
        let mut b = bo();
        let s = b
            .judge(&csw(7, 100, 1), read10, 512, 12, 500, false)
            .unwrap();
        assert_eq!((s.status, s.residue), (CswStatus::Failed, 100));
        let s = b
            .judge(&csw(7, 9999, 0), read10, 512, 0, 512, false)
            .unwrap();
        assert_eq!(s.residue, 512);
        // A learnt odd signature must stay the same.
        let mut b = bo();
        let mut odd = csw(7, 0, 0);
        odd.signature = 0x1234_5678;
        assert!(b.judge(&odd, read10, 0, 0, 0, false).is_some());
        assert!(b.judge(&csw(7, 0, 0), read10, 0, 0, 0, false).is_none());
        // INQUIRY of 36 with a bogus residue on a passed command learns IGNORE_RESIDUE.
        let mut b = bo();
        let s = b
            .judge(
                &csw(7, 36, 0),
                Command::inquiry(36).cdb.as_bytes(),
                36,
                0,
                36,
                false,
            )
            .unwrap();
        assert_eq!(s.residue, 0);
        assert!(b.flags.contains(StorageFlags::IGNORE_RESIDUE));
        // Babble on a passed command is reported for fake sense.
        let mut b = bo();
        assert!(
            b.judge(&csw(7, 0, 0), read10, 512, 0, 512, true)
                .unwrap()
                .babble
        );
    }
}
