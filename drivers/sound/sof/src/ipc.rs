//! The IPC channel: one host doorbell and one firmware doorbell, each with
//! a mailbox window in DSP SRAM (`hda-ipc.c`, `cnl.c`, `mtl.c` IRQ threads
//! and `*_send_msg()`, `ipc3.c`/`ipc4.c` reply and receive paths).
//!
//! Everything here is register access through BAR 4: the mailboxes are
//! SRAM behind the BAR, not host memory, so no fence or DMA sync is
//! involved. [`Channel`] is plain data (the layout, the mailbox offsets,
//! the outstanding request); the controller lends it its register handle
//! for each sync step ([`Controller::submit`](crate::Controller::submit),
//! [`Controller::poll`](crate::Controller::poll)).

use hw::Mmio;
use hw::bytes::ByteSource;

use crate::error::{Fault, Invalid, Result};
use crate::quirks::{IPC_BUSY, IpcLayout, IpcType, TargetAck};
use crate::regs::{self, Hipcctl};
use crate::wire::ipc3::{self, CmdHdr, PanicCode, ReplyCheck};
use crate::wire::ipc4::{self, Header, Notification as Ipc4Notification};

/// A mailbox window: BAR-4 offset and size.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mailbox {
    /// Offset in BAR 4.
    pub offset: u32,
    /// Size in bytes.
    pub size: u32,
}

/// A window of BAR 4 read as bytes (`sof_mailbox_read()`: `memcpy_fromio`),
/// one aligned dword access at a time.
#[derive(Debug, Clone, Copy)]
pub struct MmioBytes<'a, M> {
    regs: &'a M,
    base: usize,
    len: usize,
}

impl<'a, M: Mmio> MmioBytes<'a, M> {
    /// `len` bytes at `base` (a multiple of four).
    pub const fn new(regs: &'a M, base: usize, len: usize) -> Self {
        Self { regs, base, len }
    }
}

impl<M: Mmio> ByteSource for MmioBytes<'_, M> {
    fn len(&self) -> usize {
        self.len
    }

    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        let mut at = self.base + offset;
        let mut out = dst;
        while !out.is_empty() {
            let word = self.regs.read32(at & !3).to_le_bytes();
            let skip = at & 3;
            let n = (4 - skip).min(out.len());
            out[..n].copy_from_slice(&word[skip..skip + n]);
            out = &mut out[n..];
            at += n;
        }
    }
}

/// `sof_mailbox_write()`: copy `bytes` to BAR 4 at `at`, a dword at a
/// time (a partial last dword is zero padded).
pub fn mailbox_write<M: Mmio>(regs: &M, at: u32, bytes: &[u8]) {
    for (i, c) in bytes.chunks(4).enumerate() {
        let mut w = [0u8; 4];
        w[..c.len()].copy_from_slice(c);
        regs.write32(at as usize + 4 * i, u32::from_le_bytes(w));
    }
}

/// What the host sends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// An IPC3 message: the bytes, starting with `struct sof_ipc_cmd_hdr`.
    Ipc3(&'a [u8]),
    /// An IPC4 message: the header and the mailbox payload (may be empty).
    Ipc4 {
        /// The two doorbell words.
        header: Header,
        /// The payload.
        payload: &'a [u8],
    },
}

/// The doorbell value that tells the ROM to take the firmware from a host
/// DMA stream (`cl_dsp_init()` / `mtl_dsp_cl_init()` step "purge FW
/// request"): `ipc_req_mask | HDA_DSP_ROM_IPC_CONTROL`, plus
/// `HDA_DSP_ROM_IPC_PURGE_FW | ((stream_tag - 1) << 9)` for a cold boot.
#[must_use]
pub const fn rom_purge(stream_tag: u8, imr_boot: bool) -> u32 {
    let mut h = IPC_BUSY | ROM_IPC_CONTROL;
    if !imr_boot {
        h |= ROM_IPC_PURGE_FW | (((stream_tag.wrapping_sub(1)) as u32 & 0x1f) << 9);
    }
    h
}

/// `HDA_DSP_ROM_IPC_CONTROL`.
pub const ROM_IPC_CONTROL: u32 = 0x0100_0000;
/// `HDA_DSP_ROM_IPC_PURGE_FW`.
pub const ROM_IPC_PURGE_FW: u32 = 0x0000_4000;

/// What the outstanding request expects back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    /// An IPC3 message: its command, and the reply bytes wanted (0: the
    /// generic reply).
    Ipc3 { cmd: u32, expect: usize },
    /// An IPC4 message: its header, the reply payload bytes wanted, and
    /// whether the firmware has taken it (`DONE`).
    Ipc4 {
        header: Header,
        expect: usize,
        taken: bool,
    },
}

/// A reply to the outstanding request. Its payload (if any) is in the
/// buffer handed to [`Controller::poll`](crate::Controller::poll).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// IPC3: the generic reply header and how many bytes were copied.
    Ipc3 {
        /// `struct sof_ipc_reply`.
        reply: ipc3::Reply,
        /// Bytes in the buffer (0 when the reply was unreadable or too
        /// large).
        len: usize,
        /// `sof_ipc3_get_reply()`'s verdict.
        check: ReplyCheck,
    },
    /// IPC4: the reply header and the payload bytes copied.
    Ipc4 {
        /// The header (status in `primary`).
        header: Header,
        /// Bytes in the buffer.
        len: usize,
    },
}

impl Reply {
    /// The reply as Linux's `wait_tx_done` returns it: the payload length,
    /// or the firmware's error.
    pub const fn result(&self) -> Result<usize> {
        match *self {
            Self::Ipc3 { check, len, .. } => match check {
                ReplyCheck::Ok(_) => Ok(len),
                ReplyCheck::Error(e) => Err(crate::Error::Device(Fault::Ipc3Reply(e))),
                ReplyCheck::Empty => Err(crate::Error::Device(Fault::EmptyReply)),
                ReplyCheck::TooLarge { size } => {
                    Err(crate::Error::Device(Fault::ReplyTooLarge { size }))
                }
            },
            Self::Ipc4 { header, len } => {
                if header.status().is_ok() {
                    Ok(len)
                } else {
                    Err(crate::Error::Device(Fault::Ipc4Reply(header.status())))
                }
            }
        }
    }
}

/// A firmware-initiated message other than a reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notification {
    /// IPC3: the message header and how many bytes of it were copied.
    Ipc3 {
        /// `struct sof_ipc_cmd_hdr`.
        hdr: CmdHdr,
        /// Bytes in the buffer.
        len: usize,
    },
    /// IPC4: the header, its type, and the payload bytes copied.
    Ipc4 {
        /// The two doorbell words.
        header: Header,
        /// `SOF_IPC4_NOTIFICATION_TYPE_GET`.
        kind: Ipc4Notification,
        /// Bytes in the buffer.
        len: usize,
    },
}

/// A crash report from the doorbell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Panic {
    /// IPC3: the `SOF_IPC_PANIC_*` code (IPC4 says only "exception").
    pub code: Option<PanicCode>,
    /// IPC3: `HDA_DSP_PANIC_OFFSET(ext)`, where the oops was written.
    pub oops_offset: Option<u32>,
}

/// What one [`Controller::poll`](crate::Controller::poll) step found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound {
    /// The reply to the outstanding request.
    Reply(Reply),
    /// A notification.
    Notification(Notification),
    /// The firmware crashed.
    Panic(Panic),
    /// `FW_READY` (only while booting). IPC3: the message header (the
    /// `sof_ipc_fw_ready` itself is in the mailbox); IPC4: the header.
    FwReady {
        /// IPC4 `SOF_IPC4_FW_READY_LIB_RESTORED`.
        lib_restored: bool,
    },
}

/// The channel's state: which registers, which mailboxes, what is
/// outstanding. Plain data; [`Controller`](crate::Controller) owns it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    layout: IpcLayout,
    kind: IpcType,
    /// `host_box`: host messages (and IPC3 replies).
    pub host_box: Mailbox,
    /// `dsp_box`: firmware messages (and IPC4 reply payloads).
    pub dsp_box: Mailbox,
    pending: Option<Pending>,
    /// cAVS 1.8+ IPC3: send `PM_GATE` in the doorbell registers.
    compact: bool,
    /// The firmware has booted (`SOF_FW_BOOT_COMPLETE`): replies count.
    pub(crate) booted: bool,
}

impl Channel {
    /// A channel on `layout` speaking `kind`, with the boot-time inbox at
    /// `uplink` (`sdev->dsp_box.offset = HDA_DSP_MBOX_UPLINK_OFFSET`).
    #[must_use]
    pub const fn new(layout: IpcLayout, kind: IpcType, uplink: u32) -> Self {
        Self {
            layout,
            kind,
            host_box: Mailbox { offset: 0, size: 0 },
            dsp_box: Mailbox {
                offset: uplink,
                size: ipc3::MSG_MAX_SIZE as u32,
            },
            pending: None,
            compact: matches!(layout, IpcLayout::Cavs18 | IpcLayout::Ace)
                && matches!(kind, IpcType::Ipc3),
            booted: false,
        }
    }

    /// The IPC version.
    #[must_use]
    pub const fn kind(&self) -> IpcType {
        self.kind
    }
    /// The doorbell layout.
    #[must_use]
    pub const fn layout(&self) -> IpcLayout {
        self.layout
    }
    /// Is a request outstanding?
    #[must_use]
    pub const fn is_pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Forget the outstanding request (after a timeout or a crash).
    pub fn abandon(&mut self) {
        self.pending = None;
    }
    /// Forget everything about a booted firmware (before a reboot).
    pub fn reset(&mut self, uplink: u32) {
        *self = Self::new(self.layout, self.kind, uplink);
    }

    /// `hda_ipc4_tx_is_busy()`: is the host doorbell still busy?
    pub fn tx_busy<M: Mmio>(&self, regs: &M) -> Result<bool> {
        let v = regs.read(self.layout.req());
        if v == u32::MAX {
            return Err(crate::Error::Gone);
        }
        Ok(v & IPC_BUSY != 0)
    }

    /// `*_send_msg()`: put `req` in the host box and ring the doorbell.
    /// `Ok(false)` when the doorbell is still busy (Linux delays the
    /// message until the `DONE` interrupt: call again after a poll).
    /// `expect` is the reply payload the caller wants back.
    pub fn submit<M: Mmio>(&mut self, regs: &M, req: Request<'_>, expect: usize) -> Result<bool> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let max = self.host_box.size as usize;
        match (req, self.kind) {
            (Request::Ipc3(msg), IpcType::Ipc3) => {
                if msg.len() < CmdHdr::SIZE {
                    return Err(Invalid::NoHeader.into());
                }
                if msg.len() > max || msg.len() > ipc3::MSG_MAX_SIZE {
                    return Err(Invalid::MessageTooLarge {
                        len: msg.len(),
                        max: max.min(ipc3::MSG_MAX_SIZE),
                    }
                    .into());
                }
                if self.tx_busy(regs)? {
                    return Ok(false);
                }
                let cmd = CmdHdr::read(msg, 0).cmd;
                let compact = if self.compact {
                    ipc3::compact_pm_gate(msg)
                } else {
                    None
                };
                if let Some((dr, dd)) = compact {
                    // cnl_ipc_send_msg(): "send the message via IPC registers".
                    regs.write(self.layout.req_ext(), dd);
                    regs.write(self.layout.req(), IPC_BUSY | dr);
                } else {
                    mailbox_write(regs, self.host_box.offset, msg);
                    regs.write(self.layout.req(), IPC_BUSY);
                }
                self.pending = Some(Pending::Ipc3 { cmd, expect });
            }
            (Request::Ipc4 { header, payload }, IpcType::Ipc4) => {
                if payload.len() > max {
                    return Err(Invalid::MessageTooLarge {
                        len: payload.len(),
                        max,
                    }
                    .into());
                }
                if self.tx_busy(regs)? {
                    return Ok(false);
                }
                if !payload.is_empty() {
                    mailbox_write(regs, self.host_box.offset, payload);
                }
                regs.write(self.layout.req_ext(), header.extension);
                regs.write(self.layout.req(), header.primary | IPC_BUSY);
                self.pending = Some(Pending::Ipc4 {
                    header,
                    expect,
                    taken: false,
                });
            }
            _ => return Err(Invalid::WrongIpc.into()),
        }
        Ok(true)
    }

    /// `*_ipc_dsp_done()`: set `DONE` (write one to clear) and unmask the
    /// `DONE` interrupt.
    fn dsp_done<M: Mmio>(&self, regs: &M, ack: u32) {
        regs.write(self.layout.ack(), ack | self.layout.ack_done());
        update_ctl(regs, self.layout, Hipcctl::DONE.mask(), true);
    }

    /// `*_ipc_host_done()`: clear the firmware's busy bit and tell it the
    /// message was handled.
    fn host_done<M: Mmio>(&self, regs: &M, target: u32) {
        regs.write(self.layout.target(), target | IPC_BUSY);
        match self.layout.target_ack() {
            TargetAck::UnmaskBusy => update_ctl(regs, self.layout, Hipcctl::BUSY.mask(), true),
            TargetAck::SetDone => {
                let r = self.layout.target_ack_reg();
                let v = regs.read(r);
                regs.write(r, v | IPC_BUSY);
            }
            TargetAck::ClearBusy => {
                let r = self.layout.target_ack_reg();
                let v = regs.read(r);
                regs.write(r, v & !IPC_BUSY);
            }
        }
    }

    /// One step of the IRQ thread (`hda_dsp_ipc[4]_irq_thread()`,
    /// `cnl_ipc[4]_irq_thread()`, `mtl_ipc_irq_thread()`): the firmware's
    /// acknowledgement first, then its message. Returns at most one event;
    /// call again until `None`. Payloads land in `buf`.
    pub fn poll<M: Mmio>(&mut self, regs: &M, buf: &mut [u8]) -> Result<Option<Inbound>> {
        let ack = regs.read(self.layout.ack());
        if ack == u32::MAX {
            return Err(crate::Error::Gone);
        }
        if ack & self.layout.ack_done() != 0 {
            // "mask Done interrupt"
            update_ctl(regs, self.layout, Hipcctl::DONE.mask(), false);
            match self.pending {
                Some(Pending::Ipc3 { cmd, expect }) if self.booted => {
                    let r = self.ipc3_reply(regs, cmd, expect, buf);
                    self.dsp_done(regs, ack);
                    self.pending = None;
                    return Ok(Some(Inbound::Reply(r)));
                }
                Some(Pending::Ipc4 {
                    header,
                    expect,
                    taken: false,
                }) => {
                    self.dsp_done(regs, ack);
                    self.pending = Some(Pending::Ipc4 {
                        header,
                        expect,
                        taken: true,
                    });
                }
                // "IPC reply before FW_READY" / "unexpected ipc interrupt
                // raised": drop it, but clear it so it cannot be taken
                // for the next message's.
                _ => self.dsp_done(regs, ack),
            }
        }
        let target = regs.read(self.layout.target());
        if target == u32::MAX {
            return Err(crate::Error::Gone);
        }
        if target & IPC_BUSY == 0 {
            return Ok(None);
        }
        let ext = regs.read(self.layout.target_ext()) & self.layout.target_ext_mask();
        if matches!(self.layout, IpcLayout::Cavs15) {
            // "mask BUSY interrupt"
            update_ctl(regs, self.layout, Hipcctl::BUSY.mask(), false);
        }
        let msg = target & ipc4::MSG_MASK;
        let out = match self.kind {
            IpcType::Ipc3 => self.ipc3_rx(regs, msg, ext, buf),
            IpcType::Ipc4 => Ok(self.ipc4_rx(regs, Header::new(msg, ext), buf)),
        };
        self.host_done(regs, target);
        out
    }

    /// `sof_ipc3_get_reply()` / `hda_dsp_ipc_get_reply()`.
    fn ipc3_reply<M: Mmio>(&self, regs: &M, cmd: u32, expect: usize, buf: &mut [u8]) -> Reply {
        if ipc3::reply_unreadable(cmd) {
            // "memory windows are powered off before sending IPC reply"
            let reply = ipc3::Reply::synthetic_ok();
            return Reply::Ipc3 {
                reply,
                len: 0,
                check: reply.check(0),
            };
        }
        let mb = MmioBytes::new(
            regs,
            self.host_box.offset as usize,
            self.host_box.size as usize,
        );
        let reply = ipc3::Reply::read(&mb, 0);
        let expect = expect.min(buf.len());
        let check = reply.check(expect);
        let len = match check {
            ReplyCheck::Ok(n) if expect > 0 => {
                let n = n.min(self.host_box.size as usize);
                mb.read_into(0, &mut buf[..n]);
                n
            }
            _ => 0,
        };
        Reply::Ipc3 { reply, len, check }
    }

    /// An IPC3 firmware message: panic, `FW_READY`, or a notification
    /// (`sof_ipc3_rx_msg()`).
    fn ipc3_rx<M: Mmio>(
        &self,
        regs: &M,
        msg: u32,
        ext: u32,
        buf: &mut [u8],
    ) -> Result<Option<Inbound>> {
        if let Some(code) = ipc3::panic_of(msg) {
            return Ok(Some(Inbound::Panic(Panic {
                code: Some(code),
                oops_offset: Some(regs::panic_offset(ext)),
            })));
        }
        let mb = MmioBytes::new(regs, self.dsp_box.offset as usize, ipc3::MSG_MAX_SIZE);
        let hdr = CmdHdr::read(&mb, 0);
        if hdr.size == u32::MAX && hdr.cmd == u32::MAX {
            return Err(crate::Error::Gone);
        }
        if hdr.glb() == ipc3::glb::FW_READY && !self.booted {
            return Ok(Some(Inbound::FwReady {
                lib_restored: false,
            }));
        }
        if !hdr.size_ok() {
            return Err(Fault::BadMessage { size: hdr.size }.into());
        }
        let len = (hdr.size as usize).min(buf.len());
        mb.read_into(0, &mut buf[..len]);
        Ok(Some(Inbound::Notification(Notification::Ipc3 { hdr, len })))
    }

    /// An IPC4 firmware message: a reply, `FW_READY`, an exception, or a
    /// notification (`sof_ipc4_rx_msg()`, `sof_ipc4_get_reply()`).
    fn ipc4_rx<M: Mmio>(&mut self, regs: &M, header: Header, buf: &mut [u8]) -> Option<Inbound> {
        let mb = MmioBytes::new(
            regs,
            self.dsp_box.offset as usize,
            self.dsp_box.size as usize,
        );
        if header.is_reply() {
            return match self.pending {
                Some(Pending::Ipc4 {
                    header: req,
                    expect,
                    ..
                }) if self.booted && header.answers(req) => {
                    self.pending = None;
                    // "No other information is expected for non large
                    // config get replies"
                    let len = if header.status().is_ok() && req.is_large_config_get() {
                        let n = expect.min(buf.len()).min(self.dsp_box.size as usize);
                        mb.read_into(0, &mut buf[..n]);
                        n
                    } else {
                        0
                    };
                    Some(Inbound::Reply(Reply::Ipc4 { header, len }))
                }
                // "IPC reply before FW_READY", or not ours.
                _ => None,
            };
        }
        let Some(kind) = header.notification_kind() else {
            // Not a notification: `sof_ipc4_rx_msg()` ignores it.
            return None;
        };
        match kind {
            Ipc4Notification::FwReady { lib_restored } if !self.booted => {
                return Some(Inbound::FwReady { lib_restored });
            }
            Ipc4Notification::ExceptionCaught => {
                return Some(Inbound::Panic(Panic {
                    code: None,
                    oops_offset: None,
                }));
            }
            _ => {}
        }
        let mut len = kind.payload_len().min(buf.len());
        mb.read_into(0, &mut buf[..len]);
        if matches!(kind, Ipc4Notification::ModuleNotification)
            && len == ipc4::MODULE_NOTIFICATION_SIZE
        {
            // `event_data_size` follows the fixed part: re-read the whole.
            let extra = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]) as usize;
            let total = (len + extra).min(buf.len()).min(self.dsp_box.size as usize);
            mb.read_into(0, &mut buf[..total]);
            len = total;
        }
        Some(Inbound::Notification(Notification::Ipc4 {
            header,
            kind,
            len,
        }))
    }
}

/// `snd_sof_dsp_update_bits(.., chip->ipc_ctl, mask, on ? mask : 0)`:
/// write only when the value changes.
pub(crate) fn update_ctl<M: Mmio>(regs: &M, layout: IpcLayout, mask: u32, on: bool) {
    let r = layout.ctl();
    let old = regs.read(r).0;
    let new = if on { old | mask } else { old & !mask };
    if new != old {
        regs.write(r, Hipcctl(new));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn purge_doorbell_matches_linux() {
        // ipc_req_mask | HDA_DSP_ROM_IPC_CONTROL | PURGE_FW | ((tag - 1) << 9)
        assert_eq!(rom_purge(1, false), 0x8100_4000);
        assert_eq!(rom_purge(3, false), 0x8100_4400);
        assert_eq!(rom_purge(5, true), 0x8100_0000);
    }

    #[test]
    fn mmio_bytes_read_unaligned_ranges() {
        let m = ArrayMmio::<64>::new();
        for i in 0..16 {
            m.write32(
                i * 4,
                u32::from_le_bytes([
                    4 * i as u8,
                    4 * i as u8 + 1,
                    4 * i as u8 + 2,
                    4 * i as u8 + 3,
                ]),
            );
        }
        let b = MmioBytes::new(&m, 8, 40);
        let mut out = [0u8; 7];
        b.read_into(3, &mut out);
        assert_eq!(out, [11, 12, 13, 14, 15, 16, 17]);
        assert_eq!(b.u32_at(4), u32::from_le_bytes([12, 13, 14, 15]));
        mailbox_write(&m, 0, &[9, 8, 7, 6, 5]);
        assert_eq!(m.read32(0), u32::from_le_bytes([9, 8, 7, 6]));
        assert_eq!(m.read32(4), 5);
    }
}
