//! The CRB register set (TCG PTP §6.5) in front of the responder: the
//! locality head, the control area at `0x40`, and overlapping command and
//! response buffers at `0x80`, the layout QEMU's `tpm-crb` and most
//! firmware present.

use std::time::Duration;

use hw::Instant;
use sim::Width;
use tpm::regs::crb;

/// Region offsets on the canonical layout (head at 0, tail at
/// `crb::TAIL`), from the driver's `regs::crb` maps.
mod off {
    use super::crb;
    const T: usize = crb::TAIL;
    pub(super) const LOC_STATE: usize = crb::LOC_STATE.offset;
    pub(super) const LOC_CTRL: usize = crb::LOC_CTRL.offset;
    pub(super) const LOC_STS: usize = crb::LOC_STS.offset;
    pub(super) const INTF_ID: usize = crb::INTF_ID.offset;
    pub(super) const INTF_ID_HI: usize = INTF_ID + 4;
    pub(super) const CTRL_REQ: usize = T + crb::CTRL_REQ.offset;
    pub(super) const CTRL_STS: usize = T + crb::CTRL_STS.offset;
    pub(super) const CTRL_CANCEL: usize = T + crb::CTRL_CANCEL.offset;
    pub(super) const CTRL_START: usize = T + crb::CTRL_START.offset;
    pub(super) const INT_ENABLE: usize = T + crb::CTRL_INT_ENABLE.offset;
    pub(super) const INT_STS: usize = T + crb::CTRL_INT_STS.offset;
    pub(super) const CMD_SIZE: usize = T + crb::CTRL_CMD_SIZE.offset;
    pub(super) const CMD_PA_LOW: usize = T + crb::CTRL_CMD_PA_LOW.offset;
    pub(super) const CMD_PA_HIGH: usize = T + crb::CTRL_CMD_PA_HIGH.offset;
    pub(super) const RSP_SIZE: usize = T + crb::CTRL_RSP_SIZE.offset;
    pub(super) const RSP_PA: usize = T + crb::CTRL_RSP_PA.offset;
    pub(super) const RSP_PA_HI: usize = RSP_PA + 4;
}

use crate::responder::Responder;
use crate::{Fault, Faults};

/// Static CRB properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrbConfig {
    /// Physical address the region is mapped at (what the `TPM2` table
    /// would say; the command/response address registers report
    /// `region_pa + 0x80`).
    pub region_pa: u64,
    /// Command/response buffer bytes (QEMU: `0xf80` to fill a 4 KiB page).
    pub buffer_size: u32,
    /// Report a separate response buffer at `0x80 + buffer_size` rather
    /// than one overlapping the command buffer.
    pub separate_rsp: bool,
    /// Time for `goIdle`/`cmdReady`/locality requests to be acknowledged.
    pub handshake_latency: Duration,
    /// Time from `CTRL_START` to completion.
    pub exec_latency: Duration,
    /// `TPM_CRB_INTF_ID`.
    pub intf_id: u64,
}

impl CrbConfig {
    /// Where the buffers start.
    pub const BUFFER_OFFSET: usize = 0x80;
}

impl Default for CrbConfig {
    fn default() -> Self {
        Self {
            region_pa: 0xFED4_0000,
            buffer_size: 0xf80,
            separate_rsp: false,
            handshake_latency: Duration::from_micros(20),
            exec_latency: Duration::from_micros(500),
            // CRB active, TIS+CRB capable, locality 0-4, version 1.
            intf_id: 0x0000_0000_0001_6111,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    None,
    CmdReady(Instant),
    GoIdle(Instant),
}

/// The CRB register set.
#[derive(Debug)]
pub struct CrbModel {
    cfg: CrbConfig,
    loc_assigned: bool,
    loc_change_at: Option<(Instant, bool)>,
    idle: bool,
    pending: Pending,
    ctrl_req: u32,
    start: bool,
    exec_done: Option<Instant>,
    cancel: u32,
    int_enable: u32,
    int_sts: u32,
    buf: Vec<u8>,
    rsp_buf: Vec<u8>,
    now: Instant,
    /// `CTRL_START` invocations.
    pub starts: u64,
    /// Commands executed while a cancel was pending.
    pub canceled: u64,
}

impl CrbModel {
    /// A CRB at power-on: idle, no locality assigned.
    #[must_use]
    pub fn new(cfg: CrbConfig) -> Self {
        Self {
            cfg,
            loc_assigned: false,
            loc_change_at: None,
            idle: true,
            pending: Pending::None,
            ctrl_req: 0,
            start: false,
            exec_done: None,
            cancel: 0,
            int_enable: 0,
            int_sts: 0,
            buf: vec![0; cfg.buffer_size as usize],
            rsp_buf: vec![0; cfg.buffer_size as usize],
            now: Instant::ZERO,
            starts: 0,
            canceled: 0,
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &CrbConfig {
        &self.cfg
    }
    /// Is the TPM idle (`CTRL_STS.tpmIdle`)?
    #[must_use]
    pub fn is_idle(&self) -> bool {
        self.idle
    }
    /// Is locality 0 assigned?
    #[must_use]
    pub fn locality_assigned(&self) -> bool {
        self.loc_assigned
    }
    /// Region bytes the model occupies.
    #[must_use]
    pub fn region_len(&self) -> usize {
        Self::rsp_offset(&self.cfg) + self.cfg.buffer_size as usize
    }

    fn rsp_offset(cfg: &CrbConfig) -> usize {
        if cfg.separate_rsp {
            CrbConfig::BUFFER_OFFSET + cfg.buffer_size as usize
        } else {
            CrbConfig::BUFFER_OFFSET
        }
    }

    /// Settle handshakes and execution at `now`.
    pub fn advance(&mut self, now: Instant, tpm: &mut Responder, faults: Faults) {
        self.now = now;
        if let Some((at, assign)) = self.loc_change_at
            && now >= at
        {
            self.loc_change_at = None;
            let refused = if assign {
                faults.has(Fault::LocalityDenied)
            } else {
                faults.has(Fault::LocalityStuck)
            };
            if !refused {
                self.loc_assigned = assign;
            }
        }
        match self.pending {
            Pending::CmdReady(at) if now >= at => {
                self.pending = Pending::None;
                if !faults.has(Fault::NeverReady) {
                    self.ctrl_req &= !crb::CTRL_REQ_CMD_READY;
                    self.idle = false;
                }
            }
            Pending::GoIdle(at) if now >= at => {
                self.pending = Pending::None;
                if !faults.has(Fault::NeverIdle) {
                    self.ctrl_req &= !crb::CTRL_REQ_GO_IDLE;
                    self.idle = true;
                }
            }
            _ => {}
        }
        if let Some(done) = self.exec_done
            && now >= done
            && !faults.has(Fault::NeverCompletes)
        {
            self.exec_done = None;
            if faults.has(Fault::Abort) {
                // Another agent cancelled: the command is abandoned and
                // `start` stays set.
                self.cancel = crb::CANCEL_INVOKE;
                self.canceled += 1;
                return;
            }
            if self.cancel & crb::CANCEL_INVOKE != 0 {
                self.canceled += 1;
            } else {
                let len = tpm::Header::parse(&self.buf)
                    .map_or(0, |h| h.length as usize)
                    .min(self.buf.len());
                let rsp = tpm.execute(&self.buf[..len]);
                let n = rsp.len().min(self.rsp_buf.len());
                self.rsp_buf[..n].copy_from_slice(&rsp[..n]);
                if !self.cfg.separate_rsp {
                    self.buf[..n].copy_from_slice(&rsp[..n]);
                }
            }
            self.start = false;
            self.int_sts |= 1;
        }
    }

    /// When does the model next want to be ticked?
    #[must_use]
    pub fn next_event(&self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        let mut want = |t: Instant| next = Some(next.map_or(t, |n| n.min(t)));
        if let Some((at, _)) = self.loc_change_at {
            want(at);
        }
        match self.pending {
            Pending::CmdReady(at) | Pending::GoIdle(at) => want(at),
            Pending::None => {}
        }
        if let Some(d) = self.exec_done {
            want(d);
        }
        next
    }

    fn ctrl_sts(&self, faults: Faults) -> u32 {
        let mut s = 0;
        if self.idle {
            s |= crb::CTRL_STS_TPM_IDLE;
        }
        if faults.has(Fault::CrbError) {
            s |= crb::CTRL_STS_ERROR;
        }
        s
    }

    fn reg_read(&self, off: usize, faults: Faults) -> u32 {
        let rsp_off = Self::rsp_offset(&self.cfg);
        match off {
            off::LOC_STATE => {
                let mut v = 0x80; // tpmRegValidSts
                if self.loc_assigned {
                    v |= 0x02;
                }
                v
            }
            off::LOC_STS => u32::from(self.loc_assigned), // locSts.Granted
            off::INTF_ID => self.cfg.intf_id as u32,
            off::INTF_ID_HI => (self.cfg.intf_id >> 32) as u32,
            off::CTRL_REQ => self.ctrl_req,
            off::CTRL_STS => self.ctrl_sts(faults),
            off::CTRL_CANCEL => self.cancel,
            off::CTRL_START => u32::from(self.start),
            off::INT_ENABLE => self.int_enable,
            off::INT_STS => self.int_sts,
            off::CMD_SIZE | off::RSP_SIZE => self.cfg.buffer_size,
            off::CMD_PA_LOW => (self.cfg.region_pa + CrbConfig::BUFFER_OFFSET as u64) as u32,
            off::CMD_PA_HIGH => {
                ((self.cfg.region_pa + CrbConfig::BUFFER_OFFSET as u64) >> 32) as u32
            }
            off::RSP_PA => (self.cfg.region_pa + rsp_off as u64) as u32,
            off::RSP_PA_HI => ((self.cfg.region_pa + rsp_off as u64) >> 32) as u32,
            _ => 0,
        }
    }

    /// Register read.
    pub fn read(&mut self, offset: usize, width: Width, faults: Faults) -> u64 {
        let rsp_off = Self::rsp_offset(&self.cfg);
        if offset >= rsp_off && offset + width.bytes() <= rsp_off + self.rsp_buf.len() {
            return bytes_read(&self.rsp_buf, offset - rsp_off, width);
        }
        if offset >= CrbConfig::BUFFER_OFFSET
            && offset + width.bytes() <= CrbConfig::BUFFER_OFFSET + self.buf.len()
        {
            return bytes_read(&self.buf, offset - CrbConfig::BUFFER_OFFSET, width);
        }
        if offset >= CrbConfig::BUFFER_OFFSET {
            return width.mask();
        }
        let lo = u64::from(self.reg_read(offset & !3, faults));
        let hi = if width == Width::W64 {
            u64::from(self.reg_read((offset & !3) + 4, faults))
        } else {
            0
        };
        ((lo | (hi << 32)) >> ((offset & 3) * 8)) & width.mask()
    }

    /// Register write.
    pub fn write(&mut self, offset: usize, width: Width, value: u64, _faults: Faults) {
        if offset >= CrbConfig::BUFFER_OFFSET
            && offset + width.bytes() <= CrbConfig::BUFFER_OFFSET + self.buf.len()
        {
            // The command buffer is only writable while not executing.
            if !self.start {
                bytes_write(
                    &mut self.buf,
                    offset - CrbConfig::BUFFER_OFFSET,
                    width,
                    value,
                );
            }
            return;
        }
        let v = value as u32;
        match offset {
            off::LOC_CTRL => {
                if v & crb::LOC_CTRL_REQUEST_ACCESS != 0 {
                    self.loc_change_at = Some((self.now + self.cfg.handshake_latency, true));
                }
                if v & crb::LOC_CTRL_RELINQUISH != 0 {
                    self.loc_change_at = Some((self.now + self.cfg.handshake_latency, false));
                }
            }
            off::CTRL_REQ => {
                if v & crb::CTRL_REQ_CMD_READY != 0 {
                    self.ctrl_req |= crb::CTRL_REQ_CMD_READY;
                    self.pending = Pending::CmdReady(self.now + self.cfg.handshake_latency);
                }
                if v & crb::CTRL_REQ_GO_IDLE != 0 {
                    self.ctrl_req |= crb::CTRL_REQ_GO_IDLE;
                    self.pending = Pending::GoIdle(self.now + self.cfg.handshake_latency);
                }
            }
            off::CTRL_CANCEL => self.cancel = v & crb::CANCEL_INVOKE,
            off::CTRL_START => {
                if v & crb::START_INVOKE != 0 && !self.start && !self.idle && self.loc_assigned {
                    self.start = true;
                    self.starts += 1;
                    self.exec_done = Some(self.now + self.cfg.exec_latency);
                }
            }
            off::INT_ENABLE => self.int_enable = v,
            off::INT_STS => self.int_sts &= !v,
            _ => {}
        }
    }
}

fn bytes_read(buf: &[u8], off: usize, width: Width) -> u64 {
    let mut v = 0u64;
    for i in 0..width.bytes() {
        v |= u64::from(buf[off + i]) << (8 * i);
    }
    v
}

fn bytes_write(buf: &mut [u8], off: usize, width: Width, value: u64) {
    for i in 0..width.bytes() {
        buf[off + i] = ((value >> (8 * i)) & 0xff) as u8;
    }
}
