//! The HWRM channel: requests through the BAR0 window, responses DMA'd
//! into host memory (Linux `bnxt_hwrm.c`: `__hwrm_req_init()`,
//! `__hwrm_send()`).
//!
//! The caller gives one [`DMA_BYTES`] buffer. A response lands at
//! [`RESP_OFF`]; a request goes to offset 0 only when it travels by
//! reference (short-command firmware, or a request longer than the
//! window). Everything here is synchronous:
//!
//! * [`Hwrm::submit`] clears the response area, writes the request
//!   (window, or host memory plus a short request in the window), issues
//!   [`Fence::DmaWrite`] ("Ensure any associated DMA buffers are written
//!   before doorbell") and rings the trigger;
//! * [`Hwrm::progress`] looks at the response header and valid byte;
//! * [`Hwrm::finish`] reads a complete response after [`Fence::DmaRead`]
//!   (Linux's `dma_rmb()` before `*valid`), clears the valid byte ("Zero
//!   valid bit for compatibility") and frees the channel.
//!
//! One command is outstanding at a time (Linux serialises on
//! `hwrm_cmd_lock`). The controller's `exec` is the `async` wrapper.

use hw::{Barrier, BusAddr, ByteSource, DmaBuffer, Fence, Mmio};

use crate::error::{Fault, Invalid};
use crate::regs::{GRCPF_REG_CHIMP_COMM, GRCPF_REG_CHIMP_COMM_TRIGGER};
use crate::wire::cmd::{Command, Req};
use crate::wire::hwrm::{
    MAX_REQ_LEN, MAX_RESP_LEN, Progress, RespHeader, SHORT_INPUT_LEN, progress, put_header,
    short_input,
};

/// Bytes of the channel's buffer.
pub const DMA_BYTES: usize = 4096;
/// Where a by-reference request goes.
pub const REQ_OFF: usize = 0;
/// Where the firmware writes the response.
pub const RESP_OFF: usize = 2048;
/// Bytes of the response area.
pub const RESP_AREA: usize = DMA_BYTES - RESP_OFF;
/// `BNXT_HWRM_DMA_ALIGN`.
pub const DMA_ALIGN: u64 = 16;
/// Bytes of the request window this driver will write.
pub const WINDOW: usize = 256;
/// The longest request this driver stages (FUNC_BACKING_STORE_CFG is
/// 0x150 bytes); longer ones are refused.
pub const STAGE: usize = 0x200;

/// A command handed to the firmware and not yet seen back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inflight {
    /// Its type.
    pub req_type: u16,
    /// Its sequence number.
    pub seq: u16,
}

/// How the channel talks to this firmware (from VER_GET).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Requests by reference (`BNXT_FW_CAP_SHORT_CMD`).
    pub short_cmd: bool,
    /// `hwrm_max_req_len`: the window.
    pub max_req_len: usize,
    /// `hwrm_max_ext_req_len`: the longest request by reference.
    pub max_ext_req_len: usize,
}

impl Geometry {
    /// Before VER_GET (and after a reset): the 128-byte window
    /// (`bp->hwrm_max_req_len = HWRM_MAX_REQ_LEN`).
    pub const DEFAULT: Self = Self {
        short_cmd: false,
        max_req_len: MAX_REQ_LEN,
        max_ext_req_len: MAX_REQ_LEN,
    };

    /// From VER_GET's `max_req_win_len` and `max_ext_req_len` (an interface
    /// older than 1.0 keeps the default window; an extended length below
    /// the window is raised to it), clamped to what this driver writes.
    #[must_use]
    pub const fn from_ver(short_cmd: bool, maj: u8, win: u16, ext: u16) -> Self {
        let mut max_req_len = MAX_REQ_LEN;
        let mut max_ext_req_len = MAX_REQ_LEN;
        if maj >= 1 {
            max_req_len = win as usize;
            max_ext_req_len = ext as usize;
        }
        if max_req_len < SHORT_INPUT_LEN {
            max_req_len = MAX_REQ_LEN;
        }
        if max_req_len > WINDOW {
            max_req_len = WINDOW;
        }
        if max_ext_req_len < MAX_REQ_LEN {
            max_ext_req_len = MAX_REQ_LEN;
        }
        if max_ext_req_len > RESP_OFF {
            max_ext_req_len = RESP_OFF;
        }
        Self {
            short_cmd,
            max_req_len,
            max_ext_req_len,
        }
    }

    /// Does a request of `len` bytes travel by reference?
    #[must_use]
    pub const fn by_reference(&self, len: usize) -> bool {
        self.short_cmd || len > self.max_req_len
    }
}

/// The channel: its buffer, sequence numbers and the command in flight.
#[derive(Debug)]
pub struct Hwrm<D> {
    buf: D,
    seq: u16,
    inflight: Option<Inflight>,
    geom: Geometry,
    out_of_seq: u32,
}

impl<D: DmaBuffer> Hwrm<D> {
    /// A channel over `buf` ([`DMA_BYTES`], [`DMA_ALIGN`]-aligned).
    /// Clears the response area; touches no register.
    pub fn new(mut buf: D) -> Result<Self, Invalid> {
        if buf.len() < DMA_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: DMA_BYTES,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(DMA_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: DMA_ALIGN });
        }
        buf.zero(RESP_OFF, RESP_AREA);
        buf.sync_for_device(RESP_OFF, RESP_AREA);
        Ok(Self {
            buf,
            seq: 0,
            inflight: None,
            geom: Geometry::DEFAULT,
            out_of_seq: 0,
        })
    }

    /// Take the geometry VER_GET reported.
    pub fn configure(&mut self, geom: Geometry) {
        self.geom = geom;
    }

    /// The geometry in effect.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.geom
    }

    /// Forget the command in flight and go back to the default window
    /// (after a firmware reset, before VER_GET).
    pub fn reset(&mut self) {
        self.inflight = None;
        self.geom = Geometry::DEFAULT;
    }

    /// The command in flight.
    #[must_use]
    pub const fn inflight(&self) -> Option<Inflight> {
        self.inflight
    }

    /// Responses for other sequence numbers seen so far ("Discarding out
    /// of seq response").
    #[must_use]
    pub const fn out_of_seq(&self) -> u32 {
        self.out_of_seq
    }

    /// Forget the command in flight (after a timeout; Linux drops the
    /// request and a late response is out of sequence for the next one).
    pub fn abandon(&mut self) {
        self.inflight = None;
    }

    /// Give back the buffer.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Bus address the firmware writes responses to.
    #[must_use]
    pub fn resp_addr(&self) -> BusAddr {
        self.buf.bus_addr_at(RESP_OFF)
    }

    /// Hand `cmd` to the firmware: clear the response area, write the
    /// request, [`Fence::DmaWrite`], ring the CHIMP trigger. Never waits.
    pub fn submit<B: Barrier + ?Sized, M: Mmio, C: Command>(
        &mut self,
        b: &B,
        regs: &M,
        cmd: &C,
    ) -> Result<Inflight, Invalid> {
        if self.inflight.is_some() {
            return Err(Invalid::Busy);
        }
        let len = cmd.req_len();
        let g = self.geom;
        if len > STAGE || (len > g.max_req_len && len > g.max_ext_req_len) {
            return Err(Invalid::RequestTooLong {
                len,
                max: g.max_ext_req_len,
            });
        }
        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        let mut req = [0u8; STAGE];
        put_header(&mut req, C::REQ_TYPE, seq, self.resp_addr().0);
        cmd.encode(&mut Req(&mut req[..len]));

        // memset(ctx->resp, 0, PAGE_SIZE) for a reused context: a stale
        // header or valid byte must not read as this command's response.
        self.buf.zero(RESP_OFF, MAX_RESP_LEN);
        self.buf.sync_for_device(RESP_OFF, MAX_RESP_LEN);

        let short;
        let window: &[u8] = if g.by_reference(len) {
            self.buf.write_bytes(REQ_OFF, &req[..len]);
            self.buf.sync_for_device(REQ_OFF, len);
            short = short_input(C::REQ_TYPE, len as u16, self.buf.bus_addr_at(REQ_OFF).0);
            &short
        } else {
            &req[..len]
        };
        let pad = if g.by_reference(len) {
            SHORT_INPUT_LEN.max(g.max_req_len.min(WINDOW))
        } else {
            g.max_req_len.min(WINDOW)
        };
        b.fence(Fence::DmaWrite);
        for (i, w) in window.as_chunks::<4>().0.iter().enumerate() {
            let v = u32::from_le_bytes(*w);
            regs.write(GRCPF_REG_CHIMP_COMM.at(i, 4), v);
        }
        for i in window.len() / 4..pad / 4 {
            regs.write(GRCPF_REG_CHIMP_COMM.at(i, 4), 0);
        }
        regs.write(GRCPF_REG_CHIMP_COMM_TRIGGER, 1);
        let f = Inflight {
            req_type: C::REQ_TYPE,
            seq,
        };
        self.inflight = Some(f);
        Ok(f)
    }

    /// Where the response to the command in flight stands. Never waits.
    /// [`Progress::OutOfSeq`] is counted and otherwise ignored.
    pub fn progress(&mut self) -> Result<Progress, Invalid> {
        let f = self.inflight.ok_or(Invalid::Idle)?;
        self.buf.sync_for_cpu(RESP_OFF, 8);
        let hdr = RespHeader::read(&self.resp());
        let len = hdr.resp_len as usize;
        let valid = if (8..=RESP_AREA).contains(&len) {
            self.buf.sync_for_cpu(RESP_OFF + len - 1, 1);
            self.buf.read_u8(RESP_OFF + len - 1)
        } else {
            0
        };
        let p = progress(&hdr, f.seq, valid, RESP_AREA);
        if matches!(p, Progress::OutOfSeq { .. }) {
            self.out_of_seq = self.out_of_seq.saturating_add(1);
        }
        Ok(p)
    }

    /// Read the completed response to the command in flight and free the
    /// channel: `Ok` with the decoded output, or the firmware's status.
    /// Call after [`progress`](Self::progress) said [`Progress::Done`] (or
    /// [`Progress::BadLen`], which this reports).
    pub fn finish<B: Barrier + ?Sized, C: Command>(
        &mut self,
        b: &B,
    ) -> Option<Result<C::Output, Fault>> {
        let f = self.inflight?;
        b.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(RESP_OFF, MAX_RESP_LEN);
        let hdr = RespHeader::read(&self.resp());
        let len = hdr.resp_len as usize;
        self.inflight = None;
        if !(8..=RESP_AREA).contains(&len) {
            return Some(Err(Fault::ResponseLen {
                req_type: f.req_type,
                len: hdr.resp_len,
            }));
        }
        let out = if hdr.error_code.is_ok() {
            Ok(C::decode(&self.resp()))
        } else {
            Err(Fault::Hwrm {
                req_type: f.req_type,
                code: hdr.error_code,
            })
        };
        self.buf.write_u8(RESP_OFF + len - 1, 0);
        self.buf.sync_for_device(RESP_OFF + len - 1, 1);
        Some(out)
    }

    fn resp(&self) -> Resp<'_, D> {
        Resp(&self.buf)
    }
}

/// The response area as a [`ByteSource`]: bytes past the area read zero,
/// as a field newer than the firmware's interface does.
struct Resp<'a, D>(&'a D);

impl<D: DmaBuffer> ByteSource for Resp<'_, D> {
    fn len(&self) -> usize {
        RESP_AREA
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        let end = (offset + dst.len()).min(RESP_AREA);
        if offset < end {
            let n = end - offset;
            self.0.read_bytes(RESP_OFF + offset, &mut dst[..n]);
            dst[n..].fill(0);
        } else {
            dst.fill(0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmd::{FuncQcaps, VerGet};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type D = HostDma<Vec<u8>>;

    fn chan() -> Hwrm<D> {
        Hwrm::new(HostDma::new(vec![0xaa; DMA_BYTES], BusAddr(0x10_0000))).unwrap()
    }

    fn respond(h: &mut Hwrm<D>, seq: u16, err: u16, body: &[(usize, u8)], len: u16) {
        let b = h.buf.bytes_mut();
        let r = &mut b[RESP_OFF..];
        r[0..2].copy_from_slice(&err.to_le_bytes());
        r[4..6].copy_from_slice(&seq.to_le_bytes());
        for &(o, v) in body {
            r[o] = v;
        }
        r[6..8].copy_from_slice(&len.to_le_bytes());
    }

    #[test]
    fn a_window_request_is_padded_and_triggered() {
        let mut h = chan();
        let regs = ArrayMmio::<0x200>::new();
        let f = h.submit(&NopHal::new(), &regs, &VerGet).unwrap();
        assert_eq!(f.seq, 0);
        assert_eq!(regs.read32(0x100), 1);
        assert_eq!(regs.read32(0x0) & 0xffff, 0); // VER_GET
        assert_eq!(regs.read32(0x0) >> 16, 0xffff); // no completion ring
        assert_eq!(regs.read32(0x10), 0x00_03_0a_01); // 1.10.3
        let resp = u64::from(regs.read32(0x8)) | u64::from(regs.read32(0xc)) << 32;
        assert_eq!(resp, 0x10_0000 + RESP_OFF as u64);
        assert!(h.submit(&NopHal::new(), &regs, &VerGet).is_err());
        // the response area was cleared
        assert_eq!(h.buf.bytes()[RESP_OFF + 7], 0);
    }

    #[test]
    fn responses_go_empty_out_of_seq_partial_done() {
        let mut h = chan();
        let regs = ArrayMmio::<0x200>::new();
        let hal = NopHal::new();
        h.submit(&hal, &regs, &FuncQcaps).unwrap();
        assert_eq!(h.progress().unwrap(), Progress::Empty);
        respond(&mut h, 9, 0, &[], 0x90);
        assert_eq!(h.progress().unwrap(), Progress::OutOfSeq { seq: 9 });
        assert_eq!(h.out_of_seq(), 1);
        respond(&mut h, 0, 0, &[(0x18, 7)], 0x90);
        assert_eq!(h.progress().unwrap(), Progress::Partial);
        respond(&mut h, 0, 0, &[(0x8f, 1)], 0x90);
        assert_eq!(h.progress().unwrap(), Progress::Done);
        let caps = h.finish::<_, FuncQcaps>(&hal).unwrap().unwrap();
        assert_eq!(caps.max_cmpl_rings, 7);
        assert_eq!(h.buf.bytes()[RESP_OFF + 0x8f], 0, "valid byte cleared");
        assert!(h.inflight().is_none());
    }

    #[test]
    fn a_failed_command_reports_its_status() {
        let mut h = chan();
        let regs = ArrayMmio::<0x200>::new();
        let hal = NopHal::new();
        h.submit(&hal, &regs, &FuncQcaps).unwrap();
        respond(&mut h, 0, 0x4, &[(0xf, 1)], 0x10);
        assert_eq!(h.progress().unwrap(), Progress::Done);
        assert_eq!(
            h.finish::<_, FuncQcaps>(&hal).unwrap(),
            Err(Fault::Hwrm {
                req_type: 0x15,
                code: crate::wire::HwrmErr::RESOURCE_ALLOC_ERROR
            })
        );
    }

    #[test]
    fn short_commands_travel_by_reference() {
        let mut h = chan();
        h.configure(Geometry::from_ver(true, 1, 128, 1024));
        let regs = ArrayMmio::<0x200>::new();
        h.submit(&NopHal::new(), &regs, &FuncQcaps).unwrap();
        assert_eq!(regs.read32(0x0), 0x4321_0015);
        assert_eq!(regs.read32(0x4) >> 16, 0x18);
        assert_eq!(regs.read32(0x8), 0x10_0000);
        assert_eq!(regs.read32(0x10), 0, "window padded");
        assert_eq!(&h.buf.bytes()[..2], &[0x15, 0]);
    }

    #[test]
    fn geometry_follows_ver_get() {
        assert_eq!(Geometry::from_ver(false, 0, 512, 512), Geometry::DEFAULT);
        let g = Geometry::from_ver(false, 1, 128, 64);
        assert_eq!((g.max_req_len, g.max_ext_req_len), (128, 128));
        assert!(g.by_reference(160));
        assert!(!g.by_reference(128));
    }
}
