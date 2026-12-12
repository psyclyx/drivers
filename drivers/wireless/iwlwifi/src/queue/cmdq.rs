//! The host command queue (`tx-gen2.c` `iwl_pcie_gen2_enqueue_hcmd()`,
//! `tx.c` `iwl_pcie_enqueue_hcmd()`, `iwl_pcie_hcmd_complete()`,
//! `iwl_pcie_cmdq_reclaim()`).
//!
//! Two buffers: the TFD ring ([`TfdFormat::ring_bytes`]: `window` × 256
//! bytes on 22000 and later, 256 × 128 on the gen1 transport, whose TFDs
//! are indexed by the full pointer) and the command buffers (`window` ×
//! [`CMD_SLOT`] bytes). Slot *i*'s buffer holds a copy of the command's
//! first [`IWL_FIRST_TB_SIZE`] bytes at offset 0 (the bidirectional first
//! TB, `txq->first_tb_bufs[i]`, 64-byte aligned) and the whole command
//! (header + payload, `struct iwl_device_cmd`) at [`CMD_OFFSET`]. A TFD
//! points at both: TB0 at the copy, TB1 at the rest of the command, then
//! any caller-mapped segments (`IWL_HCMD_DFL_NOCOPY`).
//!
//! The gen2 transport always sends the wide header; the gen1 transport
//! sends the 4-byte `struct iwl_cmd_header` for group 0 and the wide one
//! otherwise (`iwl_pcie_enqueue_hcmd()`).
//!
//! ## Memory ordering
//!
//! [`CmdQueue::submit`] writes the command and the TFD, syncs both for the
//! device and issues [`Fence::DmaWrite`] before the `HBUS_TARG_WRPTR`
//! store (`iwl_txq_inc_wr_ptr()`'s `writel()`).

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Segment};

use crate::error::{Error, Fault, Invalid};
use crate::queue::TfdPointers;
use crate::regs::HBUS_TARG_WRPTR;
use crate::wire::cmd::{
    CMD_HEADER_LEN, CMD_HEADER_WIDE_LEN, CmdId, IWL_FIRST_TB_SIZE, Seq, TFD_MAX_PAYLOAD_SIZE,
    group, narrow_header, wide_header,
};
use crate::wire::tfd::{TFD_SIZE, TfdFormat, TfdImage, crosses_4g_boundary, fits_36_bits};

/// Bytes of command buffer per slot.
pub const CMD_SLOT: usize = 512;
/// Offset of the full command in a slot (after the 64-byte first-TB copy).
pub const CMD_OFFSET: usize = 64;
/// TFD rings must be 256-byte aligned (`FH_MEM_CBBC_QUEUE` takes bits
/// 35:8; the TFH TFD size).
pub const TFD_ALIGN: u64 = TFD_SIZE as u64;

/// The host command queue.
#[derive(Debug)]
pub struct CmdQueue<D> {
    tfds: D,
    cmds: D,
    ptr: TfdPointers,
    queue: u8,
    format: TfdFormat,
}

/// Can the device reach `[addr, addr + len)` through `format`'s DMA
/// (36 bits on gen1; no 4 GiB crossing on TFH)?
pub(crate) const fn dma_ok(format: TfdFormat, addr: u64, len: usize) -> bool {
    match format {
        TfdFormat::Gen1 => fits_36_bits(addr, len as u64),
        TfdFormat::Tfh => !crosses_4g_boundary(addr, len as u32),
    }
}

/// Check a TFD ring and slot buffer pair for `window` entries wrapping at
/// `max`.
pub(crate) fn check_buffers<D: DmaBuffer>(
    format: TfdFormat,
    tfds: &D,
    cmds: &D,
    window: u32,
    max: u32,
    slot: usize,
) -> Result<(), Invalid> {
    let need = format.ring_bytes(window, max);
    if tfds.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: tfds.len(),
        });
    }
    if !tfds.bus_addr().is_aligned(TFD_ALIGN) {
        return Err(Invalid::BufferMisaligned { align: TFD_ALIGN });
    }
    let need = window as usize * slot;
    if cmds.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: cmds.len(),
        });
    }
    if !cmds.bus_addr().is_aligned(64) {
        return Err(Invalid::BufferMisaligned { align: 64 });
    }
    // linux: iwl_pcie_ctxt_info_dma_alloc_coherent() retries allocations
    // that cross 4 GiB; the gen1 DMA mask is 36 bits. Here the caller's
    // memory must already comply.
    for (b, len) in [(tfds.bus_addr(), tfds.len()), (cmds.bus_addr(), cmds.len())] {
        if !dma_ok(format, b.0, len) {
            return Err(dma_refusal(format, b.0, len));
        }
    }
    Ok(())
}

/// The error for memory `format`'s DMA cannot reach.
pub(crate) const fn dma_refusal(format: TfdFormat, addr: u64, len: usize) -> Invalid {
    match format {
        TfdFormat::Gen1 => Invalid::AddressBits { addr, bits: 36 },
        TfdFormat::Tfh => Invalid::Crosses4G {
            addr,
            len: len as u32,
        },
    }
}

impl<D: DmaBuffer> CmdQueue<D> {
    /// Bytes of TFD ring a queue of `window` entries wrapping at `max`
    /// needs in `format`.
    #[must_use]
    pub const fn tfd_bytes(format: TfdFormat, window: u32, max: u32) -> usize {
        format.ring_bytes(window, max)
    }
    /// Bytes of command buffer a queue of `window` entries needs.
    #[must_use]
    pub const fn cmd_bytes(window: u32) -> usize {
        window as usize * CMD_SLOT
    }

    /// A command queue of `window` entries (the family's
    /// [`cmd_queue_size`](crate::family::MacCfg::cmd_queue_size)) in the
    /// family's TFD `format` over `tfds` and `cmds`, as hardware queue
    /// `queue` (`trans->conf.cmd_queue`), with pointers wrapping at
    /// `max_tfd_queue_size`. Touches no memory.
    pub fn new(
        format: TfdFormat,
        tfds: D,
        cmds: D,
        window: u32,
        max_tfd_queue_size: u32,
        queue: u8,
    ) -> Result<Self, Error> {
        let ptr = TfdPointers::new(window, max_tfd_queue_size, 0).ok_or(Invalid::QueueSize {
            size: window,
            min: 2,
            max: max_tfd_queue_size,
        })?;
        check_buffers(format, &tfds, &cmds, window, max_tfd_queue_size, CMD_SLOT)?;
        Ok(Self {
            tfds,
            cmds,
            ptr,
            queue,
            format,
        })
    }

    /// The TFD ring's bus address (`hcmd_cfg.cmd_queue_addr`,
    /// `mtr_base_addr`, `FH_MEM_CBBC_QUEUE`).
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.tfds.bus_addr()
    }
    /// The TFD format.
    #[must_use]
    pub const fn format(&self) -> TfdFormat {
        self.format
    }
    /// The ring size.
    #[must_use]
    pub const fn window(&self) -> u32 {
        self.ptr.window()
    }
    /// The hardware queue number.
    #[must_use]
    pub const fn queue(&self) -> u8 {
        self.queue
    }
    /// The pointers.
    #[must_use]
    pub const fn pointers(&self) -> TfdPointers {
        self.ptr
    }
    /// Commands submitted and not answered.
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ptr.used()
    }

    /// Empty, pointers at 0, TFDs zeroed and published
    /// (`iwl_txq_gen2_init()` / `iwl_pcie_tx_init()` → `iwl_txq_init()`).
    pub fn reset(&mut self) {
        self.ptr.reset(0);
        let len = self.format.ring_bytes(self.ptr.window(), self.ptr.max());
        self.tfds.zero(0, len);
        self.tfds.sync_for_device(0, len);
    }

    /// The header length a command of group `group` gets.
    const fn header_len(&self, group: u8) -> usize {
        match self.format {
            TfdFormat::Gen1 if group == group::LEGACY => CMD_HEADER_LEN,
            _ => CMD_HEADER_WIDE_LEN,
        }
    }

    /// The largest payload a command of group `group` may copy.
    #[must_use]
    pub const fn max_payload(&self, group: u8) -> usize {
        TFD_MAX_PAYLOAD_SIZE - self.header_len(group)
    }

    /// `iwl_pcie_gen2_enqueue_hcmd()` / `iwl_pcie_enqueue_hcmd()`: copy the
    /// header and `payload` into the next slot, build its TFD (plus one TB
    /// per `extra` segment, the caller's no-copy data), and ring
    /// `HBUS_TARG_WRPTR`. Returns the sequence number the response will
    /// carry. Never waits.
    ///
    /// `extra` needs the header and payload to fill the first TB's
    /// [`IWL_FIRST_TB_SIZE`] copied bytes.
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        id: CmdId,
        payload: &[u8],
        extra: &[Segment],
    ) -> Result<Seq, Error> {
        let hdr_len = self.header_len(id.group);
        let max = TFD_MAX_PAYLOAD_SIZE - hdr_len;
        if payload.len() > max {
            return Err(Invalid::CommandTooLarge {
                len: payload.len(),
                max,
            }
            .into());
        }
        let copy_size = hdr_len + payload.len();
        if extra.len() > self.format.max_tbs() - 2
            || (!extra.is_empty() && copy_size < IWL_FIRST_TB_SIZE)
        {
            return Err(Invalid::TooManyTbs.into());
        }
        let mut cmd_size = copy_size;
        for s in extra {
            if !self.format.tb_ok(s.addr.0, s.len) {
                return Err(dma_refusal(self.format, s.addr.0, s.len as usize).into());
            }
            cmd_size += s.len as usize;
        }
        if self.ptr.space() < 1 {
            return Err(Fault::CmdQueueFull.into());
        }
        let write = self.ptr.write();
        let slot = self.ptr.index(write) as usize;
        let seq = Seq::new(self.queue, write);
        let base = slot * CMD_SLOT;

        // The command itself (`out_cmd`): header, then the copied payload.
        let mut hdr = [0u8; CMD_HEADER_WIDE_LEN];
        if hdr_len == CMD_HEADER_LEN {
            hdr[..CMD_HEADER_LEN].copy_from_slice(&narrow_header(id.opcode, id.group, seq));
        } else {
            hdr = wide_header(id, seq, (cmd_size - CMD_HEADER_WIDE_LEN) as u16);
        }
        let hdr = &hdr[..hdr_len];
        self.cmds.write_bytes(base + CMD_OFFSET, hdr);
        self.cmds.write_bytes(base + CMD_OFFSET + hdr_len, payload);
        self.cmds.sync_for_device(base + CMD_OFFSET, copy_size);
        debug_assert!(copy_size <= TFD_MAX_PAYLOAD_SIZE);

        // TB0: a copy of the first bytes (the FH writes this TB back).
        let tb0 = copy_size.min(IWL_FIRST_TB_SIZE);
        let mut first = [0u8; IWL_FIRST_TB_SIZE];
        let from_hdr = tb0.min(hdr_len);
        first[..from_hdr].copy_from_slice(&hdr[..from_hdr]);
        first[from_hdr..tb0].copy_from_slice(&payload[..tb0 - from_hdr]);
        self.cmds.write_bytes(base, &first[..tb0]);
        self.cmds.sync_for_device(base, tb0);

        let mut tfd = TfdImage::new(self.format);
        let cmd_bus = self.cmds.bus_addr().0;
        // Capacity and reach are checked above; these pushes cannot fail.
        let _ = tfd.push_tb(cmd_bus + base as u64, tb0 as u16);
        if copy_size > tb0 {
            let _ = tfd.push_tb(
                cmd_bus + (base + CMD_OFFSET + tb0) as u64,
                (copy_size - tb0) as u16,
            );
        }
        for s in extra {
            let _ = tfd.push_tb(s.addr.0, s.len as u16);
        }
        let off = self.format.ring_index(write, self.ptr.window()) as usize * self.format.size();
        self.tfds.write_bytes(off, tfd.as_bytes());
        self.tfds.sync_for_device(off, self.format.size());

        let _ = self.ptr.push();
        b.fence(Fence::DmaWrite);
        regs.write(
            HBUS_TARG_WRPTR,
            self.format
                .doorbell(u16::from(self.queue), self.ptr.write()),
        );
        Ok(seq)
    }

    /// `iwl_pcie_hcmd_complete()` + `iwl_pcie_cmdq_reclaim()`: the response
    /// to `seq` arrived; release its slot and every one before it. Returns
    /// how many slots were released (more than one means the firmware
    /// skipped a command: Linux forces an NMI), or `None` if `seq` names no
    /// command in flight.
    pub fn complete(&mut self, seq: Seq) -> Option<u32> {
        if seq.queue() != self.queue {
            return None;
        }
        let idx = self.ptr.index(u32::from(seq.index()));
        self.ptr.release_through(idx)
    }

    /// Put the pointers back as [`pointers`](Self::pointers) reported them.
    pub fn restore(&mut self, read: u32, write: u32) -> bool {
        self.ptr.restore(read, write)
    }

    /// The TFD ring buffer.
    pub fn tfds(&self) -> &D {
        &self.tfds
    }
    /// The command buffers.
    pub fn cmds(&self) -> &D {
        &self.cmds
    }
    /// Give the TFD ring and command buffers back.
    pub fn into_buffers(self) -> (D, D) {
        (self.tfds, self.cmds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::tfd::Tfd;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;

    fn q(window: u32) -> CmdQueue<HostDma<std::vec::Vec<u8>>> {
        CmdQueue::new(
            TfdFormat::Tfh,
            HostDma::new(vec![0; window as usize * 256], BusAddr(0x10_0000)),
            HostDma::new(vec![0; window as usize * CMD_SLOT], BusAddr(0x20_0000)),
            window,
            256,
            0,
        )
        .unwrap()
    }

    #[test]
    fn submit_builds_two_tbs_and_rings() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut cq = q(32);
        let payload: std::vec::Vec<u8> = (0..40u8).collect();
        let seq = cq
            .submit(&hal, &mmio, CmdId::legacy(3), &payload, &[])
            .unwrap();
        assert_eq!(seq, Seq::new(0, 0));
        assert_eq!(mmio.word(0x460), 1);
        let t = Tfd(cq.tfds().bytes()[..256].try_into().unwrap());
        assert_eq!(t.num_tbs(), 2);
        assert_eq!(t.tb(0), (0x20_0000, 20));
        assert_eq!(t.tb(1), (0x20_0000 + 64 + 20, 28));
        let c = &cq.cmds().bytes()[64..64 + 48];
        assert_eq!(&c[..8], &[3, 0, 0, 0, 40, 0, 0, 0]);
        assert_eq!(&c[8..], &payload[..]);
        assert_eq!(&cq.cmds().bytes()[..20], &c[..20]);
        assert_eq!(cq.complete(seq), Some(1));
        assert_eq!(cq.in_flight(), 0);
        assert_eq!(cq.complete(seq), None);
    }

    #[test]
    fn short_and_large_commands() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut cq = q(32);
        cq.submit(&hal, &mmio, CmdId::legacy(3), &[1, 2], &[])
            .unwrap();
        let t = Tfd(cq.tfds().bytes()[..256].try_into().unwrap());
        assert_eq!((t.num_tbs(), t.tb(0).1), (1, 10));
        assert!(matches!(
            cq.submit(&hal, &mmio, CmdId::legacy(3), &[0; 317], &[]),
            Err(Error::Invalid(Invalid::CommandTooLarge { .. }))
        ));
        assert!(matches!(
            cq.submit(
                &hal,
                &mmio,
                CmdId::legacy(3),
                &[0; 4],
                &[Segment::new(BusAddr(0x9000), 8)]
            ),
            Err(Error::Invalid(Invalid::TooManyTbs))
        ));
        let seq = cq
            .submit(
                &hal,
                &mmio,
                CmdId::legacy(3),
                &[0; 16],
                &[Segment::new(BusAddr(0x9000), 100)],
            )
            .unwrap();
        let t = Tfd(cq.tfds().bytes()[256..512].try_into().unwrap());
        assert_eq!(t.num_tbs(), 3);
        assert_eq!(t.tb(2), (0x9000, 100));
        let c = &cq.cmds().bytes()[CMD_SLOT + 64..CMD_SLOT + 72];
        assert_eq!(u16::from_le_bytes([c[4], c[5]]), 116);
        // The response to the second also releases the first.
        assert_eq!(cq.complete(seq), Some(2));
    }

    /// The gen1 queue: 128-byte TFDs at the full pointer, a narrow header
    /// for group 0, a wide one otherwise, `ptr | queue << 8`.
    #[test]
    fn gen1_commands() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut cq = CmdQueue::new(
            TfdFormat::Gen1,
            HostDma::new(vec![0; 256 * 128], BusAddr(0x10_0000)),
            HostDma::new(vec![0; 32 * CMD_SLOT], BusAddr(0x20_0000)),
            32,
            256,
            0,
        )
        .unwrap();
        cq.reset();
        assert!(cq.restore(40, 40));
        let payload: std::vec::Vec<u8> = (0..30u8).collect();
        let seq = cq
            .submit(&hal, &mmio, CmdId::legacy(3), &payload, &[])
            .unwrap();
        assert_eq!(seq, Seq::new(0, 40));
        assert_eq!(mmio.word(0x460), 41);
        let mut t = TfdImage::new(TfdFormat::Gen1);
        t.bytes[..128].copy_from_slice(&cq.tfds().bytes()[40 * 128..41 * 128]);
        assert_eq!(t.num_tbs(), 2);
        // slot 40 % 32 = 8
        assert_eq!(t.tb(0), (0x20_0000 + 8 * 512, 20));
        assert_eq!(t.tb(1), (0x20_0000 + 8 * 512 + 64 + 20, 14));
        let c = &cq.cmds().bytes()[8 * 512 + 64..8 * 512 + 68];
        assert_eq!(c, &[3, 0, 40, 0]);
        let seq = cq
            .submit(&hal, &mmio, CmdId::wide(1, 0x4f), &payload, &[])
            .unwrap();
        let c = &cq.cmds().bytes()[9 * 512 + 64..9 * 512 + 72];
        assert_eq!(c, &[0x4f, 1, 41, 0, 30, 0, 0, 0]);
        assert_eq!(cq.complete(seq), Some(2));
        // 36-bit reach.
        assert!(matches!(
            cq.submit(
                &hal,
                &mmio,
                CmdId::legacy(3),
                &[0; 20],
                &[Segment::new(BusAddr(1 << 36), 8)]
            ),
            Err(Error::Invalid(Invalid::AddressBits { .. }))
        ));
        assert_eq!(cq.max_payload(0), 320);
        assert_eq!(cq.max_payload(1), 316);
    }

    #[test]
    fn full_queue_is_a_fault() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<0x200>::new();
        let mut cq = q(4);
        for _ in 0..4 {
            cq.submit(&hal, &mmio, CmdId::legacy(3), &[0; 4], &[])
                .unwrap();
        }
        assert_eq!(
            cq.submit(&hal, &mmio, CmdId::legacy(3), &[0; 4], &[]),
            Err(Error::Device(Fault::CmdQueueFull))
        );
    }
}
