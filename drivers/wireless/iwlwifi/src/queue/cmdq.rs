//! The host command queue (`tx-gen2.c` `iwl_pcie_gen2_enqueue_hcmd()`,
//! `tx.c` `iwl_pcie_hcmd_complete()`, `iwl_pcie_cmdq_reclaim()`).
//!
//! Two buffers: the TFD ring (`window` × 256 bytes) and the command
//! buffers (`window` × [`CMD_SLOT`] bytes). Slot *i*'s buffer holds a copy
//! of the command's first [`IWL_FIRST_TB_SIZE`] bytes at offset 0 (the
//! bidirectional first TB, `txq->first_tb_bufs[i]`, 64-byte aligned) and
//! the whole command (wide header + payload, `struct iwl_device_cmd`) at
//! [`CMD_OFFSET`]. A TFD points at both: TB0 at the copy, TB1 at the rest
//! of the command, then any caller-mapped segments (`IWL_HCMD_DFL_NOCOPY`).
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
    CMD_HEADER_WIDE_LEN, CmdId, IWL_FIRST_TB_SIZE, IWL_MAX_CMD_PAYLOAD_SIZE, Seq,
    TFD_MAX_PAYLOAD_SIZE, wide_header,
};
use crate::wire::tfd::{IWL_TFH_NUM_TBS, TFD_SHIFT, TFD_SIZE, Tfd, crosses_4g_boundary};

/// Bytes of command buffer per slot.
pub const CMD_SLOT: usize = 512;
/// Offset of the full command in a slot (after the 64-byte first-TB copy).
pub const CMD_OFFSET: usize = 64;
/// TFD rings must be 256-byte aligned (the TFD size).
pub const TFD_ALIGN: u64 = TFD_SIZE as u64;

/// The host command queue.
#[derive(Debug)]
pub struct CmdQueue<D> {
    tfds: D,
    cmds: D,
    ptr: TfdPointers,
    queue: u8,
}

/// Check a TFD ring and slot buffer pair for `window` entries.
pub(crate) fn check_buffers<D: DmaBuffer>(
    tfds: &D,
    cmds: &D,
    window: u32,
    slot: usize,
) -> Result<(), Invalid> {
    let need = (window as usize) << TFD_SHIFT;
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
    // that cross 4 GiB; here the caller's memory must not.
    for (b, len) in [(tfds.bus_addr(), tfds.len()), (cmds.bus_addr(), cmds.len())] {
        if crosses_4g_boundary(b.0, len as u32) {
            return Err(Invalid::Crosses4G {
                addr: b.0,
                len: len as u32,
            });
        }
    }
    Ok(())
}

impl<D: DmaBuffer> CmdQueue<D> {
    /// Bytes of TFD ring a queue of `window` entries needs.
    #[must_use]
    pub const fn tfd_bytes(window: u32) -> usize {
        (window as usize) << TFD_SHIFT
    }
    /// Bytes of command buffer a queue of `window` entries needs.
    #[must_use]
    pub const fn cmd_bytes(window: u32) -> usize {
        window as usize * CMD_SLOT
    }

    /// A command queue of `window` entries (the family's
    /// [`cmd_queue_size`](crate::family::MacCfg::cmd_queue_size)) over
    /// `tfds` and `cmds`, as hardware queue `queue` (`trans->conf.cmd_queue`),
    /// with pointers wrapping at `max_tfd_queue_size`. Touches no memory.
    pub fn new(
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
        check_buffers(&tfds, &cmds, window, CMD_SLOT)?;
        Ok(Self {
            tfds,
            cmds,
            ptr,
            queue,
        })
    }

    /// The TFD ring's bus address (`hcmd_cfg.cmd_queue_addr`,
    /// `mtr_base_addr`).
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.tfds.bus_addr()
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
    /// (`iwl_txq_gen2_init()` → `iwl_txq_init()`).
    pub fn reset(&mut self) {
        self.ptr.reset(0);
        let len = Self::tfd_bytes(self.ptr.window());
        self.tfds.zero(0, len);
        self.tfds.sync_for_device(0, len);
    }

    /// `iwl_pcie_gen2_enqueue_hcmd()`: copy the wide header and `payload`
    /// into the next slot, build its TFD (plus one TB per `extra` segment,
    /// the caller's no-copy data), and ring `HBUS_TARG_WRPTR`. Returns the
    /// sequence number the response will carry. Never waits.
    ///
    /// `extra` needs a payload of at least 12 bytes: the first TB must hold
    /// [`IWL_FIRST_TB_SIZE`] copied bytes.
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        regs: &M,
        id: CmdId,
        payload: &[u8],
        extra: &[Segment],
    ) -> Result<Seq, Error> {
        if payload.len() > IWL_MAX_CMD_PAYLOAD_SIZE {
            return Err(Invalid::CommandTooLarge {
                len: payload.len(),
                max: IWL_MAX_CMD_PAYLOAD_SIZE,
            }
            .into());
        }
        let copy_size = CMD_HEADER_WIDE_LEN + payload.len();
        if extra.len() > IWL_TFH_NUM_TBS - 2 || (!extra.is_empty() && copy_size < IWL_FIRST_TB_SIZE)
        {
            return Err(Invalid::TooManyTbs.into());
        }
        let mut cmd_size = copy_size;
        for s in extra {
            if crosses_4g_boundary(s.addr.0, s.len) {
                return Err(Invalid::Crosses4G {
                    addr: s.addr.0,
                    len: s.len,
                }
                .into());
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
        let hdr = wide_header(id, seq, (cmd_size - CMD_HEADER_WIDE_LEN) as u16);
        self.cmds.write_bytes(base + CMD_OFFSET, &hdr);
        self.cmds
            .write_bytes(base + CMD_OFFSET + CMD_HEADER_WIDE_LEN, payload);
        self.cmds.sync_for_device(base + CMD_OFFSET, copy_size);
        debug_assert!(copy_size <= TFD_MAX_PAYLOAD_SIZE);

        // TB0: a copy of the first bytes (the FH writes this TB back).
        let tb0 = copy_size.min(IWL_FIRST_TB_SIZE);
        let mut first = [0u8; IWL_FIRST_TB_SIZE];
        first[..CMD_HEADER_WIDE_LEN].copy_from_slice(&hdr);
        let from_payload = tb0 - CMD_HEADER_WIDE_LEN;
        first[CMD_HEADER_WIDE_LEN..tb0].copy_from_slice(&payload[..from_payload]);
        self.cmds.write_bytes(base, &first[..tb0]);
        self.cmds.sync_for_device(base, tb0);

        let mut tfd = Tfd::new();
        let cmd_bus = self.cmds.bus_addr().0;
        // Capacity is checked above; these pushes cannot fail.
        let _ = tfd.push_tb(cmd_bus + base as u64, tb0 as u16, IWL_TFH_NUM_TBS);
        if copy_size > tb0 {
            let _ = tfd.push_tb(
                cmd_bus + (base + CMD_OFFSET + tb0) as u64,
                (copy_size - tb0) as u16,
                IWL_TFH_NUM_TBS,
            );
        }
        for s in extra {
            let _ = tfd.push_tb(s.addr.0, s.len as u16, IWL_TFH_NUM_TBS);
        }
        let off = slot << TFD_SHIFT;
        self.tfds.write_bytes(off, &tfd.0);
        self.tfds.sync_for_device(off, TFD_SIZE);

        let _ = self.ptr.push();
        b.fence(Fence::DmaWrite);
        regs.write(
            HBUS_TARG_WRPTR,
            self.ptr.write() | (u32::from(self.queue) << 16),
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
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;

    fn q(window: u32) -> CmdQueue<HostDma<std::vec::Vec<u8>>> {
        CmdQueue::new(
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
