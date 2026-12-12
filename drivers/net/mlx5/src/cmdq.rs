//! The command queue: a page of 64-byte entries the firmware reads after
//! a doorbell, plus a caller-provided arena of mailbox blocks that carry
//! whatever of a command does not fit the entry's 16 inline bytes (Linux
//! `cmd.c`: `cmd_work_handler()`, `mlx5_copy_to_msg()`,
//! `mlx5_copy_from_msg()`, `mlx5_alloc_cmd_msg()`, `poll_timeout()`,
//! `mlx5_cmd_comp_handler()`).
//!
//! Two slots are used, as in Linux: entry 0 for ordinary commands and
//! the last entry (`max_reg_cmds`) for MANAGE_PAGES, so the firmware can
//! be given pages while an ordinary command waits for them. The mailbox
//! arena is split evenly between the two; within a slot a command's
//! input blocks come first and its output blocks follow.
//!
//! Everything here is synchronous: [`CmdQueue::prepare`] lays out a
//! message and hands back a [`Msg`] to encode it into,
//! [`CmdQueue::ring`] publishes it (signature, ownership, sync, fence,
//! doorbell), [`CmdQueue::poll`] reports the delivery status once the
//! firmware gives the entry back, and [`CmdQueue::outbox`] reads the
//! output. The controller's `exec` is the `async` wrapper.

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};

use crate::error::{Invalid, Unsupported};
use crate::regs::{ADAPTER_PAGE_SIZE, Be, CMD_DBELL, MAX_COMMANDS};
use crate::wire::cmd::{
    BLOCK_DATA, Delivery, INLINE, Loc, OWNER_HW, TYPE_PCIE_CMD_IF_TRANSPORT, block, blocks_for,
    entry, locate, signature,
};
use crate::wire::commands::write_header;
use crate::wire::prm::Prm;

/// Which command entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    /// Entry 0: ordinary commands.
    Regular,
    /// The last entry: MANAGE_PAGES (Linux `ent->page_queue`).
    Pages,
}

impl Slot {
    const fn arena(self) -> usize {
        match self {
            Self::Regular => 0,
            Self::Pages => 1,
        }
    }
}

/// A command handed to the firmware and not yet seen back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inflight {
    /// Its opcode.
    pub opcode: u16,
    /// Input bytes.
    pub in_len: u32,
    /// Output bytes.
    pub out_len: u32,
    /// Input mailbox blocks (the output's follow them).
    in_blocks: u32,
    /// Has [`CmdQueue::ring`] handed it over?
    rung: bool,
}

/// Bytes of mailbox arena that give each slot `blocks` blocks.
#[must_use]
pub const fn mailbox_bytes(blocks_per_slot: usize) -> usize {
    2 * blocks_per_slot * block::STRIDE
}

/// Mailbox blocks a slot needs for the largest command this driver
/// issues: QUERY_HCA_CAP's 4 KiB output followed by SET_HCA_CAP's 4 KiB
/// input in the same blocks (8), and room for both directions of a page
/// command (8 more).
pub const MIN_BLOCKS_PER_SLOT: usize = 16;

/// The command queue and its mailboxes.
#[derive(Debug)]
pub struct CmdQueue<D> {
    page: D,
    mbox: D,
    log_size: u8,
    log_stride: u8,
    slot_blocks: usize,
    token: u8,
    inline_in: [[u8; INLINE]; 2],
    slots: [Option<Inflight>; 2],
}

impl<D: DmaBuffer> CmdQueue<D> {
    /// A queue over `page` (one 4 KiB-aligned page) with mailboxes in
    /// `mbox` (1 KiB aligned, [`mailbox_bytes`]). Zeroes the page. Its
    /// geometry is the firmware's, set by [`configure`](Self::configure).
    pub fn new(mut page: D, mbox: D) -> Result<Self, Invalid> {
        check(&page, ADAPTER_PAGE_SIZE, ADAPTER_PAGE_SIZE as u64)?;
        check(&mbox, mailbox_bytes(1), block::STRIDE as u64)?;
        let slot_blocks = mbox.len() / block::STRIDE / 2;
        page.zero(0, ADAPTER_PAGE_SIZE);
        page.sync_for_device(0, ADAPTER_PAGE_SIZE);
        Ok(Self {
            page,
            mbox,
            log_size: 0,
            log_stride: 0,
            slot_blocks,
            token: 0,
            inline_in: [[0; INLINE]; 2],
            slots: [None; 2],
        })
    }

    /// Take the geometry the firmware reported in `cmdq_addr_l_sz`.
    ///
    /// Linux `mlx5_cmd_enable()` refuses more than [`MAX_COMMANDS`]
    /// entries or a queue larger than a page; a queue of one entry leaves
    /// no ordinary slot beside the page slot (Linux's semaphore would be
    /// zero) and is refused too.
    pub fn configure(&mut self, log_size: u8, log_stride: u8) -> Result<(), Unsupported> {
        if log_size == 0
            || (1u32 << log_size) > MAX_COMMANDS
            || u32::from(log_size) + u32::from(log_stride) > crate::regs::ADAPTER_PAGE_SHIFT
            || (1usize << log_stride) < entry::SIZE
        {
            return Err(Unsupported::CmdQueue {
                log_size,
                log_stride,
            });
        }
        self.log_size = log_size;
        self.log_stride = log_stride;
        Ok(())
    }

    /// Has [`configure`](Self::configure) accepted a geometry?
    #[must_use]
    pub const fn is_configured(&self) -> bool {
        self.log_size != 0
    }

    /// Forget every outstanding command and zero the queue page (after
    /// the device was reset: Linux `mlx5_cmd_flush()` then a fresh
    /// `mlx5_cmd_enable()`).
    pub fn reset(&mut self) {
        self.slots = [None; 2];
        self.log_size = 0;
        self.log_stride = 0;
        self.page.zero(0, ADAPTER_PAGE_SIZE);
        self.page.sync_for_device(0, ADAPTER_PAGE_SIZE);
    }

    /// Give back the queue page and the mailbox arena.
    pub fn into_buffers(self) -> (D, D) {
        (self.page, self.mbox)
    }

    /// Bus address of the queue page (what `cmdq_addr_h`/`_l` hold).
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.page.bus_addr()
    }

    /// Mailbox blocks each slot has.
    #[must_use]
    pub const fn blocks_per_slot(&self) -> usize {
        self.slot_blocks
    }

    /// The entry index of `slot`.
    #[must_use]
    pub const fn index(&self, slot: Slot) -> u32 {
        match slot {
            Slot::Regular => 0,
            Slot::Pages => (1 << self.log_size) - 1,
        }
    }

    /// The command outstanding in `slot`, if any.
    #[must_use]
    pub const fn inflight(&self, slot: Slot) -> Option<Inflight> {
        self.slots[slot.arena()]
    }

    /// Is a command outstanding in `slot`?
    #[must_use]
    pub const fn is_busy(&self, slot: Slot) -> bool {
        self.slots[slot.arena()].is_some()
    }

    /// The most bytes of `pas[]` a page command in `slot` can carry in one
    /// direction, given its other direction needs only the header.
    #[must_use]
    pub const fn page_capacity(&self) -> u32 {
        // 16 inline bytes, of which the header takes all: pas[] is in blocks.
        ((self.slot_blocks * BLOCK_DATA) / 8) as u32
    }

    fn entry_off(&self, slot: Slot) -> usize {
        (self.index(slot) as usize) << self.log_stride
    }

    fn block_off(&self, slot: Slot, k: usize) -> usize {
        (slot.arena() * self.slot_blocks + k) * block::STRIDE
    }

    /// Lay out a command of `in_len`/`out_len` bytes in `slot` and return
    /// the input to encode it into, with the common header written. The
    /// input is zeroed unless `keep_input` (SET_HCA_CAP sends back the
    /// capability the previous QUERY_HCA_CAP left in the same blocks).
    pub fn prepare(
        &mut self,
        slot: Slot,
        opcode: u16,
        op_mod: u16,
        in_len: usize,
        out_len: usize,
        keep_input: bool,
    ) -> Result<Msg<'_, D>, Invalid> {
        if !self.is_configured() {
            return Err(Invalid::NotCreated);
        }
        if self.is_busy(slot) {
            return Err(Invalid::SlotBusy);
        }
        let nin = blocks_for(in_len);
        let nout = blocks_for(out_len);
        if nin + nout > self.slot_blocks {
            return Err(Invalid::MailboxTooSmall {
                need: nin + nout,
                have: self.slot_blocks,
            });
        }
        let a = slot.arena();
        self.inline_in[a] = [0; INLINE];
        if !keep_input {
            for k in 0..nin {
                let off = self.block_off(slot, k);
                self.mbox.zero(off + block::DATA, BLOCK_DATA);
            }
        }
        self.slots[a] = Some(Inflight {
            opcode,
            in_len: in_len as u32,
            out_len: out_len as u32,
            in_blocks: nin as u32,
            rung: false,
        });
        let block0 = self.block_off(slot, 0);
        let mut m = Msg {
            inline: &mut self.inline_in[a],
            mbox: &mut self.mbox,
            block0,
            len: in_len,
        };
        write_header(&mut m, opcode, op_mod);
        Ok(m)
    }

    /// The input of the command prepared in `slot`, again (to finish
    /// encoding it, as the page commands do with `pas[]`).
    pub fn input(&mut self, slot: Slot) -> Option<Msg<'_, D>> {
        let f = self.slots[slot.arena()].filter(|f| !f.rung)?;
        let block0 = self.block_off(slot, 0);
        Some(Msg {
            inline: &mut self.inline_in[slot.arena()],
            mbox: &mut self.mbox,
            block0,
            len: f.in_len as usize,
        })
    }

    /// Hand the command prepared in `slot` to the firmware: write the
    /// mailbox chain headers and the entry (type, lengths, pointers,
    /// token, ownership, signature), make them visible
    /// (`sync_for_device`, [`Fence::DmaWrite`]: Linux's `wmb()` "ring
    /// doorbell after the descriptor is valid"), and ring `cmd_dbell`.
    pub fn ring<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M, slot: Slot) {
        let arena = slot.arena();
        let Some(fl) = self.slots[arena].as_mut().filter(|f| !f.rung) else {
            return;
        };
        fl.rung = true;
        let f = *fl;
        self.token = self.token.wrapping_add(1);
        if self.token == 0 {
            self.token = 1; // alloc_token(): never zero
        }
        let token = self.token;
        let nin = f.in_blocks as usize;
        let nout = blocks_for(f.out_len as usize);
        let base = self.mbox.bus_addr();
        let addr = |off: usize| base.0 + off as u64;
        for (first, n) in [(0, nin), (nin, nout)] {
            for k in 0..n {
                let off = self.block_off(slot, first + k);
                let next = if k + 1 < n {
                    addr(self.block_off(slot, first + k + 1))
                } else {
                    0
                };
                let mut hdr = [0u8; block::SIZE - block::NEXT];
                hdr[..8].copy_from_slice(&next.to_be_bytes());
                hdr[8..12].copy_from_slice(&(k as u32).to_be_bytes());
                hdr[block::TOKEN - block::NEXT] = token;
                self.mbox.write_bytes(off + block::NEXT, &hdr);
            }
        }
        let mut ent = [0u8; entry::SIZE];
        ent[entry::TYPE] = TYPE_PCIE_CMD_IF_TRANSPORT;
        ent[entry::INLEN..entry::INLEN + 4].copy_from_slice(&f.in_len.to_be_bytes());
        if nin > 0 {
            let ptr = addr(self.block_off(slot, 0));
            ent[entry::IN_PTR..entry::IN_PTR + 8].copy_from_slice(&ptr.to_be_bytes());
        }
        ent[entry::IN..entry::IN + INLINE].copy_from_slice(&self.inline_in[arena]);
        if nout > 0 {
            let ptr = addr(self.block_off(slot, nin));
            ent[entry::OUT_PTR..entry::OUT_PTR + 8].copy_from_slice(&ptr.to_be_bytes());
        }
        ent[entry::OUTLEN..entry::OUTLEN + 4].copy_from_slice(&f.out_len.to_be_bytes());
        ent[entry::TOKEN] = token;
        ent[entry::STATUS_OWN] = OWNER_HW;
        ent[entry::SIG] = signature(&ent);
        let eo = self.entry_off(slot);
        self.page.write_bytes(eo, &ent);
        self.page.sync_for_device(eo, entry::SIZE);
        let used = nin + nout;
        if used > 0 {
            self.mbox
                .sync_for_device(self.block_off(slot, 0), used * block::STRIDE);
        }
        b.fence(Fence::DmaWrite);
        regs.write(CMD_DBELL, Be(1u32 << self.index(slot)));
    }

    /// Has the firmware given the entry of `slot` back? `None` while it
    /// owns it (or nothing is outstanding); otherwise the delivery status,
    /// after the [`Fence::DmaRead`] that orders reading the rest of the
    /// entry and the output after the ownership bit (Linux `rmb()` "make
    /// sure we read the descriptor after ownership is SW"). The slot is
    /// free again and [`outbox`](Self::outbox) reads the output.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, slot: Slot) -> Option<(Inflight, Delivery)> {
        let a = slot.arena();
        let f = self.slots[a].filter(|f| f.rung)?;
        let eo = self.entry_off(slot);
        self.page.sync_for_cpu(eo + entry::STATUS_OWN, 1);
        let own = self.page.read_u8(eo + entry::STATUS_OWN);
        if own & OWNER_HW != 0 {
            return None;
        }
        b.fence(Fence::DmaRead);
        self.page.sync_for_cpu(eo, entry::SIZE);
        let nout = blocks_for(f.out_len as usize);
        if nout > 0 {
            self.mbox.sync_for_cpu(
                self.block_off(slot, f.in_blocks as usize),
                nout * block::STRIDE,
            );
        }
        self.slots[a] = None;
        Some((f, Delivery::from_status_own(own)))
    }

    /// Forget the command outstanding in `slot` (after a timeout: Linux
    /// "will cause a leak of a command resource"; the firmware may still
    /// complete it).
    pub fn abandon(&mut self, slot: Slot) {
        self.slots[slot.arena()] = None;
    }

    /// The input of the last command completed in `slot`, read back
    /// (after `sync_for_cpu`) where it was written: the page commands
    /// return the addresses of a give the firmware refused.
    #[must_use]
    pub fn inbox(&self, slot: Slot, f: &Inflight) -> MsgRef<'_, D> {
        let eo = self.entry_off(slot);
        self.page.sync_for_cpu(eo + entry::IN, INLINE);
        let n = f.in_blocks as usize;
        if n > 0 {
            self.mbox
                .sync_for_cpu(self.block_off(slot, 0), n * block::STRIDE);
        }
        MsgRef {
            page: &self.page,
            mbox: &self.mbox,
            inline: eo + entry::IN,
            block0: self.block_off(slot, 0),
            len: f.in_len as usize,
        }
    }

    /// The output of the last command completed in `slot`, `out_len`
    /// bytes (its blocks start after `in_blocks` input blocks).
    #[must_use]
    pub fn outbox(&self, slot: Slot, f: &Inflight) -> MsgRef<'_, D> {
        MsgRef {
            page: &self.page,
            mbox: &self.mbox,
            inline: self.entry_off(slot) + entry::OUT,
            block0: self.block_off(slot, f.in_blocks as usize),
            len: f.out_len as usize,
        }
    }
}

fn check<D: DmaBuffer>(buf: &D, len: usize, align: u64) -> Result<(), Invalid> {
    if buf.len() < len {
        return Err(Invalid::BufferTooSmall {
            need: len,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::BufferMisaligned { align });
    }
    Ok(())
}

/// A command input being encoded: 16 bytes for the entry, the rest in
/// mailbox blocks (`mlx5_copy_to_msg()`), addressed as one PRM structure.
pub struct Msg<'a, D> {
    inline: &'a mut [u8; INLINE],
    mbox: &'a mut D,
    block0: usize,
    len: usize,
}

impl<D: DmaBuffer> Prm for Msg<'_, D> {
    fn prm_len(&self) -> usize {
        self.len
    }
    fn dword(&self, i: usize) -> u32 {
        let off = 4 * i;
        if off + 4 > self.len {
            return 0;
        }
        let mut b = [0u8; 4];
        match locate(off) {
            Loc::Inline(o) => b.copy_from_slice(&self.inline[o..o + 4]),
            Loc::Block { index, within } => self
                .mbox
                .read_bytes(self.block0 + index * block::STRIDE + within, &mut b),
        }
        u32::from_be_bytes(b)
    }
    fn set_dword(&mut self, i: usize, v: u32) {
        let off = 4 * i;
        if off + 4 > self.len {
            return;
        }
        let b = v.to_be_bytes();
        match locate(off) {
            Loc::Inline(o) => self.inline[o..o + 4].copy_from_slice(&b),
            Loc::Block { index, within } => self
                .mbox
                .write_bytes(self.block0 + index * block::STRIDE + within, &b),
        }
    }
}

/// A command output, read where the firmware wrote it
/// (`mlx5_copy_from_msg()`).
pub struct MsgRef<'a, D> {
    page: &'a D,
    mbox: &'a D,
    inline: usize,
    block0: usize,
    len: usize,
}

impl<D: DmaBuffer> Prm for MsgRef<'_, D> {
    fn prm_len(&self) -> usize {
        self.len
    }
    fn dword(&self, i: usize) -> u32 {
        let off = 4 * i;
        if off + 4 > self.len {
            return 0;
        }
        let mut b = [0u8; 4];
        match locate(off) {
            Loc::Inline(o) => self.page.read_bytes(self.inline + o, &mut b),
            Loc::Block { index, within } => self
                .mbox
                .read_bytes(self.block0 + index * block::STRIDE + within, &mut b),
        }
        u32::from_be_bytes(b)
    }
    fn set_dword(&mut self, _: usize, _: u32) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmd::{CmdStatus, OWNER_HW};
    use crate::wire::commands::{CapMode, Command, QueryGeneralCaps, read_status};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type D = HostDma<Vec<u8>>;

    fn queue() -> CmdQueue<D> {
        let page = HostDma::new(vec![0xaa; 4096], BusAddr(0x10_0000));
        let mbox = HostDma::new(vec![0; mailbox_bytes(16)], BusAddr(0x20_0000));
        let mut q = CmdQueue::new(page, mbox).unwrap();
        q.configure(5, 6).unwrap();
        q
    }

    #[test]
    fn geometry_is_checked_like_mlx5_cmd_enable() {
        let page = || HostDma::new(vec![0; 4096], BusAddr(0x1000));
        let mbox = || HostDma::new(vec![0; mailbox_bytes(1)], BusAddr(0x4000));
        let mut q = CmdQueue::new(page(), mbox()).unwrap();
        assert!(q.configure(6, 6).is_err()); // 64 entries
        assert!(q.configure(5, 8).is_err()); // > a page
        assert!(q.configure(0, 6).is_err()); // one entry
        assert!(q.prepare(Slot::Regular, 1, 0, 16, 16, false).is_err());
        assert!(q.configure(1, 6).is_ok());
        let odd = HostDma::new(vec![0; 4096], BusAddr(0x1800));
        assert!(CmdQueue::new(odd, mbox()).is_err());
    }

    #[test]
    fn an_entry_chains_its_mailboxes() {
        let mut q = queue();
        let hal = NopHal::new();
        let regs = ArrayMmio::<16>::new();
        let c = QueryGeneralCaps(CapMode::Cur);
        q.prepare(
            Slot::Regular,
            QueryGeneralCaps::OPCODE,
            c.op_mod(),
            16,
            c.out_len(),
            false,
        )
        .unwrap();
        q.ring(&hal, &regs, Slot::Regular);
        assert_eq!(regs.read32(0x18), 1u32.swap_bytes());
        let (page, mbox) = (&q.page, &q.mbox);
        let e = &page.bytes()[..64];
        assert_eq!(e[0], 7);
        assert_eq!(&e[0x10..0x12], &[0x01, 0x00]);
        assert_eq!(e[0x3f], OWNER_HW);
        assert_eq!(crate::wire::prm::xor8(e), 0xff);
        assert_eq!(&e[0x08..0x10], &[0; 8]); // no input blocks
        assert_eq!(&e[0x30..0x38], &0x20_0000u64.to_be_bytes());
        // eight output blocks, chained, numbered from zero
        for k in 0..8usize {
            let b = &mbox.bytes()[k * 1024..];
            let next = u64::from_be_bytes(b[0x230..0x238].try_into().unwrap());
            let want = if k < 7 {
                0x20_0000 + (k as u64 + 1) * 1024
            } else {
                0
            };
            assert_eq!(next, want);
            assert_eq!(&b[0x238..0x23c], &(k as u32).to_be_bytes());
            assert_eq!(b[0x23d], e[0x3c]);
        }
        assert!(q.poll(&hal, Slot::Regular).is_none());
    }

    #[test]
    fn the_page_slot_is_the_last_entry_and_has_its_own_blocks() {
        let mut q = queue();
        let hal = NopHal::new();
        let regs = ArrayMmio::<16>::new();
        q.prepare(Slot::Pages, 0x108, 1, 16 + 8, 16, false).unwrap();
        q.ring(&hal, &regs, Slot::Pages);
        assert_eq!(regs.read32(0x18), (1u32 << 31).swap_bytes());
        let e = &q.page.bytes()[31 * 64..32 * 64];
        assert_eq!(&e[0x08..0x10], &(0x20_0000u64 + 16 * 1024).to_be_bytes());
        assert!(q.prepare(Slot::Pages, 0x108, 1, 16, 16, false).is_err());
    }

    #[test]
    fn completion_returns_status_and_output() {
        let mut q = queue();
        let hal = NopHal::new();
        let regs = ArrayMmio::<16>::new();
        q.prepare(Slot::Regular, 0x10a, 0, 16, 0x70, false).unwrap();
        q.ring(&hal, &regs, Slot::Regular);
        // the firmware: status 0x3 in out[], 0x55 in the first output block, owner back
        q.page.bytes_mut()[0x20] = 0x3;
        q.mbox.bytes_mut()[0x10] = 0x55;
        q.page.bytes_mut()[0x3f] = 0;
        let (f, d) = q.poll(&hal, Slot::Regular).unwrap();
        assert!(d.is_ok());
        let out = q.outbox(Slot::Regular, &f);
        assert_eq!(CmdStatus(read_status(&out).0), CmdStatus::BAD_PARAM_ERR);
        assert_eq!(out.dword((16 + 16) / 4) >> 24, 0x55);
        assert!(!q.is_busy(Slot::Regular));
    }

    #[test]
    fn oversized_commands_are_refused() {
        let page = HostDma::new(vec![0; 4096], BusAddr(0x1000));
        let mbox = HostDma::new(vec![0; mailbox_bytes(2)], BusAddr(0x4000));
        let mut q = CmdQueue::new(page, mbox).unwrap();
        q.configure(5, 6).unwrap();
        assert_eq!(
            q.prepare(Slot::Regular, 0x100, 0, 16, 0x1010, false).err(),
            Some(Invalid::MailboxTooSmall { need: 8, have: 2 })
        );
    }
}
