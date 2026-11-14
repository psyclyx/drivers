//! The codec command path: the CORB (host-produced ring of verbs), the RIRB
//! (controller-produced ring of responses), the bookkeeping that matches
//! responses to outstanding verbs per codec, the unsolicited response
//! queue, and the immediate command interface (HDA 1.0a §4.4; Linux
//! `snd_hdac_bus_send_cmd_corb`, `snd_hdac_bus_update_rirb`,
//! `snd_hdac_bus_queue_event`, `azx_single_send_cmd`).
//!
//! Everything here is synchronous and never waits; the bounded waits
//! (CORB read-pointer reset, response timeout, the immediate interface
//! handshake) are in [`crate::ctrl`].
//!
//! ## Why the CORB is not a `pure_hw::DescRing`
//!
//! `DescRing` publishes its tail with one 32-bit store of "next free slot".
//! `CORBWP` is a 16-bit register whose value is the index of the *last
//! written* entry, and it shares its dword with `CORBRP`, whose reset bit
//! a 32-bit store would clobber. So the CORB keeps its own write pointer
//! (one `u16`, exactly `bus->corb.wp` in Linux) and publishes it with a
//! 16-bit store after the `DmaWrite` fence; the full check reads `CORBRP`
//! as `snd_hdac_bus_send_cmd_corb` does.
//!
//! ## Memory
//!
//! Linux allocates one page for both rings: CORB at offset 0 (256 × 4
//! bytes), RIRB at offset 2048 (256 × 8 bytes). [`CommandIo::new`] takes
//! that one page ([`RB_BYTES`], 128-byte aligned because `CORBLBASE` and
//! `RIRBLBASE` have seven reserved low bits).

use pure_hw::{BusAddr, DmaBuffer, Fence, Hal, Mmio, Register};

use crate::error::Invalid;
use crate::regs::{self, Corbrp, Corbwp, Irs, MAX_CODEC_ADDRESS, Rirbwp};
use crate::wire::{RESPONSE_SIZE, Response, Verb};

/// Offset of the CORB in the ring page.
pub const CORB_OFFSET: usize = 0;
/// Bytes of CORB (`AZX_MAX_CORB_ENTRIES` × 4).
pub const CORB_BYTES: usize = regs::MAX_CORB_ENTRIES as usize * Verb::SIZE;
/// Offset of the RIRB in the ring page (`bus->rb.addr + 2048`).
pub const RIRB_OFFSET: usize = 2048;
/// Bytes of RIRB (`AZX_MAX_RIRB_ENTRIES` × 8).
pub const RIRB_BYTES: usize = regs::MAX_RIRB_ENTRIES as usize * RESPONSE_SIZE;
/// Bytes the ring page must have ("single page (at least 4096 bytes) must
/// suffice for both ringbuffers").
pub const RB_BYTES: usize = 4096;
/// Alignment of the ring page (base registers reserve bits 6..0).
pub const RB_ALIGN: u64 = 128;
/// Codec addresses a verb can carry (`HDA_MAX_CODEC_ADDRESS + 1`).
pub const CODEC_ADDRESSES: usize = MAX_CODEC_ADDRESS as usize + 1;
/// Unsolicited responses kept (`HDA_UNSOL_QUEUE_SIZE`).
pub const UNSOL_QUEUE_SIZE: usize = 64;

/// Why a verb could not be queued.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendError {
    /// The CORB is full: the controller has not fetched the previous 255
    /// entries (Linux `-EAGAIN`; the caller drains responses and retries).
    Full,
    /// `CORBWP` read as all ones (Linux: "something wrong, controller
    /// likely turned to D3", `-EIO`).
    Gone,
}

/// What one RIRB entry turned out to be, for diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RirbUpdate {
    /// Entries consumed.
    pub consumed: u32,
    /// Solicited responses matched to an outstanding verb.
    pub matched: u32,
    /// Unsolicited responses queued (or dropped when the queue was full).
    pub unsolicited: u32,
    /// Responses with no outstanding verb (Linux: "spurious response").
    pub spurious: u32,
}

/// A fixed-capacity FIFO of unsolicited responses (Linux `bus->unsol_queue`).
#[derive(Debug, Clone, Copy)]
pub struct UnsolQueue {
    items: [Response; UNSOL_QUEUE_SIZE],
    rp: u8,
    wp: u8,
    len: u8,
    dropped: u32,
}

impl UnsolQueue {
    const fn new() -> Self {
        Self {
            items: [Response {
                resp: 0,
                resp_ex: 0,
            }; UNSOL_QUEUE_SIZE],
            rp: 0,
            wp: 0,
            len: 0,
            dropped: 0,
        }
    }
    #[inline]
    fn push(&mut self, r: Response) {
        if self.len as usize == UNSOL_QUEUE_SIZE {
            self.dropped = self.dropped.wrapping_add(1);
            return;
        }
        self.items[self.wp as usize] = r;
        self.wp = (self.wp + 1) % UNSOL_QUEUE_SIZE as u8;
        self.len += 1;
    }
    /// Take the oldest queued response.
    #[inline]
    pub fn pop(&mut self) -> Option<Response> {
        if self.len == 0 {
            return None;
        }
        let r = self.items[self.rp as usize];
        self.rp = (self.rp + 1) % UNSOL_QUEUE_SIZE as u8;
        self.len -= 1;
        Some(r)
    }
    /// Queued responses.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }
    /// Is the queue empty?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Responses dropped because the queue was full.
    #[inline]
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }
    fn clear(&mut self) {
        self.rp = 0;
        self.wp = 0;
        self.len = 0;
    }
}

/// The CORB, the RIRB and the per-codec response bookkeeping
/// (`struct hdac_rb corb, rirb` and `last_cmd[]` in `struct hdac_bus`).
///
/// Owned by the [`Controller`](crate::ctrl::Controller); exposed so that a
/// caller's interrupt handler and the data path can be inspected and so
/// the benches measure exactly the ring work.
#[derive(Debug)]
pub struct CommandIo<D> {
    buf: D,
    /// Index of the last CORB entry written (`bus->corb.wp` as Linux keeps
    /// it: the value last stored to `CORBWP`).
    corb_wp: u16,
    /// Last RIRB entry consumed (`bus->rirb.rp`).
    rirb_rp: u16,
    /// Last `RIRBWP` value seen (`bus->rirb.wp`).
    rirb_wp: u16,
    /// Verbs sent and not yet answered, per codec (`bus->rirb.cmds[]`).
    pending: [u8; CODEC_ADDRESSES],
    /// Last response per codec (`bus->rirb.res[]`).
    last_response: [u32; CODEC_ADDRESSES],
    /// Last verb sent per codec (`bus->last_cmd[]`).
    last_cmd: [u32; CODEC_ADDRESSES],
    unsol: UnsolQueue,
    spurious: u32,
}

impl<D: DmaBuffer> CommandIo<D> {
    /// Over one ring page: at least [`RB_BYTES`] bytes, 128-byte aligned.
    /// The page is zeroed.
    pub fn new(mut buf: D) -> Result<Self, Invalid> {
        if buf.len() < RB_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: RB_BYTES,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(RB_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: RB_ALIGN });
        }
        buf.zero(0, RB_BYTES);
        buf.sync_for_device(0, RB_BYTES);
        Ok(Self {
            buf,
            corb_wp: 0,
            rirb_rp: 0,
            rirb_wp: 0,
            pending: [0; CODEC_ADDRESSES],
            last_response: [0; CODEC_ADDRESSES],
            last_cmd: [0; CODEC_ADDRESSES],
            unsol: UnsolQueue::new(),
            spurious: 0,
        })
    }

    /// Bus address of CORB entry 0 (for `CORBLBASE`/`CORBUBASE`).
    #[inline]
    #[must_use]
    pub fn corb_bus_addr(&self) -> BusAddr {
        self.buf.bus_addr_at(CORB_OFFSET)
    }
    /// Bus address of RIRB entry 0 (for `RIRBLBASE`/`RIRBUBASE`).
    #[inline]
    #[must_use]
    pub fn rirb_bus_addr(&self) -> BusAddr {
        self.buf.bus_addr_at(RIRB_OFFSET)
    }
    /// Software copy of the CORB write pointer.
    #[inline]
    #[must_use]
    pub const fn corb_wp(&self) -> u16 {
        self.corb_wp
    }
    /// Software RIRB read pointer.
    #[inline]
    #[must_use]
    pub const fn rirb_rp(&self) -> u16 {
        self.rirb_rp
    }
    /// Verbs outstanding for codec `cad`.
    #[inline]
    #[must_use]
    pub fn pending(&self, cad: u8) -> u8 {
        self.pending[usize::from(cad & 0xf)]
    }
    /// The last verb sent to codec `cad` (what Linux prints as "last cmd").
    #[inline]
    #[must_use]
    pub fn last_cmd(&self, cad: u8) -> u32 {
        self.last_cmd[usize::from(cad & 0xf)]
    }
    /// The response to the last verb to codec `cad`, once nothing is
    /// outstanding for it (`snd_hdac_bus_get_response_rirb`: "the last
    /// value" when `!bus->rirb.cmds[addr]`).
    #[inline]
    #[must_use]
    pub fn response(&self, cad: u8) -> Option<u32> {
        let i = usize::from(cad & 0xf);
        (self.pending[i] == 0).then_some(self.last_response[i])
    }
    /// Store a response for `cad` obtained outside the RIRB (the immediate
    /// interface reuses `rirb.res[]` in Linux).
    #[inline]
    pub fn set_response(&mut self, cad: u8, resp: u32) {
        self.last_response[usize::from(cad & 0xf)] = resp;
    }
    /// `snd_hdac_bus_reset_response_counter`: forget outstanding verbs for
    /// `cad` after a timeout "so that a lost response won't leave the
    /// counter non-zero forever and block all later verbs".
    #[inline]
    pub fn reset_response_counter(&mut self, cad: u8) {
        self.pending[usize::from(cad & 0xf)] = 0;
    }
    /// Unsolicited responses collected so far.
    #[inline]
    pub fn unsol(&mut self) -> &mut UnsolQueue {
        &mut self.unsol
    }
    /// Responses that matched no outstanding verb.
    #[inline]
    #[must_use]
    pub const fn spurious(&self) -> u32 {
        self.spurious
    }

    /// Back to the state after `snd_hdac_bus_init_cmd_io`: pointers zero,
    /// no verbs outstanding. Called when the controller resets the rings.
    pub fn reset(&mut self) {
        self.corb_wp = 0;
        self.rirb_rp = 0;
        self.rirb_wp = 0;
        self.pending = [0; CODEC_ADDRESSES];
        self.unsol.clear();
    }

    /// Queue `verb` and publish it (`snd_hdac_bus_send_cmd_corb`): read
    /// `CORBWP` (all ones → gone), advance, compare with `CORBRP` (equal →
    /// full), write the entry, `sync_for_device`, [`Fence::DmaWrite`], one
    /// 16-bit store of the new write pointer.
    #[inline]
    pub fn send<H: Hal, M: Mmio>(
        &mut self,
        hal: &H,
        mmio: &M,
        verb: Verb,
    ) -> Result<(), SendError> {
        let cad = usize::from(verb.cad());
        self.last_cmd[cad] = verb.0;
        let wp: Corbwp = mmio.read(regs::CORBWP);
        if wp.is_all_ones() {
            return Err(SendError::Gone);
        }
        let wp = (wp.get(Corbwp::WP) + 1) % regs::MAX_CORB_ENTRIES as u16;
        let rp: Corbrp = mmio.read(regs::CORBRP);
        if wp == rp.get(Corbrp::RP) {
            return Err(SendError::Full);
        }
        self.pending[cad] = self.pending[cad].saturating_add(1);
        let off = CORB_OFFSET + usize::from(wp) * Verb::SIZE;
        self.buf.write_u32_le(off, verb.0);
        self.buf.sync_for_device(off, Verb::SIZE);
        hal.fence(Fence::DmaWrite);
        mmio.write(regs::CORBWP, Corbwp(wp));
        self.corb_wp = wp;
        Ok(())
    }

    /// `snd_hdac_bus_update_rirb`: read `RIRBWP` (all ones → `None`,
    /// controller gone) and consume every new entry: unsolicited ones go to
    /// the queue, solicited ones satisfy the oldest outstanding verb of
    /// their codec, the rest are counted as spurious. Issues
    /// [`Fence::DmaRead`] between the pointer read and the entry reads
    /// (the controller wrote the entries before advancing the pointer).
    #[inline]
    pub fn update_rirb<H: Hal, M: Mmio>(&mut self, hal: &H, mmio: &M) -> Option<RirbUpdate> {
        let mut u = RirbUpdate::default();
        let wp: Rirbwp = mmio.read(regs::RIRBWP);
        if wp.is_all_ones() {
            return None;
        }
        let wp = wp.get(Rirbwp::WP);
        if wp == self.rirb_wp {
            return Some(u);
        }
        self.rirb_wp = wp;
        hal.fence(Fence::DmaRead);
        while self.rirb_rp != wp {
            self.rirb_rp = (self.rirb_rp + 1) % regs::MAX_RIRB_ENTRIES as u16;
            let off = RIRB_OFFSET + usize::from(self.rirb_rp) * RESPONSE_SIZE;
            self.buf.sync_for_cpu(off, RESPONSE_SIZE);
            let mut b = [0u8; RESPONSE_SIZE];
            self.buf.read_bytes(off, &mut b);
            let r = Response::from_le_bytes(b);
            u.consumed += 1;
            let cad = usize::from(r.cad());
            if r.is_unsolicited() {
                self.unsol.push(r);
                u.unsolicited += 1;
            } else if self.pending[cad] > 0 {
                self.last_response[cad] = r.resp;
                self.pending[cad] -= 1;
                u.matched += 1;
            } else {
                self.spurious = self.spurious.wrapping_add(1);
                u.spurious += 1;
            }
        }
        Some(u)
    }

    /// The ring page.
    #[inline]
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The ring page, mutably (a device model in a test writes RIRB entries
    /// through this).
    #[inline]
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Give the page back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// The immediate command interface (`ICOI`/`ICII`/`ICIS`), the fallback
/// Linux calls `single_cmd` ("according to Intel, this is not preferred
/// use. The command was intended for the BIOS only").
pub mod immediate {
    use super::{Irs, Mmio, Verb, regs};

    /// Is the interface free (`IRS.BUSY` clear)? All ones counts as busy.
    #[inline]
    #[must_use]
    pub fn is_idle<M: Mmio>(mmio: &M) -> bool {
        let irs: Irs = mmio.read(regs::IRS);
        !irs.is_set(Irs::BUSY) && irs.0 != u16::MAX
    }
    /// Start `verb` (`azx_single_send_cmd` once `BUSY` is clear): clear
    /// `VALID` (RW1C), write `IC`, set `BUSY`.
    #[inline]
    pub fn start<M: Mmio>(mmio: &M, verb: Verb) {
        let irs: Irs = mmio.read(regs::IRS);
        mmio.write(regs::IRS, irs.with(Irs::VALID, 1));
        mmio.write(regs::IC, verb.0);
        let irs: Irs = mmio.read(regs::IRS);
        mmio.write(regs::IRS, irs.with(Irs::BUSY, 1));
    }
    /// The response if `IRS.VALID` is set (`azx_single_wait_for_response`
    /// loop body): reads `IR`.
    #[inline]
    #[must_use]
    pub fn poll<M: Mmio>(mmio: &M) -> Option<u32> {
        let irs: Irs = mmio.read(regs::IRS);
        if irs.0 != u16::MAX && irs.is_set(Irs::VALID) {
            Some(mmio.read(regs::IR))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::dma::HostDma;
    use pure_hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type H = NopHal<ArrayMmio<0x60>, HostDma<Vec<u8>>>;

    fn io() -> CommandIo<HostDma<Vec<u8>>> {
        CommandIo::new(HostDma::new(vec![0xffu8; 4096], BusAddr(0x10_0000))).unwrap()
    }

    #[test]
    fn rejects_bad_buffers() {
        assert_eq!(
            CommandIo::new(HostDma::new(vec![0u8; 2048], BusAddr(0x1000))).err(),
            Some(Invalid::BufferTooSmall {
                need: 4096,
                have: 2048
            })
        );
        assert_eq!(
            CommandIo::new(HostDma::new(vec![0u8; 4096], BusAddr(0x1040))).err(),
            Some(Invalid::BufferMisaligned { align: 128 })
        );
        let io = io();
        assert!(io.buffer().bytes().iter().all(|b| *b == 0), "page zeroed");
        assert_eq!(io.corb_bus_addr(), BusAddr(0x10_0000));
        assert_eq!(io.rirb_bus_addr(), BusAddr(0x10_0800));
    }

    #[test]
    fn send_writes_entry_after_wp_and_publishes_16_bits() {
        let hal = H::new();
        let mmio = ArrayMmio::<0x60>::new();
        // CORBRP sits in the upper half of the CORBWP dword; a 32-bit store
        // would clobber it. Give it a value and check it survives.
        mmio.set_word(0x48, 0x8005_0000);
        let mut io = io();
        let v = Verb::get_parameter(0, 0, 0).unwrap();
        assert_eq!(io.send(&hal, &mmio, v), Ok(()));
        assert_eq!(mmio.word(0x48), 0x8005_0001, "CORBWP=1, CORBRP untouched");
        assert_eq!(io.corb_wp(), 1);
        assert_eq!(io.pending(0), 1);
        assert_eq!(io.last_cmd(0), v.0);
        assert_eq!(io.response(0), None);
        assert_eq!(&io.buffer().bytes()[4..8], &v.to_le_bytes());
        assert_eq!(&io.buffer().bytes()[0..4], &[0, 0, 0, 0]);
        // Full: wp+1 == rp.
        mmio.set_word(0x48, 0x0002_0001);
        assert_eq!(io.send(&hal, &mmio, v), Err(SendError::Full));
        assert_eq!(io.pending(0), 1);
        // Wrap: wp 255 -> 0.
        mmio.set_word(0x48, 0x0010_00ff);
        assert_eq!(io.send(&hal, &mmio, v), Ok(()));
        assert_eq!(mmio.word(0x48) & 0xffff, 0);
        assert_eq!(io.pending(0), 2);
        mmio.set_word(0x48, 0xffff_ffff);
        assert_eq!(io.send(&hal, &mmio, v), Err(SendError::Gone));
    }

    #[test]
    fn update_rirb_routes_entries() {
        let hal = H::new();
        let mmio = ArrayMmio::<0x60>::new();
        let mut io = io();
        mmio.set_word(0x48, 0);
        io.send(&hal, &mmio, Verb::get_parameter(1, 0, 0).unwrap())
            .unwrap();
        io.send(&hal, &mmio, Verb::get_parameter(1, 0, 2).unwrap())
            .unwrap();
        assert_eq!(io.pending(1), 2);
        // Device writes three entries at RIRB slots 1..=3 and sets RIRBWP=3.
        let entries = [
            Response::solicited(1, 0x1af4_0022),
            Response::unsolicited(1, 0xdead_0001),
            Response::solicited(2, 0x55),
        ];
        for (i, e) in entries.iter().enumerate() {
            let off = RIRB_OFFSET + (i + 1) * 8;
            io.buffer_mut().write_bytes(off, &e.to_le_bytes());
        }
        mmio.set_word(0x58, 3);
        let u = io.update_rirb(&hal, &mmio).unwrap();
        assert_eq!(
            u,
            RirbUpdate {
                consumed: 3,
                matched: 1,
                unsolicited: 1,
                spurious: 1
            }
        );
        assert_eq!(io.pending(1), 1);
        assert_eq!(io.response(1), None);
        assert_eq!(io.spurious(), 1);
        assert_eq!(io.unsol().pop(), Some(entries[1]));
        assert_eq!(io.unsol().pop(), None);
        // Nothing new: no fence, no change.
        assert_eq!(io.update_rirb(&hal, &mmio), Some(RirbUpdate::default()));
        // The second response arrives, wrapping the ring in the test by
        // jumping the pointer.
        io.buffer_mut().write_bytes(
            RIRB_OFFSET + 4 * 8,
            &Response::solicited(1, 0x0010_0101).to_le_bytes(),
        );
        mmio.set_word(0x58, 4);
        io.update_rirb(&hal, &mmio).unwrap();
        assert_eq!(io.response(1), Some(0x0010_0101));
        assert_eq!(io.rirb_rp(), 4);
        mmio.set_word(0x58, 0xffff);
        assert_eq!(io.update_rirb(&hal, &mmio), None);
        io.reset_response_counter(1);
        io.reset();
        assert_eq!((io.corb_wp(), io.rirb_rp(), io.pending(1)), (0, 0, 0));
    }

    #[test]
    fn unsol_queue_bounds() {
        let mut q = UnsolQueue::new();
        for i in 0..70u32 {
            q.push(Response::unsolicited(0, i));
        }
        assert_eq!(q.len(), 64);
        assert_eq!(q.dropped(), 6);
        assert_eq!(q.pop().unwrap().resp, 0);
        assert!(!q.is_empty());
        for _ in 0..63 {
            q.pop();
        }
        assert!(q.is_empty());
    }

    #[test]
    fn immediate_interface() {
        let mmio = ArrayMmio::<0x60>::new();
        assert!(immediate::is_idle(&mmio));
        let v = Verb::get_parameter(0, 0, 0).unwrap();
        mmio.set_word(0x68, 0x0002); // stale VALID
        immediate::start(&mmio, v);
        assert_eq!(mmio.word(0x60), v.0);
        assert_eq!(mmio.word(0x68) & 0xffff, 0x0003);
        assert!(!immediate::is_idle(&mmio));
        assert_eq!(immediate::poll(&mmio), Some(0)); // VALID still set in the array
        mmio.set_word(0x68, 0x0001);
        assert_eq!(immediate::poll(&mmio), None);
        mmio.set_word(0x68, 0xffff);
        assert!(!immediate::is_idle(&mmio));
        assert_eq!(immediate::poll(&mmio), None);
    }
}
