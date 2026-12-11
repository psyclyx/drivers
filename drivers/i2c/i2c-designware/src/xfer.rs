//! The data path: one transfer's state and the synchronous service step
//! that moves it forward, Linux's interrupt handler body
//! (`i2c_dw_isr_master` → `i2c_dw_read_clear_intrbits` →
//! `i2c_dw_process_transfer` → `i2c_dw_read` / `i2c_dw_xfer_msg` /
//! `i2c_dw_recv_len`) as a value with methods.
//!
//! Linux keeps the message array and the indices in `struct dw_i2c_dev`
//! and runs the step from its interrupt. Here [`Transfer`] holds the
//! indices and counters, and the messages are passed to every step, so
//! the caller can run it from an interrupt ([`take_irq`] in the interrupt
//! context, then [`Transfer::on_irq`] wherever the transfer lives) or
//! a polling loop ([`Transfer::service`], what
//! [`Controller::transfer`](crate::Controller) does between
//! `Sleep::sleep`s). A step never waits: it reads the interrupt status,
//! clears what it read, drains the RX FIFO into the read buffers, and
//! refills the TX FIFO with as many commands as the TX and RX FIFOs have
//! room for.

use hw::Mmio;
use i2c::{Buf, Msg, MsgFlags};

use crate::abort::AbortSource;
use crate::error::{Error, Fault};
use crate::regs::{
    DATA_CMD_READ, DATA_CMD_RESTART, DATA_CMD_STOP, DataCmd, IC_CLR_ACTIVITY, IC_CLR_GEN_CALL,
    IC_CLR_INTR, IC_CLR_RD_REQ, IC_CLR_RX_DONE, IC_CLR_RX_OVER, IC_CLR_RX_UNDER, IC_CLR_START_DET,
    IC_CLR_STOP_DET, IC_CLR_TX_ABRT, IC_CLR_TX_OVER, IC_DATA_CMD, IC_ENABLE, IC_ENABLE_STATUS,
    IC_INTR_MASK, IC_INTR_STAT, IC_RAW_INTR_STAT, IC_RX_TL, IC_RXFLR, IC_TAR, IC_TX_ABRT_SOURCE,
    IC_TXFLR, INTR_ACTIVITY, INTR_GEN_CALL, INTR_MASTER_MASK, INTR_RD_REQ, INTR_RX_DONE,
    INTR_RX_FULL, INTR_RX_OVER, INTR_RX_UNDER, INTR_START_DET, INTR_STOP_DET, INTR_TX_ABRT,
    INTR_TX_EMPTY, INTR_TX_OVER, Intr, Tar,
};
use crate::timing::{queue_budget, recv_len, rx_threshold};

/// `STATUS_ACTIVE`.
const STATUS_ACTIVE: u8 = 1 << 0;
/// `STATUS_WRITE_IN_PROGRESS`.
const STATUS_WRITE_IN_PROGRESS: u8 = 1 << 1;
/// `STATUS_READ_IN_PROGRESS`.
const STATUS_READ_IN_PROGRESS: u8 = 1 << 2;
/// `STATUS_MASK`.
const STATUS_MASK: u8 = STATUS_ACTIVE | STATUS_WRITE_IN_PROGRESS | STATUS_READ_IN_PROGRESS;

/// What the service step needs to know about the controller: the FIFO
/// depths and the `IC_CON`/`dev->flags` bits that change its behaviour.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// `dev->tx_fifo_depth`.
    pub tx_fifo_depth: u32,
    /// `dev->rx_fifo_depth`.
    pub rx_fifo_depth: u32,
    /// `master_cfg & DW_IC_CON_RESTART_EN`: set `RESTART` on the first
    /// command of every message after the first.
    pub restart_en: bool,
    /// `ACCESS_POLLING`: keep `IC_INTR_MASK` at 0 and select from
    /// `IC_RAW_INTR_STAT` with the software mask.
    pub polling: bool,
    /// `ACCESS_INTR_MASK`: re-write the mask to retrigger a pending
    /// interrupt when a step does not complete the transfer.
    pub intr_mask_quirk: bool,
}

/// Where a transfer stands after a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// Still running: call the step again (after the next interrupt, or
    /// after a short sleep when polling).
    Pending,
    /// Complete (`complete(&dev->cmd_complete)`): STOP or abort seen and
    /// every queued read drained. [`Transfer::outcome`] says how it went.
    Done,
    /// The interrupt status read all ones: the controller is gone.
    Gone,
}

/// What the interrupt context found ([`take_irq`]): `irqreturn_t`, plus
/// the pending bits to hand to the transfer's owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Irq {
    /// `IRQ_NONE`: disabled, nothing pending but `ACTIVITY`, or all ones.
    None,
    /// `IRQ_HANDLED`: these unmasked interrupts are pending. The line has
    /// been silenced (`IC_INTR_MASK` = 0) until the owner applies them
    /// with [`Transfer::on_irq`] (`Controller::on_irq`), which clears
    /// them, moves the transfer and unmasks again.
    Pending(u32),
}

/// The register-only half of `i2c_dw_isr_master`: is the interrupt this
/// controller's, which unmasked bits are pending, and silence the line
/// (mask every interrupt) so a level-triggered source stops firing until
/// the transfer's owner runs [`Transfer::on_irq`]. Reads `IC_ENABLE`,
/// `IC_RAW_INTR_STAT` and `IC_INTR_MASK`; writes `IC_INTR_MASK`. Holds no
/// transfer state, so it can run in an interrupt context while the
/// controller value is elsewhere.
// linux: i2c_dw_isr_master()
#[inline]
pub fn take_irq<M: Mmio>(regs: &M) -> Irq {
    let enabled = regs.read(IC_ENABLE).0;
    let raw = regs.read(IC_RAW_INTR_STAT).0;
    if enabled == 0 || raw & !INTR_ACTIVITY == 0 || raw == u32::MAX {
        return Irq::None;
    }
    let mask = regs.read(IC_INTR_MASK).0;
    regs.write(IC_INTR_MASK, Intr(0));
    Irq::Pending(raw & mask)
}

/// One transfer in flight: the indices and counters Linux keeps in
/// `struct dw_i2c_dev` (`msg_write_idx`, `tx_buf_len`, `msg_read_idx`,
/// `rx_buf_len`, `rx_outstanding`, `status`, `cmd_err`, `msg_err`,
/// `abort_source`, `sw_mask`). Plain data; the messages live with the
/// caller and are passed to every step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Transfer {
    nmsgs: usize,
    write_idx: usize,
    /// Bytes of the current write message already queued (`tx_buf`).
    tx_off: usize,
    /// Commands still to queue for `msgs[write_idx]` (`tx_buf_len`).
    tx_len: usize,
    /// A RESTART owed to the first command of `msgs[write_idx]` (Linux's
    /// local `need_restart`, kept across steps; see the README).
    need_restart: bool,
    read_idx: usize,
    /// Bytes of the current read message already stored (`rx_buf`).
    rx_off: usize,
    /// Bytes still to receive for `msgs[read_idx]` (`rx_buf_len`).
    rx_len: usize,
    rx_outstanding: u32,
    status: u8,
    cmd_err: bool,
    msg_err: bool,
    /// An `I2C_M_RECV_LEN` block that does not fit its buffer: its length.
    overflow: Option<usize>,
    abort_source: u32,
    sw_mask: u32,
    done: bool,
    /// The `RECV_LEN` message whose length byte has arrived, and its
    /// length now (Linux rewrites `msgs[i].len` and clears the flag).
    resolved: Option<(usize, usize)>,
}

impl Transfer {
    /// A transfer of `nmsgs` messages, nothing queued
    /// (`__i2c_dw_xfer_one_part`'s resets).
    #[must_use]
    pub const fn new(nmsgs: usize) -> Self {
        Self {
            nmsgs,
            write_idx: 0,
            tx_off: 0,
            tx_len: 0,
            need_restart: false,
            read_idx: 0,
            rx_off: 0,
            rx_len: 0,
            rx_outstanding: 0,
            status: 0,
            cmd_err: false,
            msg_err: false,
            overflow: None,
            abort_source: 0,
            sw_mask: 0,
            done: false,
            resolved: None,
        }
    }

    /// Has the transfer completed (STOP or abort, reads drained)?
    #[inline(always)]
    #[must_use]
    pub const fn is_done(&self) -> bool {
        self.done
    }

    /// Read commands queued and not yet drained (`rx_outstanding`).
    #[inline(always)]
    #[must_use]
    pub const fn rx_outstanding(&self) -> u32 {
        self.rx_outstanding
    }

    /// The `IC_TX_ABRT_SOURCE` copy taken when `TX_ABRT` was cleared.
    #[inline(always)]
    #[must_use]
    pub const fn abort_source(&self) -> AbortSource {
        AbortSource(self.abort_source)
    }

    /// The software interrupt mask (`sw_mask`).
    #[inline(always)]
    #[must_use]
    pub const fn sw_mask(&self) -> u32 {
        self.sw_mask
    }

    /// Messages fully queued (`msg_write_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn write_index(&self) -> usize {
        self.write_idx
    }

    /// Messages fully received or skipped (`msg_read_idx`).
    #[inline(always)]
    #[must_use]
    pub const fn read_index(&self) -> usize {
        self.read_idx
    }

    /// Is the controller marked active (`STATUS_ACTIVE`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_active(&self) -> bool {
        self.status & STATUS_ACTIVE != 0
    }

    /// `__i2c_dw_enable` / `__i2c_dw_disable_nowait`'s bookkeeping.
    #[inline(always)]
    pub(crate) fn set_active(&mut self, on: bool) {
        if on {
            self.status |= STATUS_ACTIVE;
        } else {
            self.status &= !STATUS_ACTIVE;
        }
    }

    /// How the transfer ended, `__i2c_dw_xfer_one_part`'s tail: a spurious
    /// STOP, an abort (decoded), messages left over, or success.
    pub fn outcome(&self) -> Result<(), Error> {
        if self.msg_err {
            return Err(Fault::SpuriousStop.into());
        }
        if let Some(len) = self.overflow {
            return Err(Fault::BlockOverflow { len }.into());
        }
        let in_progress = self.status & (STATUS_WRITE_IN_PROGRESS | STATUS_READ_IN_PROGRESS);
        if !self.cmd_err && in_progress == 0 {
            return Ok(());
        }
        if self.cmd_err {
            return Err(Fault::Abort(AbortSource(self.abort_source)).into());
        }
        Err(Fault::Incomplete.into())
    }

    /// `__i2c_dw_write_intr_mask`.
    #[inline(always)]
    fn write_intr_mask<M: Mmio>(&mut self, regs: &M, geo: &Geometry, mask: u32) {
        let val = if geo.polling { 0 } else { mask };
        regs.write(IC_INTR_MASK, Intr(val));
        self.sw_mask = mask;
    }

    /// `__i2c_dw_read_intr_mask`: the mask the transfer wants (kept in
    /// software in every mode, so it survives [`take_irq`] silencing the
    /// hardware mask).
    #[inline(always)]
    fn read_intr_mask(&self) -> u32 {
        self.sw_mask
    }

    /// The tail of `i2c_dw_xfer_init`, after the caller has disabled the
    /// controller (`__i2c_dw_disable`): select 10-bit addressing in
    /// `IC_CON` (read-modify-write, written only if it changes) and
    /// `IC_TAR`, mask interrupts, enable, the Bay Trail dummy read of
    /// `IC_ENABLE_STATUS`, clear and unmask interrupts. The first
    /// `TX_EMPTY` then starts the transfer.
    // linux: i2c_dw_xfer_init()
    pub fn program<M: Mmio>(&mut self, regs: &M, geo: &Geometry, msgs: &[Msg<'_>]) {
        let Some(first) = msgs.get(self.write_idx) else {
            return;
        };
        let ten = first.addr.is_ten_bit();
        let con = regs.read(crate::regs::IC_CON);
        let want = con.with(crate::regs::Con::TENBITADDR_MASTER, u32::from(ten));
        if want != con {
            regs.write(crate::regs::IC_CON, want);
        }
        let tar = Tar(0)
            .with(Tar::ADDR, u32::from(first.addr.raw()))
            .with(Tar::TENBITADDR_MASTER, u32::from(ten));
        regs.write(IC_TAR, tar);
        // "Enforce disabled interrupts (due to HW issues)".
        self.write_intr_mask(regs, geo, 0);
        // __i2c_dw_enable
        self.status |= STATUS_ACTIVE;
        regs.write(IC_ENABLE, crate::regs::Enable(1));
        // "Dummy read to avoid the register getting stuck on Bay Trail".
        let _ = regs.read(IC_ENABLE_STATUS);
        let _ = regs.read(IC_CLR_INTR);
        self.write_intr_mask(regs, geo, INTR_MASTER_MASK);
    }

    /// The pending interrupts as `i2c_dw_read_clear_intrbits` selects them:
    /// `IC_RAW_INTR_STAT` under the software mask when polling,
    /// `IC_INTR_STAT` otherwise. `None` if the status read all ones.
    #[inline]
    fn read_stat<M: Mmio>(&self, regs: &M, geo: &Geometry) -> Option<u32> {
        let s = if geo.polling {
            regs.read(IC_RAW_INTR_STAT).0
        } else {
            regs.read(IC_INTR_STAT).0
        };
        if s == u32::MAX {
            None
        } else if geo.polling {
            Some(s & self.sw_mask)
        } else {
            Some(s)
        }
    }

    /// `i2c_dw_read_clear_intrbits`' clearing: each pending interrupt in
    /// `stat` through its own `IC_CLR_*` register (never `IC_CLR_INTR`,
    /// which would lose an interrupt raised in between),
    /// `IC_TX_ABRT_SOURCE` saved before `IC_CLR_TX_ABRT` clears it, and
    /// `STOP_DET` left pending while reads are outstanding and `RX_FULL`
    /// is not.
    // linux: i2c_dw_read_clear_intrbits()
    #[inline]
    pub fn clear_intrbits<M: Mmio>(&mut self, regs: &M, stat: u32) {
        if stat & INTR_RX_UNDER != 0 {
            let _ = regs.read(IC_CLR_RX_UNDER);
        }
        if stat & INTR_RX_OVER != 0 {
            let _ = regs.read(IC_CLR_RX_OVER);
        }
        if stat & INTR_TX_OVER != 0 {
            let _ = regs.read(IC_CLR_TX_OVER);
        }
        if stat & INTR_RD_REQ != 0 {
            let _ = regs.read(IC_CLR_RD_REQ);
        }
        if stat & INTR_TX_ABRT != 0 {
            self.abort_source = regs.read(IC_TX_ABRT_SOURCE);
            let _ = regs.read(IC_CLR_TX_ABRT);
        }
        if stat & INTR_RX_DONE != 0 {
            let _ = regs.read(IC_CLR_RX_DONE);
        }
        if stat & INTR_ACTIVITY != 0 {
            let _ = regs.read(IC_CLR_ACTIVITY);
        }
        if stat & INTR_STOP_DET != 0 && (self.rx_outstanding == 0 || stat & INTR_RX_FULL != 0) {
            let _ = regs.read(IC_CLR_STOP_DET);
        }
        if stat & INTR_START_DET != 0 {
            let _ = regs.read(IC_CLR_START_DET);
        }
        if stat & INTR_GEN_CALL != 0 {
            let _ = regs.read(IC_CLR_GEN_CALL);
        }
    }

    #[inline(always)]
    const fn progress(&self) -> Progress {
        if self.done {
            Progress::Done
        } else {
            Progress::Pending
        }
    }

    /// One polling step (`i2c_dw_wait_transfer`'s `ACCESS_POLLING` loop
    /// body): read and clear the pending interrupts and process them.
    #[inline]
    pub fn service<M: Mmio>(&mut self, regs: &M, geo: &Geometry, msgs: &mut [Msg<'_>]) -> Progress {
        if self.done {
            return Progress::Done;
        }
        let Some(stat) = self.read_stat(regs, geo) else {
            return Progress::Gone;
        };
        if stat != 0 {
            self.clear_intrbits(regs, stat);
            self.process(regs, geo, msgs, stat);
        }
        self.progress()
    }

    /// Apply what [`take_irq`] found (the rest of `i2c_dw_isr_master`):
    /// clear the pending interrupts, move the transfer, and unmask what it
    /// still wants (`take_irq` masked everything). An interrupt with no
    /// transfer active is acknowledged and left masked. Sync, never waits.
    // linux: i2c_dw_isr_master()
    pub fn on_irq<M: Mmio>(
        &mut self,
        regs: &M,
        geo: &Geometry,
        msgs: &mut [Msg<'_>],
        irq: Irq,
    ) -> Progress {
        let Irq::Pending(stat) = irq else {
            return self.progress();
        };
        self.clear_intrbits(regs, stat);
        if self.status & STATUS_ACTIVE == 0 {
            self.write_intr_mask(regs, geo, 0);
            return self.progress();
        }
        self.process(regs, geo, msgs, stat);
        let m = self.sw_mask;
        self.write_intr_mask(regs, geo, m);
        self.progress()
    }

    /// `i2c_dw_process_transfer`.
    // linux: i2c_dw_process_transfer()
    fn process<M: Mmio>(&mut self, regs: &M, geo: &Geometry, msgs: &mut [Msg<'_>], stat: u32) {
        if stat & INTR_TX_ABRT != 0 {
            self.cmd_err = true;
            self.status &= !STATUS_MASK;
            self.rx_outstanding = 0;
            // "Anytime TX_ABRT is set, the contents of the tx/rx buffers
            // are flushed. Make sure to skip them."
            self.write_intr_mask(regs, geo, 0);
        } else {
            if stat & INTR_RX_FULL != 0 {
                self.read(regs, geo, msgs);
            }
            if stat & INTR_TX_EMPTY != 0 {
                self.xfer_msg(regs, geo, msgs);
            }
            if stat & INTR_STOP_DET != 0
                && self.status & (STATUS_READ_IN_PROGRESS | STATUS_WRITE_IN_PROGRESS) != 0
            {
                // "spurious STOP detected"
                self.rx_outstanding = 0;
                self.msg_err = true;
            }
        }
        if (stat & (INTR_TX_ABRT | INTR_STOP_DET) != 0 || self.msg_err) && self.rx_outstanding == 0
        {
            self.done = true;
        } else if geo.intr_mask_quirk {
            // "Workaround to trigger pending interrupt".
            let m = self.read_intr_mask();
            self.write_intr_mask(regs, geo, 0);
            self.write_intr_mask(regs, geo, m);
        }
    }

    /// The message's length before a `RECV_LEN` count is known: Linux's
    /// `msgs[i].len` (1, or 2 with PEC, for a block read).
    #[inline(always)]
    fn msg_len(&self, m: &Msg<'_>, idx: usize) -> usize {
        if m.is_read() && m.flags.contains(MsgFlags::RECV_LEN) {
            match self.resolved {
                Some((i, len)) if i == idx => len,
                _ => 1 + usize::from(m.flags.contains(MsgFlags::PEC)),
            }
        } else {
            m.len()
        }
    }

    /// Is `msgs[idx]` a `RECV_LEN` read whose count has not arrived?
    #[inline(always)]
    fn recv_len_pending(&self, m: &Msg<'_>, idx: usize) -> bool {
        m.is_read()
            && m.flags.contains(MsgFlags::RECV_LEN)
            && !matches!(self.resolved, Some((i, _)) if i == idx)
    }

    /// `i2c_dw_xfer_msg`: queue commands for as many messages as the
    /// FIFOs take, STOP on the very last byte (not on a `RECV_LEN` read
    /// whose length is unknown), RESTART on the first byte of every
    /// message after the first, then size `IC_RX_TL` and the mask.
    // linux: i2c_dw_xfer_msg()
    #[inline]
    fn xfer_msg<M: Mmio>(&mut self, regs: &M, geo: &Geometry, msgs: &[Msg<'_>]) {
        let mut intr_mask = INTR_MASTER_MASK;
        let n = self.nmsgs.min(msgs.len());
        while self.write_idx < n {
            let idx = self.write_idx;
            let m = &msgs[idx];
            if self.status & STATUS_WRITE_IN_PROGRESS == 0 {
                // New message.
                self.tx_off = 0;
                self.tx_len = self.msg_len(m, idx);
                if geo.restart_en && idx > 0 {
                    self.need_restart = true;
                }
            }
            let tx_room = geo.tx_fifo_depth.saturating_sub(regs.read(IC_TXFLR));
            let rx_room = geo.rx_fifo_depth.saturating_sub(regs.read(IC_RXFLR));
            let pending = self.recv_len_pending(m, idx);
            let recv = if pending {
                Some(self.tx_len == self.msg_len(m, idx))
            } else {
                None
            };
            let budget = queue_budget(
                self.tx_len,
                tx_room,
                rx_room,
                m.is_read(),
                self.rx_outstanding,
                geo.rx_fifo_depth,
                recv,
            );
            let last_msg = idx + 1 == n;
            match &m.buf {
                Buf::Read(_) => {
                    for _ in 0..budget {
                        let mut cmd = DATA_CMD_READ;
                        if last_msg && self.tx_len == 1 && !pending {
                            cmd |= DATA_CMD_STOP;
                        }
                        if self.need_restart {
                            cmd |= DATA_CMD_RESTART;
                            self.need_restart = false;
                        }
                        regs.write(IC_DATA_CMD, DataCmd(cmd));
                        self.rx_outstanding += 1;
                        self.tx_len -= 1;
                    }
                }
                Buf::Write(b) => {
                    for _ in 0..budget {
                        let mut cmd = u32::from(b[self.tx_off]);
                        if last_msg && self.tx_len == 1 {
                            cmd |= DATA_CMD_STOP;
                        }
                        if self.need_restart {
                            cmd |= DATA_CMD_RESTART;
                            self.need_restart = false;
                        }
                        regs.write(IC_DATA_CMD, DataCmd(cmd));
                        self.tx_off += 1;
                        self.tx_len -= 1;
                    }
                }
            }
            if pending {
                // Wait for the length byte; TX_EMPTY would only flood.
                self.status |= STATUS_WRITE_IN_PROGRESS;
                intr_mask &= !INTR_TX_EMPTY;
                break;
            } else if self.tx_len > 0 {
                self.status |= STATUS_WRITE_IN_PROGRESS;
                break;
            }
            self.status &= !STATUS_WRITE_IN_PROGRESS;
            self.write_idx += 1;
        }
        if self.write_idx == n {
            intr_mask &= !INTR_TX_EMPTY;
        }
        if self.msg_err {
            intr_mask = 0;
        }
        let tl = rx_threshold(self.rx_outstanding, geo.rx_fifo_depth, self.write_idx < n);
        regs.write(IC_RX_TL, tl);
        self.write_intr_mask(regs, geo, intr_mask);
    }

    /// `i2c_dw_read`: drain the RX FIFO into the read messages in order,
    /// resolving a `RECV_LEN` count as it arrives (`i2c_dw_recv_len`).
    // linux: i2c_dw_read(), i2c_dw_recv_len()
    #[inline]
    fn read<M: Mmio>(&mut self, regs: &M, geo: &Geometry, msgs: &mut [Msg<'_>]) {
        let n = self.nmsgs.min(msgs.len());
        while self.read_idx < n {
            let idx = self.read_idx;
            if !msgs[idx].is_read() {
                self.read_idx += 1;
                continue;
            }
            let (mut len, mut off) = if self.status & STATUS_READ_IN_PROGRESS == 0 {
                (self.msg_len(&msgs[idx], idx), 0)
            } else {
                (self.rx_len, self.rx_off)
            };
            let mut rx_valid = regs.read(IC_RXFLR);
            let pec = msgs[idx].flags.contains(MsgFlags::PEC);
            while len > 0 && rx_valid > 0 {
                let mut byte = regs.read(IC_DATA_CMD).get(DataCmd::DAT) as u8;
                if self.recv_len_pending(&msgs[idx], idx) {
                    let r = recv_len(byte, pec, self.rx_outstanding);
                    byte = r.count;
                    let mut total = r.len;
                    if total > msgs[idx].len() {
                        // Finish the bus transaction as for an invalid
                        // count (one more byte), and report it.
                        self.overflow = Some(total);
                        byte = 1;
                        total = 1 + 1 + usize::from(pec);
                    }
                    self.tx_len = total - total.min(self.rx_outstanding as usize);
                    self.resolved = Some((idx, total));
                    len = total;
                    // "re-enable TX_EMPTY interrupt to resume the SMBUS
                    // transaction".
                    let m = self.read_intr_mask() | INTR_TX_EMPTY;
                    self.write_intr_mask(regs, geo, m);
                }
                if let Buf::Read(b) = &mut msgs[idx].buf
                    && let Some(slot) = b.get_mut(off)
                {
                    *slot = byte;
                }
                off += 1;
                self.rx_outstanding = self.rx_outstanding.saturating_sub(1);
                len -= 1;
                rx_valid -= 1;
            }
            if len > 0 {
                self.status |= STATUS_READ_IN_PROGRESS;
                self.rx_len = len;
                self.rx_off = off;
                return;
            }
            self.status &= !STATUS_READ_IN_PROGRESS;
            self.read_idx += 1;
        }
    }
}

/// Clear every combined interrupt (`i2c_dw_disable`'s read of
/// `IC_CLR_INTR`). `false` when it read all ones (only bit 0 is
/// defined): the controller has left the bus.
#[inline]
pub(crate) fn clear_all<M: Mmio>(regs: &M) -> bool {
    regs.read(IC_CLR_INTR) != u32::MAX
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::{IC_RAW_INTR_STAT, INTR_MASTER_MASK};
    use hw::ArrayMmio;
    use i2c::Addr;

    const GEO: Geometry = Geometry {
        tx_fifo_depth: 8,
        rx_fifo_depth: 8,
        restart_en: true,
        polling: true,
        intr_mask_quirk: false,
    };

    fn cmds(m: &ArrayMmio<64>) -> u32 {
        m.word(IC_DATA_CMD.offset)
    }

    #[test]
    fn write_then_read_queues_stop_and_restart() {
        let m = ArrayMmio::<64>::new();
        let a = Addr::new(0x50);
        let mut rd = [0u8; 2];
        let mut msgs = [Msg::write(a, &[0x10]), Msg::read(a, &mut rd)];
        let mut x = Transfer::new(2);
        x.program(&m, &GEO, &msgs);
        assert_eq!(m.word(IC_TAR.offset), 0x50);
        assert_eq!(x.sw_mask(), INTR_MASTER_MASK);
        assert!(x.is_active());
        // TX_EMPTY: everything fits; the last command is the second read
        // with STOP, the first read carries RESTART.
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
        assert_eq!(x.service(&m, &GEO, &mut msgs), Progress::Pending);
        assert_eq!(cmds(&m), DATA_CMD_READ | DATA_CMD_STOP);
        assert_eq!(x.rx_outstanding(), 2);
        assert_eq!(x.write_index(), 2);
        assert_eq!(x.sw_mask() & INTR_TX_EMPTY, 0);
        assert_eq!(m.word(IC_RX_TL.offset), 1);
        // Two bytes arrive with STOP_DET.
        m.set_word(IC_RXFLR.offset, 2);
        m.set_word(IC_DATA_CMD.offset, 0xab);
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_RX_FULL | INTR_STOP_DET);
        assert_eq!(x.service(&m, &GEO, &mut msgs), Progress::Done);
        assert_eq!(x.outcome(), Ok(()));
        assert_eq!(rd, [0xab, 0xab]);
    }

    #[test]
    fn abort_is_reported_with_its_source() {
        let m = ArrayMmio::<64>::new();
        let a = Addr::new(0x51);
        let mut msgs = [Msg::write(a, &[1, 2, 3])];
        let mut x = Transfer::new(1);
        x.program(&m, &GEO, &msgs);
        m.set_word(IC_TX_ABRT_SOURCE.offset, 1);
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_ABRT | INTR_STOP_DET);
        assert_eq!(x.service(&m, &GEO, &mut msgs), Progress::Done);
        assert_eq!(x.outcome(), Err(Fault::Abort(AbortSource(1)).into()));
        assert_eq!(x.sw_mask(), 0);
        m.set_word(IC_RAW_INTR_STAT.offset, u32::MAX);
        let mut y = Transfer::new(1);
        y.program(&m, &GEO, &msgs);
        assert_eq!(y.service(&m, &GEO, &mut msgs), Progress::Gone);
    }

    #[test]
    fn spurious_stop_and_isr_gating() {
        let m = ArrayMmio::<64>::new();
        let a = Addr::new(0x52);
        let data = [0u8; 20];
        let mut msgs = [Msg::write(a, &data)];
        let mut x = Transfer::new(1);
        x.program(&m, &GEO, &msgs);
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
        x.service(&m, &GEO, &mut msgs);
        assert_eq!(x.write_index(), 0); // 8 of 20 queued
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_STOP_DET);
        assert_eq!(x.service(&m, &GEO, &mut msgs), Progress::Done);
        assert_eq!(x.outcome(), Err(Fault::SpuriousStop.into()));
        // take_irq: a disabled controller is not ours, nor is ACTIVITY alone.
        let mut y = Transfer::new(1);
        m.set_word(IC_ENABLE.offset, 0);
        assert_eq!(take_irq(&m), Irq::None);
        m.set_word(IC_ENABLE.offset, 1);
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_ACTIVITY);
        assert_eq!(take_irq(&m), Irq::None);
        // Ours: the unmasked bits, and the line silenced.
        m.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY | INTR_RX_FULL);
        m.set_word(IC_INTR_MASK.offset, INTR_TX_EMPTY);
        let irq = take_irq(&m);
        assert_eq!(irq, Irq::Pending(INTR_TX_EMPTY));
        assert_eq!(m.word(IC_INTR_MASK.offset), 0);
        // Not active: acknowledged and left masked.
        let geo = Geometry {
            polling: false,
            ..GEO
        };
        assert_eq!(y.on_irq(&m, &geo, &mut msgs, irq), Progress::Pending);
        assert_eq!(m.word(IC_INTR_MASK.offset), 0);
        // Active: moved and unmasked again with what the transfer wants.
        y.program(&m, &geo, &msgs);
        m.set_word(IC_INTR_MASK.offset, 0);
        assert_eq!(y.on_irq(&m, &geo, &mut msgs, irq), Progress::Pending);
        assert_eq!(y.write_index(), 0);
        assert_eq!(m.word(IC_INTR_MASK.offset), y.sw_mask());
        assert_ne!(y.sw_mask(), 0);
    }
}
