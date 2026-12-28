//! Embedded packets, DMA submission and the rolling readback window.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Unsupported, Wait,
    ctrl::{BTA, CommandWindow, Core, DONE, ERR},
    read,
    regs::{
        CMD_DMA_SW_TRIGGER, COMMAND_MODE_DMA_CTRL, CTRL, DMA_CMD_LENGTH, DMA_CMD_OFFSET,
        DMA_FIFO_CTRL, DMA_SCHEDULE_CTRL, DMA_SCHEDULE_CTRL2, INT_CTRL, RDBK_DATA, RDBK_DATA_CTRL,
        TPG_CMD_DATA, TPG_CTRL, TPG_DMA_FIFO_RESET, TRIG_CTRL, VBIF_CTRL,
    },
    update,
    wire::{FIFO_BYTES, MAX_RX, can_append, embedded, length, next, read_prefix, schedule},
};
use dsi::{Dsi, Header, Message, Response, Traffic};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, lifecycle::enter, wait};

/// linux: DSI_EMBEDDED_MODE_DMA_MAX_SIZE_BYTES.
pub const MAX_EMBEDDED: usize = 256;
const BAD: Error = Error::Device(Fault::Response);

fn payload(bytes: &[u8]) -> impl Iterator<Item = u32> + '_ {
    bytes.chunks(4).map(|src| {
        let mut data = [0xff; 4];
        data[..src.len()].copy_from_slice(src);
        u32::from_le_bytes(data)
    })
}

/// When the next command may start.
#[derive(Clone, Copy)]
struct Slot {
    /// Line control of a video stream.
    video: u32,
    /// Lines of a command stream.
    window: Option<CommandWindow>,
}

/// Coalesce descriptors in host memory. In particular a vendor page
/// unlock and its guarded writes can share a single video blanking window.
/// linux: dsi_ctrl_message_tx, dsi_ctrl_copy_and_pad_cmd.
pub(crate) struct Batch {
    words: [u32; FIFO_BYTES / 4],
    used: usize,
    last: usize,
    lp: bool,
}
impl Batch {
    pub(crate) const EMPTY: Self = Self {
        words: [0; FIFO_BYTES / 4],
        used: 0,
        last: 0,
        lp: false,
    };
    fn push(&mut self, word: u32) {
        self.words[self.used] = word;
        self.used += 1;
    }
    /// Pack validated FIFO messages only. Keep the end marker on the last
    /// header so flush can issue the batch at any descriptor boundary.
    fn append(&mut self, msg: Message<'_>, header: Header, want: u16) {
        if self.used != 0 {
            self.words[self.last] &= !(1 << 31);
        }
        if msg.read() {
            self.push(read_prefix(header.id, want));
        }
        self.lp = msg.flags.lp;
        self.last = self.used;
        self.push(embedded(header, msg.read() || msg.flags.ack));
        if header.long {
            for word in payload(msg.bytes) {
                self.push(word);
            }
        }
    }
}

impl<M: Mmio, B: DmaBuffer, F: Barrier> Controller<M, B, F> {
    /// Bytes held from incomplete FIFO batches, including embedded headers.
    pub const fn pending_bytes(&self) -> usize {
        self.batch.used * 4
    }
    fn line(&self) -> Result<Slot> {
        if !matches!(self.state, State::Running | State::Streaming) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.timing_pending {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let link = self.cfg.link;
        if self.state == State::Streaming && link.traffic != Traffic::Command {
            let m = link.mode;
            Ok(Slot {
                video: schedule(m.vtotal, m.vsync_start - m.vdisplay, self.line_offset)?,
                window: None,
            })
        } else {
            Ok(Slot {
                video: 0,
                window: self.window.filter(|_| self.state == State::Streaming),
            })
        }
    }
    fn submit(
        &mut self,
        line: Slot,
        readback: bool,
        dma: Option<(Message<'_>, Header)>,
    ) -> Result<()> {
        let old = read(&self.regs, INT_CTRL)?;
        if old & ERR != 0 {
            return Err(self.fault(old)?);
        }
        self.request_commands()?;
        let m = &self.regs;
        m.write(INT_CTRL, self.enabled | BTA | DONE);
        m.write(DMA_SCHEDULE_CTRL, line.video);
        if let Some(window) = line.window {
            // linux: dsi_ctrl_hw_22_configure_cmddma_window.
            let first = u32::from(window.line) + u32::from(self.cfg.link.mode.vdisplay);
            update(m, TRIG_CTRL, 0xf, 0xc)?;
            m.write(DMA_SCHEDULE_CTRL2, first | u32::from(window.lines) << 16);
        }
        if readback {
            m.write(RDBK_DATA_CTRL, 1);
            read(m, RDBK_DATA_CTRL)?;
            m.write(RDBK_DATA_CTRL, 0);
        }
        let (len, lp) = if let Some((msg, header)) = dma {
            let len = length(header);
            self.buffer.write_u32_le(0, embedded(header, msg.flags.ack));
            for (i, w) in payload(msg.bytes).enumerate() {
                self.buffer.write_u32_le(4 + 4 * i, w);
            }
            self.buffer.sync_for_device(0, len);
            m.write(TPG_CTRL, 0);
            m.write(DMA_FIFO_CTRL, 0x11_0000);
            if self.cfg.core == Core::V2_10 {
                update(m, VBIF_CTRL, 7, 7)?;
            }
            m.write(DMA_CMD_OFFSET, self.buffer.bus_addr().0 as u32);
            (len, msg.flags.lp)
        } else {
            let len = self.pending_bytes();
            m.write(TPG_CTRL, 0x3_0006);
            for &w in &self.batch.words[..self.batch.used] {
                m.write(TPG_CMD_DATA, w);
            }
            if len & 4 != 0 {
                m.write(TPG_CMD_DATA, 0);
            }
            self.batch.used = 0;
            (len, self.batch.lp)
        };
        m.write(COMMAND_MODE_DMA_CTRL, (1 << 28) | (u32::from(lp) << 26));
        m.write(DMA_CMD_LENGTH, len as u32);
        if dma.is_some() {
            self.barrier.fence(Fence::DmaWrite);
        }
        m.write(CMD_DMA_SW_TRIGGER, 1);
        Ok(())
    }
    async fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Slot,
        readback: bool,
        dma: Option<(Message<'_>, Header)>,
    ) -> Result<()> {
        self.submit(line, readback, dma)?;
        let fifo = dma.is_none();
        let m = &self.regs;
        let result = wait::until(h, Wait::Command, self.cfg.timeouts.command, || {
            match read(m, INT_CTRL) {
                Err(e) => Some(Err(e)),
                Ok(v) if v & ERR != 0 => Some(self.fault(v).and_then(Err)),
                Ok(v) if v & DONE != 0 => {
                    m.write(INT_CTRL, self.enabled | DONE | (v & BTA));
                    Some(Ok(()))
                }
                _ => None,
            }
        })
        .await
        .unwrap_or_else(|e| Err(e.into()));
        if result != Err(Error::Gone) && line.window.is_some() {
            // linux: dsi_ctrl_hw_22_reset_trigger_controls.
            update(m, TRIG_CTRL, 0xf, 4)?;
            m.write(DMA_SCHEDULE_CTRL2, 0);
        }
        if result != Err(Error::Gone) && fifo {
            m.write(TPG_CTRL, 0);
            m.write(TPG_DMA_FIFO_RESET, 1);
            hw::wait::delay(h, self.cfg.timeouts.fifo).await;
            m.write(TPG_DMA_FIFO_RESET, 0);
            read(m, CTRL)?;
        }
        result
    }
    fn receive(&self, msg: Message<'_>, rx: &mut [u8], done: usize, want: usize) -> Result<usize> {
        let m = &self.regs;
        let count = (read(m, RDBK_DATA_CTRL)? >> 16) as usize;
        if count < 4 || count > want + 6 {
            return Err(BAD);
        }
        // Readback data can legitimately be all ones. Recheck presence through
        // the count register before interpreting data as a packet.
        let mut window = [0; 16];
        for i in 0..count.min(16).div_ceil(4) {
            window[12 - 4 * i..16 - 4 * i]
                .copy_from_slice(&m.read(RDBK_DATA.at(i, 4)).to_be_bytes());
        }
        if (read(m, RDBK_DATA_CTRL)? >> 16) as usize != count {
            return Err(BAD);
        }
        if count <= 16 {
            let bytes = &window[16 - count..];
            let word = u32::from_le_bytes(*bytes.first_chunk::<4>().ok_or(BAD)?);
            match Response::decode(word, msg.channel, msg.kind == dsi::ty::DCS_READ) {
                Ok(Response::Short(data, n))
                    if count == 4 && done == 0 && usize::from(n) <= want =>
                {
                    let n = usize::from(n);
                    rx[..n].copy_from_slice(&data[..n]);
                    return Ok(n);
                }
                Ok(Response::Long(len)) if usize::from(len) + 6 == count => {}
                Err(dsi::Error::Ack(v)) => return Err(Error::Device(Fault::Ack(u32::from(v)))),
                _ => return Err(BAD),
            }
        }
        let n = count.checked_sub(6).ok_or(BAD)?;
        if n < done || n - done > 14 {
            return Err(BAD);
        }
        // Repeated reads return a growing prefix. Verify every overlapping
        // payload byte still visible before appending the new suffix.
        let start = n.saturating_sub(14);
        let data = &window[14 - (n - start)..14];
        if rx[start..done] != data[..done - start] {
            return Err(BAD);
        }
        rx[done..n].copy_from_slice(&data[done - start..]);
        Ok(n)
    }
    async fn readback<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
        head: Header,
        line: Slot,
        rx: &mut [u8],
    ) -> Result<usize> {
        let mut done = 0;
        loop {
            let want = next(done, rx.len());
            self.batch.append(msg, head, want as u16);
            self.send(h, line, true, None).await?;
            let n = self.receive(msg, rx, done, want)?;
            if n < want || n == rx.len() {
                return Ok(n);
            }
            done = n;
        }
    }
    /// Submit any queued non-terminal writes and wait for DMA completion.
    /// Use this before changing the stream or if the caller ends a batch
    /// early. A successful reset discards queued writes without sending.
    pub async fn flush<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let line = self.line()?;
        if self.pending_bytes() == 0 {
            return Ok(());
        }
        let old = self.state;
        enter(h, &mut self.state, State::Busy);
        let result = self.send(h, line, false, None).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() { old } else { State::Failed },
        );
        result
    }
}
impl<M: Mmio, B: DmaBuffer, F: Barrier> Dsi for Controller<M, B, F> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
        rx: &mut [u8],
    ) -> Result<usize> {
        let head = msg
            .header(rx.len())
            .map_err(|_| Error::Invalid(Invalid::Message))?;
        let len = length(head);
        if rx.len() > MAX_RX || len > MAX_EMBEDDED || len > FIFO_BYTES && len > self.buffer.len() {
            return Err(Error::Unsupported(Unsupported::Size));
        }
        let line = self.line()?;
        if self.pending_bytes() != 0
            && !can_append(
                self.pending_bytes(),
                self.batch.lp,
                head,
                msg.flags,
                msg.read(),
            )
        {
            self.flush(h).await?;
        }
        if !msg.read() && len <= FIFO_BYTES {
            self.batch.append(msg, head, 0);
            if !msg.flags.last && !msg.flags.ack && self.pending_bytes() < FIFO_BYTES {
                return Ok(0);
            }
        }
        let old = self.state;
        enter(h, &mut self.state, State::Busy);
        let result = if msg.read() {
            self.readback(h, msg, head, line, rx).await
        } else if len > FIFO_BYTES {
            self.send(h, line, false, Some((msg, head)))
                .await
                .map(|()| 0)
        } else {
            self.send(h, line, false, None).await.map(|()| 0)
        };
        enter(
            h,
            &mut self.state,
            match result {
                Ok(_) | Err(Error::Device(Fault::Response)) => old,
                _ => State::Failed,
            },
        );
        result
    }
}
