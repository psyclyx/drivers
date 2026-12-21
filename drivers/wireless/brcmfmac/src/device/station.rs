//! Bounded WLC transactions with reusable command buffers.
//! linux: `dhd_msgbuf.c` dhd_fillup_ioct_reqst, dhd_msgbuf_query_ioctl
//! and dhd_msgbuf_set_ioctl. The driver only owns the two command
//! staging buffers and ring memory. Packet DMA stays with the caller.
use super::{Buffer, Completion, Device, Packet, Poll, Power, Ring};
use crate::{
    Command, Fault, Invalid, Result, Wait,
    wire::wl::{Request, code},
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Segment, Sleep, wait::Paced};

/// Maximum input bytes, DHD_IOCTL_REQ_PKTBUFSZ minus the control item.
pub const MAX_REQUEST: usize = 2048 - 40;
/// WLC_IOCTL_MAXLEN for this ABI.
pub const MAX_RESPONSE: usize = 8192;
pub mod apf;
pub mod art;
mod config;
pub mod ftm;
mod interface;
mod mlo;
pub mod nan;
mod offload;
pub mod p2p;
pub mod pfn;
mod signal;
pub mod twt;
mod vif;
pub use config::{PowerSave, Versions, WlcVersion};
pub use signal::Lpas;

const COOKIE: u64 = u64::MAX;

#[derive(Clone, Copy)]
struct Pending {
    epoch: u64,
    transaction: u16,
    command: Command,
    requested: usize,
    ack: i16,
}
// A higher-level service can retain just this ticket and its decoder
// across a cancelled control-ring wait. Ownership includes the command
// DMA buffers as well as firmware generation and transaction number.
struct Ticket {
    owner: vif::Owner,
    interface: u8,
    transaction: Option<u16>,
}

/// Persistent command state for a single radio. Keep both buffers
/// mapped until outstanding transactions have drained or PCI DMA
/// has been isolated. The response slot is reserved while posted.
pub struct Control<D> {
    input: D,
    response: D,
    pending: Option<Pending>,
}
impl<D: DmaBuffer> Control<D> {
    /// Supply independent command and response DMA buffers. To support
    /// the full interface allocate [`MAX_REQUEST`] and [`MAX_RESPONSE`].
    pub const fn new(input: D, response: D) -> Self {
        Self {
            input,
            response,
            pending: None,
        }
    }
    /// A command awaits a response, possibly after cancellation.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Discard a cancelled transaction after this radio has stopped
    /// or its DMA has been isolated. Call before restarting firmware.
    /// Clear both command buffers before reusing them.
    pub fn reset_stopped<M: Mmio, B: DmaBuffer>(&mut self, radio: &Device<'_, M, B>) -> Result<()> {
        if radio.ctrl.state != crate::State::Stopped
            || self.pending.is_some_and(|p| p.epoch != radio.ctrl.epoch)
        {
            return Err(Invalid::State.into());
        }
        self.pending = None;
        for dma in [&mut self.input, &mut self.response] {
            dma.zero(0, dma.len());
            dma.sync_for_device(0, dma.len());
        }
        Ok(())
    }
    /// Recover both buffers. This consumes the state used to resume
    /// interrupted commands. Use only after quiescing the device.
    pub fn into_buffers(self) -> (D, D) {
        (self.input, self.response)
    }
    /// Bind for one or more commands to an interface. While a command
    /// is outstanding the session owns the control completion ring.
    /// The callback handles unrelated events, flow transitions and
    /// mailbox records synchronously. The session denies device sleep
    /// requests until its outstanding command is drained.
    pub fn session<'c, 'a, M, B, H: ?Sized, N: FnMut(Completion)>(
        &'c mut self,
        radio: &'c mut Device<'a, M, B>,
        h: &'c H,
        interface: u8,
        notify: N,
    ) -> Session<'c, 'a, M, B, D, H, N> {
        Session {
            radio,
            control: self,
            h,
            interface,
            bss: 0,
            notify,
        }
    }
}
impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    // Any posted slot may receive the next asynchronous confirmation.
    // Reserve the 72-byte envelope, vendor trailer and RX headroom.
    fn require_event(&self, payload: u16) -> Result<()> {
        if self.posted(Buffer::Event) == 0 {
            return Err(Invalid::Busy.into());
        }
        let bytes = u32::from(self.active()?.shared.rx_offset) + 74 + u32::from(payload);
        if self.slots.iter().any(|s| {
            matches!(s.packet(),
                Some(Packet::Posted{buffer:Buffer::Event,segment,..}) if segment.len<bytes
            )
        }) {
            return Err(Invalid::Dma.into());
        }
        Ok(())
    }
}
/// Temporary borrow of a single radio's command path.
pub struct Session<'c, 'a, M, B, D, H: ?Sized, N> {
    radio: &'c mut Device<'a, M, B>,
    control: &'c mut Control<D>,
    h: &'c H,
    interface: u8,
    bss: u32,
    notify: N,
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    // A ring-full error between posting the response and issuing the
    // command must leave the response slot available for the next try.
    fn post(&mut self, buffer: Segment) -> Result<()> {
        let r = &mut *self.radio;
        let matches = |(_, p)| {
            p == Packet::Posted {
                buffer: Buffer::Response,
                segment: buffer,
                cookie: COOKIE,
            }
        };
        match r.posted(Buffer::Response) {
            0 => {
                self.control
                    .response
                    .sync_for_device(0, buffer.len as usize);
                r.post(self.h, Buffer::Response, buffer, COOKIE)?;
                Ok(())
            }
            1 if r.outstanding().any(matches) => Ok(()),
            _ => Err(Invalid::Busy.into()),
        }
    }
    fn clear(&mut self, len: usize) {
        if len != 0 {
            self.control.input.zero(0, len);
            self.control.input.sync_for_device(0, len);
        }
    }
    /// Start a command, reserving both mappings until [`Self::finish`]
    /// or shutdown. Output capacity excludes iovar names and arguments.
    /// As in DHD, extend short queries with zeros up to the input limit.
    pub fn begin(&mut self, request: Request<'_>, capacity: usize) -> Result<u16> {
        if self.radio.command().is_some()
            || self.control.pending.is_some()
            || self.radio.direct.pending()
        {
            return Err(Invalid::Busy.into());
        }
        self.radio.interface(self.interface)?;
        let response = &self.control.response;
        let available = response.len().min(MAX_RESPONSE);
        let len = request.serialize(MAX_REQUEST, |_, _| {})?;
        let output = len.max(capacity);
        let input = output.min(MAX_REQUEST);
        if available == 0 || output > available || input > self.control.input.len() {
            return Err(Invalid::Dma.into());
        }
        let command = Command {
            code: request.code(),
            interface: self.interface,
            input: Segment::new(self.control.input.bus_addr(), input as u32),
            output: output as u16,
        };
        let buffer = Segment::new(response.bus_addr(), available as u32);
        if input != 0 {
            self.radio.segment(command.input)?;
            self.radio.segment(buffer)?;
            let left = command.input.addr.0;
            let right = buffer.addr.0;
            if left <= right + (available as u64 - 1) && right <= left + (input as u64 - 1) {
                return Err(Invalid::Dma.into());
            }
        }
        self.post(buffer)?;
        let dma = &mut self.control.input;
        request.serialize(input, |at, data| dma.write_bytes(at, data))?;
        if input != 0 {
            if input > len {
                dma.zero(len, input - len);
            }
            dma.sync_for_device(0, input);
        }
        let transaction = match self.radio.ioctl(self.h, command) {
            Ok(id) => id,
            Err(e) => {
                self.clear(input);
                return Err(e);
            }
        };
        self.control.pending = Some(Pending {
            epoch: self.radio.ctrl.epoch,
            transaction,
            command,
            requested: capacity,
            ack: 0,
        });
        Ok(transaction)
    }
    fn complete(&mut self, p: Pending, status: i16, length: u16, out: &mut [u8]) -> Result<usize> {
        self.control.pending = None;
        self.clear(p.command.input.len as usize);
        let response = &self.control.response;
        let len = usize::from(length);
        if len != 0 {
            response.sync_for_cpu(0, len);
        }
        if status != 0 || p.ack != 0 {
            return Err(Fault::Command {
                code: p.command.code,
                status: if status != 0 { status } else { p.ack },
            }
            .into());
        }
        let copied = len.min(p.requested);
        if copied != 0 {
            response.read_bytes(0, &mut out[..copied]);
        }
        Ok(copied)
    }
    /// Wait for command completion and copy the requested prefix of the
    /// result. Call again on the same radio after a cancellation or
    /// timeout. Do not consume control completions elsewhere in between.
    pub async fn finish(&mut self, out: &mut [u8]) -> Result<usize> {
        let mut p = self.control.pending.ok_or(Invalid::State)?;
        if self.radio.ctrl.epoch != p.epoch
            || self.interface != p.command.interface
            || !matches!(self.radio.command(), Some((command,id,_)) if command==p.command && id==p.transaction)
        {
            return Err(Invalid::State.into());
        }
        if out.len() < p.requested {
            return Err(Invalid::Command.into());
        }
        let mut wait = Paced::start(self.h, Wait::Ioctl, self.radio.ctrl.cfg.timeouts.ioctl);
        loop {
            let mail = self.radio.take_mailbox()?;
            if !mail.is_empty() {
                (self.notify)(Completion::Mailbox(mail));
            }
            if self.radio.power() == Power::Requested {
                self.radio.answer_sleep(self.h, false).await?;
            }
            match self.radio.poll(self.h, Ring::Control)? {
                Poll::Item(Completion::Ack {
                    transaction,
                    status,
                }) if transaction == p.transaction => {
                    p.ack = status;
                    self.control.pending = Some(p);
                }
                Poll::Item(Completion::Reply {
                    transaction,
                    status,
                    length,
                    cookie: COOKIE,
                }) if transaction == p.transaction => {
                    wait.ready(());
                    return self.complete(p, status, length, out);
                }
                Poll::Item(c) => (self.notify)(c),
                Poll::Pending | Poll::Empty => {}
            }
            self.radio.ctrl.presence()?;
            wait.not_yet_unread().await?;
        }
    }
    fn issue(&mut self, request: Request<'_>, output: usize) -> Result<Ticket> {
        let transaction = self.begin(request, output)?;
        Ok(Ticket {
            owner: vif::Owner::new(self.radio, self.control),
            interface: self.interface,
            transaction: Some(transaction),
        })
    }
    async fn resolve(&mut self, ticket: &mut Ticket, out: &mut [u8]) -> Result<usize> {
        let tx = ticket.transaction.ok_or(Invalid::State)?;
        if self.bss != 0
            || self.interface != ticket.interface
            || ticket.owner != vif::Owner::new(self.radio, self.control)
            || self.control.pending.is_none_or(|p| p.transaction != tx)
        {
            return Err(Invalid::State.into());
        }
        let result = self.finish(out).await;
        if !self.control.pending() {
            ticket.transaction = None;
        }
        result
    }
    /// Issue one command and copy up to `out.len()` response bytes.
    /// Returns the number copied. On a transport timeout call
    /// [`Self::finish`] to drain the response or stop the radio.
    pub async fn command(&mut self, request: Request<'_>, out: &mut [u8]) -> Result<usize> {
        self.begin(request, out.len())?;
        self.finish(out).await
    }
    /// Submit a setter without copying response data.
    pub async fn set(&mut self, request: Request<'_>) -> Result<()> {
        self.command(request, &mut []).await?;
        Ok(())
    }
    /// Read a fixed-size prefix. Return an error on a short response.
    pub async fn read<const L: usize>(&mut self, request: Request<'_>) -> Result<[u8; L]> {
        let mut bytes = [0; L];
        if self.command(request, &mut bytes).await? != L {
            return Err(Fault::Response {
                code: request.code(),
            }
            .into());
        }
        Ok(bytes)
    }
    /// Get a little-endian iovar.
    pub async fn get_u32(&mut self, name: &str) -> Result<u32> {
        Ok(u32::from_le_bytes(
            self.read(Request::get(name, &[])).await?,
        ))
    }
    /// Set a little-endian iovar.
    pub async fn set_u32(&mut self, name: &str, value: u32) -> Result<()> {
        self.set(Request::set(name, &value.to_le_bytes())).await
    }
    /// Query the `cap` list and retain the firmware's offload support
    /// on this radio until reset. Supply room for a NUL terminator.
    /// On cancellation, drain with [`Self::finish`] and pass its bytes
    /// to [`Device::record_offloads`] before resuming data service.
    pub async fn discover_offloads(&mut self, out: &mut [u8]) -> Result<crate::Offloads> {
        let n = self.command(Request::get("cap", &[]), out).await?;
        self.radio.record_offloads(&out[..n])
    }
    /// Firmware interface version reported by WLC_GET_VERSION.
    pub async fn version(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(
            self.read(Request::direct(code::GET_VERSION, &[])).await?,
        ))
    }
}
