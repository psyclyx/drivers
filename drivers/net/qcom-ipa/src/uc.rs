//! Microcontroller handshake and commands. The caller pins all indirect
//! argument memory until the reply or a completed hardware reset.
//! linux: ipa3_uc_send_cmd_64b_param and ipa3_uc_response_hdlr.
use crate::{Controller, Fault, Invalid, Pipe, Result, Unsupported, Wait, regs::uc};
use hw::{
    Barrier, Fence, Hal, Mmio,
    wait::{Paced, delay},
};
/// Shared-memory interface supported by IPA 4.11 and 5.5.
pub const VERSION: u16 = 0x2000;
/// Asynchronous firmware notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Event opcode.
    pub opcode: u8,
    /// Event data.
    pub data: u32,
}

/// Firmware response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response {
    /// Response opcode.
    pub opcode: u8,
    /// Response parameter.
    pub data: u32,
    /// Hardware interface version.
    pub version: u16,
}

/// Firmware state at the time of inspection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Health {
    /// Hardware state.
    pub state: u8,
    /// Firmware warning count.
    pub warnings: u8,
    /// First bus error address.
    pub address: u32,
    /// Hardware interface version.
    pub version: u16,
    /// Last response opcode in shared memory, whether or not it was delivered.
    pub response: u8,
    /// Parameter of that response.
    pub reply: u32,
    /// Last event opcode in shared memory.
    pub event: u8,
    /// Parameter of that event.
    pub data: u32,
}

/// One bounded firmware request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Feature and command.
    pub opcode: u8,
    /// Immediate argument or DMA address.
    pub argument: u64,
}

impl Request {
    /// Update firmware flags.
    pub const fn flags(value: u32) -> Self {
        Self {
            opcode: 1,
            argument: value as u64,
        }
    }
    /// Enter or leave a clock gate.
    pub const fn gate(enable: bool) -> Self {
        Self {
            opcode: if enable { 5 } else { 6 },
            argument: 0,
        }
    }
    /// Verify emptiness of an assigned GSI channel.
    pub const fn empty(pipe: Pipe) -> Self {
        Self {
            opcode: 10,
            argument: ((pipe.channel as u64) << 8) | pipe.ee() as u64,
        }
    }
    /// Enable flow monitoring on an IPA producer.
    pub const fn flow(channel: u8, threshold: u16) -> Self {
        Self {
            opcode: 13,
            argument: channel as u64 | ((threshold as u64) << 16),
        }
    }
    /// Disable flow monitoring.
    pub const fn stop_flow() -> Self {
        Self {
            opcode: 15,
            argument: 0,
        }
    }
    /// Enable head-of-line blocking detection or stop it.
    pub const fn monitor(period: Option<u32>) -> Self {
        match period {
            Some(p) => Self {
                opcode: 17,
                argument: p as u64,
            },
            None => Self {
                opcode: 20,
                argument: 0,
            },
        }
    }
    /// Add a peripheral to head-of-line blocking detection.
    pub const fn add(pipe: Pipe, actions: u8, samples: u8) -> Self {
        Self {
            opcode: 18,
            argument: pipe.channel as u64
                | ((pipe.ee() as u64) << 8)
                | ((actions as u64) << 16)
                | ((samples as u64) << 24),
        }
    }
    /// Remove a peripheral from head-of-line blocking detection.
    pub const fn remove(pipe: Pipe) -> Self {
        Self {
            opcode: 19,
            argument: pipe.channel as u64 | ((pipe.ee() as u64) << 8),
        }
    }
}
/// Single outstanding command, preserved across cancellation.
#[derive(Debug, Default)]
pub(crate) struct Control {
    /// INIT_COMPLETED arrived, whatever the interface version.
    loaded: bool,
    /// Commands are possible as well.
    ready: bool,
    request: Option<Request>,
    reply: Option<Response>,
}
impl Control {
    pub(crate) const fn pending(&self) -> bool {
        self.request.is_some()
    }
    pub(crate) fn receive(&mut self, r: Response) -> Result<()> {
        if r.opcode == 1 {
            self.loaded = true;
            if r.version != VERSION {
                return Err(Unsupported::Firmware.into());
            }
            if self.pending() {
                return Err(Fault::Reply(r.data).into());
            }
            self.ready = true;
            return Ok(());
        }
        if r.opcode != 2
            || self.request.is_none_or(|req| req.opcode != r.data as u8)
            || self.reply.is_some()
        {
            return Err(Fault::Reply(r.data).into());
        }
        self.reply = Some(r);
        Ok(())
    }
    fn take(&mut self) -> Option<Result<u16>> {
        let r = self.reply.take()?;
        self.request = None;
        let status = (r.data >> 8) as u8;
        Some(if status == 0 {
            Ok((r.data >> 16) as u16)
        } else {
            Err(Fault::Status(status).into())
        })
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Snapshot the microcontroller health fields.
    pub fn health(&self) -> Result<Health> {
        let area = self.sram.window(self.control_base()?);
        let health = Health {
            state: area.read(uc::HW_STATE),
            warnings: area.read(uc::WARNINGS),
            address: area.read(uc::ADDRESS),
            version: area.read(uc::VERSION),
            response: area.read(uc::RESPONSE),
            reply: area.read(uc::REPLY),
            event: area.read(uc::EVENT),
            data: area.read(uc::DATA),
        };
        self.alive()?;
        Ok(health)
    }
    /// Firmware sent INIT_COMPLETED or was adopted. A restarted modem must not
    /// load it again. This holds for unknown interface versions too, which only
    /// rule out commands.
    /// linux: ipa3_uc_loaded_check.
    pub const fn uc_loaded(&self) -> bool {
        self.control.loaded
    }
    /// Firmware with a supported interface sent INIT_COMPLETED or was adopted
    /// with an existing lease.
    pub const fn uc_ready(&self) -> bool {
        self.control.ready
    }
    /// Adopt an already initialized and idle interface after the previous
    /// owner explicitly relinquishes the interrupt and command slots. With an
    /// unknown interface version this fails, but [`Self::uc_loaded`] tells
    /// whether firmware runs, which its last response shows.
    pub fn adopt_uc(&mut self) -> Result<()> {
        if self.control.pending() {
            return Err(Invalid::Busy.into());
        }
        let health = self.health()?;
        if health.version != VERSION {
            self.control.loaded |= matches!(health.response, 1 | 2);
            return Err(Unsupported::Firmware.into());
        }
        self.control.loaded = true;
        self.control.ready = true;
        Ok(())
    }
    /// Await the firmware ownership interrupt, also retaining unrelated events.
    pub async fn wait_uc(&mut self, h: &impl Hal) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Handoff, self.config.timeouts.handoff);
        loop {
            if self.control.ready {
                return wait.ready(Ok(()));
            }
            let irq = self.service(h)?;
            if !self.control.ready {
                wait.not_yet(irq.causes.0).await?;
            }
        }
    }
    /// Pending request including any delivered but unconsumed completion.
    pub const fn uc_pending(&self) -> Option<Request> {
        self.control.request
    }
    fn notify(&self, b: &impl Barrier, req: Request) -> Result<()> {
        let area = self.sram.window(self.control_base()?);
        area.write(uc::PARAMETER, req.argument as u32);
        area.write(uc::PARAMETER_HI, (req.argument >> 32) as u32);
        area.write(uc::COMMAND, req.opcode);
        area.write(uc::RESPONSE, 0);
        area.write(uc::REPLY, 0);
        b.fence(Fence::DmaWrite);
        self.m.write(self.row().IPA_IRQ_UC, 1);
        self.alive()
    }
    /// Begin a command. Non-posted failure requires a fresh request. On
    /// removal, retain DMA until a confirmed device reset.
    pub fn submit_uc(&mut self, b: &impl Barrier, req: Request) -> Result<()> {
        if !self.uc_ready() || matches!(req.opcode, 0 | 4) {
            return Err(Invalid::State.into());
        }
        if self.control.pending() {
            return Err(Invalid::Busy.into());
        }
        self.alive()?;
        self.control.request = Some(req);
        self.notify(b, req)
    }
    /// Consume one delivered completion without touching hardware.
    pub fn poll_uc(&mut self) -> Option<Result<u16>> {
        self.control.take()
    }
    /// Finish a pending operation. A timeout leaves the request recoverable.
    pub async fn finish_uc(&mut self, h: &impl Hal) -> Result<u16> {
        if !self.control.pending() {
            return Err(Invalid::State.into());
        }
        let mut wait = Paced::start(h, Wait::Command, self.config.timeouts.command);
        loop {
            if let Some(r) = self.poll_uc() {
                return wait.ready(r);
            }
            let irq = self.service(h)?;
            if self.control.reply.is_none() {
                wait.not_yet(irq.causes.0).await?;
            }
        }
    }
    /// Start and await one request or resume an identical pending command.
    pub async fn request_uc(&mut self, h: &impl Hal, req: Request) -> Result<u16> {
        if let Some(pending) = self.uc_pending() {
            if pending != req {
                return Err(Invalid::Busy.into());
            }
        } else {
            self.submit_uc(h, req)?;
        }
        self.finish_uc(h).await
    }
    /// Check a channel, retrying only the explicit channel-not-empty status.
    pub async fn channel_empty(&mut self, h: &impl Hal, id: u8) -> Result<()> {
        let req = Request::empty(self.config.pipe(id)?);
        let mut retries = self.config.retries.empty;
        loop {
            match self.request_uc(h, req).await {
                Err(crate::Error::Device(Fault::Status(8))) if retries > 0 => {
                    retries -= 1;
                    delay(h, self.config.timeouts.empty).await;
                }
                other => return other.map(|_| ()),
            }
        }
    }
    /// Final crash notification. The microcontroller does not reply and
    /// requires a minimum hold before system reset.
    pub async fn notify_fatal(&mut self, h: &impl Hal) -> Result<()> {
        if !self.uc_ready() || self.control.pending() {
            return Err(Invalid::State.into());
        }
        self.control.ready = false;
        self.notify(
            h,
            Request {
                opcode: 4,
                argument: 0,
            },
        )?;
        delay(h, self.config.timeouts.settle).await;
        self.alive()
    }
}
