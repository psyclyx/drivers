//! Ordered HOST2RISC doorbells and direct versus queued transport.
//! See mfc_core_hw_reg_api.c and mfc_core_nal_q.c.
use crate::{
    Command, Completion, Controller, Error, Features, Id, Invalid, Request, Result, State, Token,
    Wait, ctrl::read, params::need, regs as r, session::Pending, submit::Program, wire,
};
use hw::{Barrier, Diag, Fence, Field, Mmio, Sleep, lifecycle::enter, wait};
use video::Memory;

fn kick<B: Barrier + ?Sized>(m: &impl Mmio, b: &B, command: Command, flush: bool) {
    if command != Command::StopQueue {
        m.write(r::RISC2HOST_CMD, 0);
    }
    m.write(r::HOST2RISC_CMD, command.word(flush));
    b.fence(Fence::DmaWrite);
    m.write(r::HOST2RISC_INT, 1);
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    fn ready_bit(&self, command: Command) -> Option<u32> {
        if command == Command::Abort {
            return None;
        }
        if command == Command::StopQueue {
            return self.features.contains(Features::WAIT_QUEUE).then_some(1);
        }
        self.features.contains(Features::WAIT_READY).then_some(0)
    }

    fn check_ready(&self, command: Command) -> Result<()> {
        // A pending interrupt owns the result bank. Never clear it on
        // behalf of an unrelated request.
        if command != Command::StopQueue && read(&self.regs, r::RISC2HOST_INT)? != 0 {
            return Err(Invalid::Busy.into());
        }
        if let Some(bit) = self.ready_bit(command)
            && read(&self.regs, r::FIRMWARE_STATUS_INFO)? & (1 << bit) == 0
        {
            return Err(Invalid::NotReady.into());
        }
        Ok(())
    }
    async fn ready<H: Diag + Sleep + ?Sized>(&mut self, h: &H, command: Command) -> Result<()> {
        if let Some(bit) = self.ready_bit(command) {
            let what = if bit == 0 {
                Wait::Ready
            } else {
                Wait::QueueReady
            };
            let result = wait::bit(
                h,
                what,
                &self.regs,
                r::FIRMWARE_STATUS_INFO,
                Field::bit(bit),
                true,
                self.config.timeouts.bus,
            )
            .await;
            result.map_err(|e| self.fail(h, e.into()))?;
        }
        Ok(())
    }

    #[inline]
    fn issue<B: Barrier + ?Sized>(&mut self, b: &B, p: Pending, flush: bool) -> Token {
        self.direct = Some(p);
        self.result = None;
        self.serial = p.token.0;
        kick(&self.regs, b, p.command, flush);
        p.token
    }

    fn post_direct<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
        flush: bool,
    ) -> Result<Token> {
        self.idle()?;
        let index = self.index(id)?;
        let command = request.command();
        let job = Pending::new(self.token()?, Some(id), command);
        let req = self
            .instance(id)?
            .prepare(job, request, self.features, None)?;
        self.check_ready(command)?;
        let program = Program {
            features: self.features,
            timeout: wire::frame_timeout(self.frequency)?,
            tuning: self.config.tuning,
            route: self.route.as_ref(),
        };
        let inst = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        inst.program(&self.regs, &program, &req)?;
        // Several parameter registers are read-modify-write and may
        // legitimately be all ones. Probe a fixed-width status register.
        read(&self.regs, r::RISC2HOST_INT)?;
        inst.publish(h, req.job)?;
        Ok(self.issue(h, req.job, flush))
    }
    #[inline]
    fn posted<H: Diag + ?Sized>(&mut self, h: &H, r: Result<Token>) -> Result<Token> {
        r.map_err(|e| {
            if matches!(e, Error::Gone | Error::Device(_)) {
                self.fail(h, e)
            } else {
                e
            }
        })
    }

    /// Submit a validated direct command without waiting. The caller can
    /// use [`Self::wait`] or feed the interrupt bottom half.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
    ) -> Result<Token> {
        self.submit_with_flush(h, id, request, false)
    }
    /// Select the firmware's cache-flush-after-command bit.
    pub fn submit_with_flush<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
        flush: bool,
    ) -> Result<Token> {
        let r = self.post_direct(h, id, request, flush);
        self.posted(h, r)
    }

    /// Borrow the published input range of a direct encode request for
    /// an upstream GDC or display writer. This is a hardware-coordinated
    /// path. Arm the codec before starting the producer. Quiesce the
    /// producer before releasing this borrow and collecting completion.
    /// Both engines must use compatible mappings and cache attributes.
    /// No CPU access to the in-flight frame is permitted.
    #[inline]
    pub fn producer_input(&mut self, token: Token) -> Result<hw::dma::View<'_, D>>
    where
        D: hw::DmaBuffer,
    {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running => (),
            _ => return Err(Invalid::State.into()),
        }
        let p = self
            .direct
            .filter(|p| p.token == token && p.command == Command::Frame)
            .ok_or(Invalid::Job)?;
        let instance = self.instance_mut(p.id.ok_or(Invalid::Session)?)?;
        if instance.setup.feed() == crate::Feed::Memory {
            return Err(Invalid::Job.into());
        }
        instance
            .input
            .device_view(p.input.ok_or(Invalid::Job)?)
            .map_err(|e| Invalid::Video(e).into())
    }

    /// Submit and wait for one direct transaction. Nonfatal firmware
    /// rejections are returned in [`Completion::status`] and [`Completion::reason`].
    pub async fn execute<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
    ) -> Result<Completion> {
        let token = match self.submit(h, id, request) {
            Err(Error::Invalid(Invalid::NotReady)) => {
                self.ready(h, request.command()).await?;
                self.submit(h, id, request)?
            }
            r => r?,
        };
        self.wait(h, token).await
    }

    pub(crate) async fn core_command<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: Command,
    ) -> Result<Completion> {
        self.ready(h, command).await?;
        self.check_ready(command)?;
        let p = Pending::new(self.token()?, None, command);
        let t = self.issue(h, p, false);
        self.wait(h, t).await
    }

    /// Flush the firmware cache while no jobs are active.
    pub async fn flush_cache<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.idle()?;
        self.core_command(h, Command::FlushCache)
            .await
            .map_err(|e| self.fail(h, e))?;
        Ok(())
    }

    /// Switch the idle direct interface to NAL rings. Queue start
    /// has no direct completion IRQ. Firmware may supply a ready bit.
    pub async fn start_queue<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.idle()?;
        if self.secure.is_some() {
            return Err(crate::Unsupported::Direct.into());
        }
        need(self.features, Features::NAL_QUEUE)?;
        if self.engine.is_none() {
            return Err(Invalid::Ring.into());
        }
        self.ready(h, Command::StartQueue).await?;
        self.check_ready(Command::StartQueue)
            .map_err(|e| self.fail(h, e))?;
        let engine = self.engine.as_mut().ok_or(Invalid::Ring)?;
        engine.start(h, &self.regs);
        self.result = None;
        self.cancelled = 0;
        kick(&self.regs, h, Command::StartQueue, false);
        enter(h, &mut self.state, State::Queue);
        self.ready(h, Command::StopQueue).await?;
        read(&self.regs, r::RISC2HOST_INT).map_err(|e| self.fail(h, e))?;
        Ok(())
    }

    fn post_queued<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
    ) -> Result<Token> {
        match self.state {
            State::Queue => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let p = Pending::new(self.token()?, Some(id), request.command());
        let e = self.engine.as_ref().ok_or(Invalid::Ring)?;
        let count = e.counts.posted;
        let req = self
            .instance(id)?
            .prepare(p, request, self.features, Some(count))?;
        e.room(&self.regs)?;
        self.instance_mut(id)?.publish(h, req.job)?;
        self.engine
            .as_mut()
            .ok_or(Invalid::Ring)?
            .post(h, &self.regs, &req)?;
        self.serial = p.token.0;
        Ok(p.token)
    }
    /// Submit one queued frame. Consume completions with [`Self::poll`]
    /// or [`Self::wait_next`]. Different contexts may finish out of order.
    #[inline]
    pub fn enqueue<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: Id,
        request: Request<'_>,
    ) -> Result<Token> {
        let r = self.post_queued(h, id, request);
        self.posted(h, r)
    }
    /// Ask firmware to leave queue mode. Completed frames remain
    /// available through [`Self::wait_next`] before the stop response.
    /// Unexecuted requests become staged when STOP_QUEUE is acknowledged.
    pub fn request_stop_queue<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Token> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Queue {
            return Err(Invalid::State.into());
        }
        let p = Pending::new(self.token()?, None, Command::StopQueue);
        if let Err(e) = self.check_ready(p.command) {
            return self.posted(h, Err(e));
        }
        enter(h, &mut self.state, State::QueueStopping);
        Ok(self.issue(h, p, false))
    }
    /// Return to direct commands, consuming residual replies. Read
    /// [`Self::cancelled`] for the number of unexecuted requests.
    pub async fn stop_queue<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let t = match self.request_stop_queue(h) {
            Err(Error::Invalid(Invalid::NotReady)) => {
                self.ready(h, Command::StopQueue).await?;
                self.request_stop_queue(h)?
            }
            r => r?,
        };
        self.wait(h, t).await?;
        Ok(())
    }
}
