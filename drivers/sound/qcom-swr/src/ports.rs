//! Data port and frame transitions. linux: swr-mstr-ctrl.c
//! swrm_copy_data_port_config, swrm_disable_ports,
//! swrm_slvdev_datapath_control and swrm_switch_frame_shape.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Unsupported, Wait, regs, wire::port_control,
};
use hw::{
    Diag, Field, Mmio, Sleep,
    lifecycle::enter,
    wait::{self, Paced},
};
use soundwire::{
    Bank, Endpoint, Manager, Number, Port, Protocol, Schedule,
    wire::{BROADCAST, Field as Dp},
};

#[derive(Clone, Copy)]
pub(crate) struct Active {
    assignment: u64,
    device: Number,
    port: Port,
    channels: u8,
    word: Option<u8>,
    prepare: bool,
}
const fn mask(port: Port) -> u16 {
    1 << (port.get() - 1)
}
fn prior(live: &[Option<Active>], device: Number, port: Port) -> Option<Active> {
    live.iter()
        .flatten()
        .find(|a| a.device == device && a.port == port)
        .copied()
}
fn desired(s: Schedule<'_>, a: Active) -> u8 {
    s.peripherals()
        .find_map(|(n, e, _)| (a.device == n && a.port == e.port).then_some(e.channels))
        .unwrap_or(0)
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    fn validate(&mut self, s: Schedule<'_>) -> Result<()> {
        self.running()?;
        let caps = self.caps()?;
        self.cfg
            .clock
            .control(s.clock_hz(), s.frame(), regs::FrameControl(0))?;
        if s.peripherals().count() > N {
            return Err(Error::Invalid(Invalid::Slots));
        }
        for (e, _, protocol) in s.managers() {
            let n = e.port.get();
            if n > caps.ports
                || e.timing
                    .lane
                    .is_some_and(|lane| caps.lanes != 0 && lane >= caps.lanes)
            {
                return Err(Error::Invalid(Invalid::Port));
            }
            if protocol == Protocol::Pcm && n > 6 && !caps.version.environment() {
                return Err(Error::Unsupported(Unsupported::Pcm));
            }
            let bit = mask(e.port);
            if self.managers & bit != 0
                && ((self.pcm & bit != 0) != (protocol == Protocol::Pcm)
                    || self.words[usize::from(n - 1)] != e.timing.word)
            {
                return Err(Error::Invalid(Invalid::Channel));
            }
        }
        for (device, e, prepare) in s.peripherals() {
            if device.get() > caps.devices {
                return Err(Error::Invalid(Invalid::Peripheral));
            }
            if let Some(old) = prior(&self.live, device, e.port)
                && (old.word != e.timing.word || old.prepare != prepare)
            {
                return Err(Error::Invalid(Invalid::Channel));
            }
        }
        for (device, _, _) in s.peripherals() {
            self.attached(device)?;
        }
        for i in 0..N {
            if let Some(old) = self.live[i] {
                if self.assignments.get(old.device) != old.assignment {
                    return Err(Error::Device(Fault::Detached(old.device.get())));
                }
                self.attached(old.device)?;
            }
        }
        Ok(())
    }
    fn program_manager(&self, e: Endpoint, bank: Bank, word: bool) -> Result<()> {
        let p = e.port;
        let t = e.timing;
        let reg = |base| regs::banked(base, p, bank);
        self.io.write(
            regs::banked(regs::DP_PORT_CTRL_BANK, p, bank),
            port_control(e)?,
        );
        let interval = t.interval_code().ok_or(Error::Invalid(Invalid::Port))?;
        self.io
            .write(reg(regs::DP_SAMPLECTRL2_BANK), u32::from(interval >> 8));
        if let Some(lane) = t.lane {
            self.io
                .write(reg(regs::DP_PORT_CTRL_2_BANK), u32::from(lane));
        }
        if word && let Some(bits) = t.word {
            self.io
                .write(regs::port(regs::DP_BLOCK_CTRL_1, p), u32::from(bits - 1));
        }
        if let Some(group) = t.group {
            self.io
                .write(reg(regs::DP_BLOCK_CTRL2_BANK), u32::from(group));
        }
        // The controller places STOP in the high nibble. DPN_HCTRL
        // places START there on the peripheral.
        let horizontal = t
            .horizontal
            .map_or(0xf0, |bounds| bounds.stop << 4 | bounds.start);
        self.io
            .write(reg(regs::DP_PORT_HCTRL_BANK), u32::from(horizontal));
        if let Some(packed) = t.packing {
            self.io
                .write(reg(regs::DP_BLOCK_CTRL3_BANK), u32::from(packed));
        }
        Ok(())
    }
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        n: Number,
        p: Port,
        from: u8,
        to: u8,
    ) -> Result<()> {
        if from == to {
            return Ok(());
        }
        self.write_byte(h, n.get(), p.prepare(), to).await?;
        let mut wait = Paced::start(h, Wait::Port, self.cfg.timeouts.prepare);
        loop {
            let status = self.read_byte(h, n, p.status()).await?;
            if status & (from ^ to) == 0 {
                return wait.ready(Ok(()));
            }
            wait.not_yet(status).await?;
        }
    }
    fn pcm_ports(&self, old: u16, new: u16) -> Result<()> {
        let changes = old ^ new;
        let second = self.caps()?.version.environment();
        for i in 0u8..14 {
            let bit = 1 << i;
            if changes & bit != 0 {
                self.io.write(
                    regs::DP_PCM_PORT_CTRL.at(usize::from(i), 0x100),
                    match new & bit != 0 {
                        false => 0,
                        true if second => 3,
                        true => 1,
                    },
                );
            }
        }
        // Revision 2.x keeps the value of the start.
        if !second && (old == 0) != (new == 0) {
            self.io
                .write(regs::COMP_FEATURE_CFG, if new == 0 { 6 } else { 0x1e });
        }
        Ok(())
    }
    async fn stage<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Schedule<'_>,
        bank: Bank,
        first: bool,
    ) -> Result<()> {
        // Disable removed ports in the target bank without disturbing the
        // active bank. Mirror the same operation after switching.
        for i in 0..N {
            if let Some(old) = self.live[i]
                && desired(s, old) == 0
            {
                self.write_byte(
                    h,
                    old.device.get(),
                    old.port.register(bank, Dp::Channels),
                    0,
                )
                .await?;
            }
        }
        for (device, e, prepare) in s.peripherals() {
            let old = prior(&self.live, device, e.port);
            for (reg, value) in e.writes(bank, first && old.is_none()) {
                self.write_byte(h, device.get(), reg, value).await?;
            }
            if first && prepare {
                let previous = old.map_or(0, |a| a.channels);
                self.prepare(h, device, e.port, previous, previous | e.channels)
                    .await?;
            }
        }
        let mut removed = self.managers;
        for (e, _, _) in s.managers() {
            let bit = mask(e.port);
            self.program_manager(e, bank, first && self.managers & bit == 0)?;
            removed &= !bit;
        }
        for i in 0u8..14 {
            if removed & (1 << i) != 0 {
                let control = regs::DP_PORT_CTRL_BANK
                    .at(usize::from(i), 0x100)
                    .at(bank as usize, 0x40);
                self.io.write(control, regs::PortControl(0));
            }
        }
        Ok(())
    }
    async fn switch<H: Sleep + Diag + ?Sized>(&mut self, h: &H, s: Schedule<'_>) -> Result<()> {
        let active = self.get(regs::MCP_STATUS)? & 1;
        if active != self.bank as u32 {
            return Err(Error::Device(Fault::Link));
        }
        let next = self.bank.other();
        let f = regs::frame(next);
        let control = self
            .cfg
            .clock
            .control(s.clock_hz(), s.frame(), self.get(f)?)?;
        let pcm = s
            .managers()
            .filter(|(_, _, kind)| *kind == Protocol::Pcm)
            .fold(0, |bits, (e, _, _)| bits | mask(e.port));
        self.pcm_ports(self.pcm, self.pcm | pcm)?;
        if self.cfg.div2 && !s.paths().is_empty() {
            self.write_byte(h, BROADCAST, regs::div2(next), 1).await?;
        }
        self.stage(h, s, next, true).await?;
        self.io.write(f, control);
        self.special(h, next.frame(), s.frame().encode()).await?;
        wait::bit(
            h,
            Wait::Bank,
            &self.io,
            regs::MCP_STATUS,
            Field::bit(0),
            next == Bank::One,
            self.cfg.timeouts.broadcast,
        )
        .await?;
        self.pcm_ports(self.pcm | pcm, pcm)?;
        for i in 0..N {
            if let Some(old) = self.live[i]
                && old.prepare
            {
                let keep = desired(s, old);
                self.prepare(h, old.device, old.port, old.channels | keep, keep)
                    .await?;
            }
        }
        self.stage(h, s, self.bank, false).await?;
        if self.get(regs::MCP_STATUS)? & 1 != next as u32 {
            return Err(Error::Device(Fault::Link));
        }
        self.live.fill(None);
        for (slot, (device, e, prepare)) in self.live.iter_mut().zip(s.peripherals()) {
            *slot = Some(Active {
                assignment: self.assignments.get(device),
                device,
                port: e.port,
                channels: e.channels,
                word: e.timing.word,
                prepare,
            });
        }
        self.words.fill(None);
        self.managers = 0;
        for (e, _, _) in s.managers() {
            self.words[usize::from(e.port.get() - 1)] = e.timing.word;
            self.managers |= mask(e.port);
        }
        self.pcm = pcm;
        self.bank = next;
        Ok(())
    }
    /// Validate all requested paths, prepare new channels, switch frames,
    /// and retire old channels. Keep a port's unbanked word length,
    /// protocol and preparation support constant until it is disabled.
    /// On a failed or interrupted switch call [`Self::recover`].
    pub async fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Schedule<'_>,
    ) -> Result<()> {
        self.validate(s)?;
        if s.paths().is_empty() && self.managers == 0 {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let result = self.switch(h, s).await;
        self.finish(h, result, State::Running)
    }
    /// Prepare a different input clock while the link is idle.
    /// linux: swrm_wcd_notify SWR_CLK_FREQ. After this call, switch
    /// the external clock then resume a sleeping link or start a
    /// stopped link. A retained link keeps its device numbers.
    pub async fn prepare_clock<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: crate::Clock,
    ) -> Result<()> {
        self.running()?;
        if self.active() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let frame = clock.shape(u32::from(clock == crate::Clock::Native))?;
        let schedule =
            Schedule::new(clock as u32, frame, &[]).map_err(|_| Error::Invalid(Invalid::Clock))?;
        enter(h, &mut self.state, State::Changing);
        self.cfg.clock = clock;
        let result = self.switch(h, schedule).await;
        self.finish(h, result, State::Running)?;
        if self.cfg.mode_zero {
            self.suspend(h).await?;
        } else {
            self.stop(h).await?;
        }
        wait::delay(h, self.cfg.timeouts.release).await;
        Ok(())
    }
    /// Return to the narrow idle frame.
    pub async fn disable<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.configure(h, self.cfg.clock.schedule(0, &[])?).await
    }
}
impl<M: Mmio, const N: usize> Manager for Controller<M, N> {
    fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Schedule<'_>,
    ) -> impl Future<Output = Result<(), Error>> {
        Controller::configure(self, h, s)
    }
}
