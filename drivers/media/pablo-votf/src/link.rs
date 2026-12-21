//! Service binding and ownership. Linux `votfitf_set_service_cfg`,
//! `votfitf_set_flush` and `camerapp_hw_votf_set_mcsc_hwfc`.
use crate::{
    Controller, Crop, Endpoint, Fault, Invalid, LineReader, Module, Rate, Result, Route, Service,
    Sink, Sizes, State, Unsupported, Wait,
    ctrl::{read, set, verify},
    regs::{agent_rx as ar, agent_tx as at, rx, tx},
    wire::{Channel, Channels, Prepared},
};
use hw::{Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, wait};

#[derive(Clone, Copy)]
pub(crate) struct Leases {
    writers: [Option<Endpoint>; 16],
    readers: [Option<Endpoint>; 16],
    reserved: u16,
}
impl Leases {
    pub(crate) const EMPTY: Self = Self {
        writers: [None; 16],
        readers: [None; 16],
        reserved: 0,
    };
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Whether the route is currently reserved, including while draining.
    pub fn claimed(&self, route: Route) -> bool {
        self.claims(route).is_ok()
    }
    pub(crate) fn claims(&self, route: Route) -> Result<Channels> {
        let channels = self.cfg.channels(route)?;
        if let Some(c) = channels.writer
            && self.leases[c.index].writers[usize::from(route.source.id)] != Some(route.destination)
        {
            return Err(Invalid::Route.into());
        }
        if let Some(c) = channels.reader
            && self.leases[c.index].readers[usize::from(route.destination.id)] != Some(route.source)
        {
            return Err(Invalid::Route.into());
        }
        Ok(channels)
    }
    pub(crate) fn first_route(&self) -> Option<Route> {
        for (n, slots) in self.cfg.nodes.iter().zip(&self.leases) {
            for (id, &peer) in slots.writers.iter().enumerate() {
                if let Some(sink) = peer {
                    return Some(Route::new(Endpoint::new(n.ip, id as u8), sink));
                }
            }
            for (id, &peer) in slots.readers.iter().enumerate() {
                if let Some(source) = peer {
                    return Some(Route::new(source, Endpoint::new(n.ip, id as u8)));
                }
            }
        }
        None
    }
    fn vacant(&self, plan: &Prepared, route: Route) -> Result<()> {
        if let Some((ch, _, _)) = plan.writer {
            let ports = &self.leases[ch.index];
            if ports.writers[usize::from(route.source.id)].is_some()
                || ports.reserved & (1 << route.source.id) != 0
            {
                return Err(Invalid::Occupied.into());
            }
        } else if self
            .leases
            .iter()
            .any(|p| p.readers.contains(&Some(route.source)))
        {
            return Err(Invalid::Occupied.into());
        }
        if let Some((ch, _, _)) = plan.reader {
            if self.leases[ch.index].readers[usize::from(route.destination.id)].is_some() {
                return Err(Invalid::Occupied.into());
            }
        } else if self
            .leases
            .iter()
            .any(|p| p.writers.contains(&Some(route.destination)))
        {
            return Err(Invalid::Occupied.into());
        }
        Ok(())
    }
    pub(crate) fn busy(&self, ch: Channel, writer: bool) -> Reg<u32> {
        let field = match (self.cfg.nodes[ch.index].module.agent(), writer) {
            (false, true) => tx::BUSY,
            (false, false) => rx::BUSY,
            (true, true) => at::BUSY,
            (true, false) => ar::BUSY,
        };
        ch.port.reg(field)
    }
    fn unlocked(&self, ch: Channel, writer: bool) -> Result<()> {
        self.online(ch.index)?;
        let m = &self.maps[ch.index];
        if read(m, ch.port.0)? != 0 || read(m, self.busy(ch, writer))? != 0 {
            return Err(Fault::Busy(self.cfg.nodes[ch.index].ip).into());
        }
        Ok(())
    }
    fn program_writer(&self, ch: Channel, dest: Endpoint, rate: Rate, token: u32) -> Result<()> {
        let agent = self.cfg.nodes[ch.index].module.agent();
        let m = &self.maps[ch.index];
        let p = ch.port;
        // Destination, limit and enable are common to both layouts.
        set(m, p.reg(tx::DEST), dest.destination()?)?;
        set(m, p.reg(tx::LIMIT), u32::from(rate.limit))?;
        set(m, p.reg(if agent { at::BYTES } else { tx::LINES }), token)?;
        set(m, p.0, 1)
    }
    fn program_reader(&self, ch: Channel, sink: Sink, sizes: Sizes) -> Result<()> {
        let m = &self.maps[ch.index];
        let p = ch.port;
        if self.cfg.nodes[ch.index].module.agent() {
            set(m, p.reg(ar::LIMIT), u32::from(sink.rate.limit))?;
            if let Some(skip) = sink.crop {
                set(m, p.reg(ar::CROP_START), u32::from(skip))?;
            }
            set(m, p.reg(ar::CROP), u32::from(sink.crop.is_some()))?;
            set(m, p.reg(ar::FRAME), sizes.frame)?;
            set(m, p.reg(ar::BYTES), sizes.token)?;
            set(m, p.reg(ar::FIRST), sizes.first)?;
        } else {
            let line = LineReader {
                limit: sink.rate.limit,
                recovery: sink.recovery,
                crop: sink.crop.map_or(Crop::Disable, Crop::From),
                first: sizes.first as u8,
                token: sizes.token as u8,
                height: sink.height,
            };
            line.write(m, p);
            for (reg, value) in [
                (rx::RECOVERY, u32::from(line.recovery.0)),
                (rx::LIMIT, u32::from(line.limit)),
                (rx::CROP, u32::from(sink.crop.is_some())),
                (rx::FIRST, sizes.first),
                (rx::LINES, sizes.token),
                (rx::FRAME, sizes.frame),
            ] {
                verify(m, p.reg(reg), value)?;
            }
            if let Some(skip) = sink.crop {
                verify(m, p.reg(rx::CROP_START), u32::from(skip))?;
            }
        }
        set(m, p.0, 1)
    }

    /// Reserve one directed connection and program only its local endpoints.
    /// Both peers must remain idle during programming. Application traffic
    /// may begin after the expected ring peers are active.
    #[inline]
    pub fn connect<H: Diag + ?Sized>(&mut self, h: &H, service: Service) -> Result<()> {
        self.running()?;
        let route = service.route;
        let plan = service.prepare(&self.cfg)?;
        self.vacant(&plan, route)?;
        // Inspect both ports before arming either one. A partial hardware
        // failure moves the ring to Failed, requiring full teardown or reset.
        if let Some((ch, _, _)) = plan.writer {
            self.unlocked(ch, true).map_err(|e| self.fail(h, e))?;
        }
        if let Some((ch, _, _)) = plan.reader {
            self.unlocked(ch, false).map_err(|e| self.fail(h, e))?;
        }
        if let Some((ch, sink, sizes)) = plan.reader {
            self.program_reader(ch, sink, sizes)
                .map_err(|e| self.fail(h, e))?;
        }
        if let Some((ch, rate, token)) = plan.writer {
            self.program_writer(ch, route.destination, rate, token)
                .map_err(|e| self.fail(h, e))?;
            self.leases[ch.index].writers[usize::from(route.source.id)] = Some(route.destination);
        }
        if let Some((ch, _, _)) = plan.reader {
            self.leases[ch.index].readers[usize::from(route.destination.id)] = Some(route.source);
        }
        Ok(())
    }

    /// Exclude or release the three adjacent writer slots assigned to one
    /// MCSC hardware-flow-control output. The caller controls HWFC itself.
    pub fn reserve_hwfc<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        ip: u16,
        output: u8,
        reserve: bool,
    ) -> Result<()> {
        self.running()?;
        if output >= 5 {
            return Err(Invalid::Channel(output).into());
        }
        let index = self.cfg.locate(ip).ok_or(Invalid::Address(ip))?;
        let module = self.cfg.nodes[index].module;
        if module != Module::Server16x16 {
            return Err(Unsupported::Module.into());
        }
        let first = 3 * output;
        let mask = 7u16 << first;
        if reserve {
            let start = usize::from(first);
            if self.leases[index].writers[start..start + 3]
                .iter()
                .any(Option::is_some)
            {
                return Err(Invalid::Occupied.into());
            }
            self.online(index).map_err(|e| self.fail(h, e))?;
            for id in first..first + 3 {
                let p = module.writer(id).ok_or(Invalid::Channel(id))?;
                set(&self.maps[index], p.0, 0).map_err(|e| self.fail(h, e))?;
            }
            self.leases[index].reserved |= mask;
        } else {
            self.leases[index].reserved &= !mask;
        }
        Ok(())
    }

    async fn flush<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        ch: Channel,
        writer: bool,
    ) -> Result<()> {
        self.online(ch.index)?;
        let agent = self.cfg.nodes[ch.index].module.agent();
        let m = &self.maps[ch.index];
        let p = ch.port;
        match (writer, agent) {
            (true, true) => m.write(p.reg(at::FLUSH), 1),
            (true, false) => m.write(p.reg(tx::FLUSH), 1),
            (false, false) => m.write(p.reg(rx::FLUSH), 1),
            // A C2AGENT reader has no flush pulse. Wait for the external
            // producer to finish before deasserting enable.
            (false, true) => (),
        }
        let label = if writer { Wait::Writer } else { Wait::Reader };
        wait::bit(
            h,
            label,
            m,
            self.busy(ch, writer),
            Field::bit(0),
            false,
            self.cfg.timeouts.flush,
        )
        .await?;
        set(m, p.0, 0)
    }
    /// Stop an already quiesced connection, writer first, then reader.
    /// A cancelled drain retains ownership. Stop the ring or recover it
    /// before attempting further traffic.
    pub async fn disconnect<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        route: Route,
    ) -> Result<()> {
        self.running()?;
        let channels = self.claims(route)?;
        enter(h, &mut self.state, State::Draining);
        if let Some(ch) = channels.writer {
            self.flush(h, ch, true).await.map_err(|e| self.fail(h, e))?;
        }
        if let Some(ch) = channels.reader {
            self.flush(h, ch, false)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        if let Some(ch) = channels.writer {
            self.leases[ch.index].writers[usize::from(route.source.id)] = None;
        }
        if let Some(ch) = channels.reader {
            self.leases[ch.index].readers[usize::from(route.destination.id)] = None;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
