//! Link power, speed changes and the hand-over to the state manager.
//! linux: `pci-msm.c` msm_pcie_config_link_pm, msm_pcie_prevent_l1,
//! msm_pcie_allow_l1, msm_pcie_set_link_bandwidth, msm_pcie_drv_suspend
//! and msm_pcie_drv_resume.
use crate::{
    Bus, Controller, Error, Fault, Invalid, LinkSpeed, LinkState, LinkStatus, Ltssm, Performance,
    Request, Resource, Result, State, Unsupported, Wait, bus,
    ctrl::{modify, read},
    regs::{dbi as d, parf as p},
};
use hw::{Diag, Mmio, PciConfig, Sleep, lifecycle::enter, wait};
use pci::{
    Bdf, ConfigSpace,
    regs::{self as c, LnkSta},
    wire::aspm,
};

/// Latency above which an idle link enters L1.2, `qcom,l1-2-th-*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Threshold {
    /// Latency scale code: 32^scale nanoseconds.
    pub scale: u8,
    /// Latency value.
    pub value: u16,
}
impl Threshold {
    pub(crate) const fn valid(self) -> bool {
        self.scale <= 5 && self.value < 1024
    }
    const fn control(self) -> u32 {
        ((self.scale as u32) << 29) | ((self.value as u32) << 16)
    }
}
const THRESHOLD: u32 = c::PCI_L1SS_CTL1_LTR_L12_TH_SCALE | c::PCI_L1SS_CTL1_LTR_L12_TH_VALUE;

/// Register offsets of one end of the link.
struct End {
    bdf: Bdf,
    link: u16,
    device: u16,
    substates: Option<u16>,
}
fn alive(value: u32) -> Result<u32> {
    match value {
        u32::MAX => Err(Error::Gone),
        x => Ok(x),
    }
}
impl End {
    fn find(bus: &impl ConfigSpace, bdf: Bdf) -> Result<Self> {
        let cfg = bus.function(bdf);
        alive(cfg.read32(0))?;
        let Some(cap) = cfg.find_capability(c::PCI_CAP_ID_EXP) else {
            alive(cfg.read32(0))?;
            return Err(Unsupported::Capability.into());
        };
        Ok(Self {
            bdf,
            link: cap.at(c::PCI_EXP_LNKCTL),
            device: cap.at(c::PCI_EXP_DEVCTL2),
            substates: hw::pci::find_ext_capability(&cfg, c::PCI_EXT_CAP_ID_L1SS).map(|x| x.offset),
        })
    }
    fn capabilities(&self, bus: &impl ConfigSpace) -> Result<(u32, Option<u32>)> {
        let cfg = bus.function(self.bdf);
        let link = alive(cfg.read32(self.link - c::PCI_EXP_LNKCTL + c::PCI_EXP_LNKCAP))?;
        let sub = match self.substates {
            Some(base) => Some(alive(cfg.read32(base + c::PCI_L1SS_CAP))?),
            None => None,
        };
        Ok((link, sub))
    }
    fn modify16(&self, bus: &impl ConfigSpace, at: u16, clear: u16, set: u16) -> Result<()> {
        let cfg = bus.function(self.bdf);
        let value = cfg.read16(at);
        if value == u16::MAX {
            return Err(Error::Gone);
        }
        cfg.write16(at, (value & !clear) | set);
        Ok(())
    }
    fn aspm(&self, bus: &impl ConfigSpace, bits: u16) -> Result<()> {
        self.modify16(bus, self.link, c::PCI_EXP_LNKCTL_ASPMC, bits)
    }
    fn substates(
        &self,
        bus: &impl ConfigSpace,
        bits: u32,
        threshold: Option<Threshold>,
    ) -> Result<()> {
        let Some(base) = self.substates else {
            return Ok(());
        };
        let cfg = bus.function(self.bdf);
        let at = base + c::PCI_L1SS_CTL1;
        let mut value = alive(cfg.read32(at))? & !c::PCI_L1SS_CTL1_L1SS_MASK;
        let ltr = if bits == 0 {
            0
        } else {
            c::PCI_EXP_DEVCTL2_LTR_EN
        };
        if let Some(t) = threshold {
            // Change timing with every substate off.
            value = (value & !THRESHOLD) | t.control();
            cfg.write32(at, value);
        }
        self.modify16(bus, self.device, c::PCI_EXP_DEVCTL2_LTR_EN, ltr)?;
        cfg.write32(at, value | bits);
        Ok(())
    }
}

impl<M: Mmio> Controller<'_, M> {
    /// Run `f` on each function directly behind the port.
    fn children(bus: &Bus<'_, M>, mut f: impl FnMut(End) -> Result<()>) -> Result<()> {
        let first = Bus::<M>::ENDPOINT;
        let header = bus.read8(first, c::PCI_HEADER_TYPE);
        for func in 0..8 {
            let bdf = Bdf::new(first.bus, 0, func);
            if func != 0 && bus.read16(bdf, 0) == u16::MAX {
                continue;
            }
            f(End::find(bus, bdf)?)?;
            if header & 0x80 == 0 {
                break;
            }
        }
        Ok(())
    }
    fn supported(bus: &Bus<'_, M>, root: &End) -> Result<LinkState> {
        let (cap, sub) = root.capabilities(bus)?;
        let mut all = LinkState(u8::MAX);
        Self::children(bus, |end| {
            let (child, substates) = end.capabilities(bus)?;
            all = LinkState(all.0 & aspm::supported(cap, child, sub, substates, true).0);
            Ok(())
        })?;
        Ok(all)
    }
    /// ASPM fields of both ends. Turn on from the port down, off from the
    /// endpoint up.
    fn aspm(&self, state: LinkState) -> Result<()> {
        let bus = Bus::new(&self.w, &self.cfg);
        let root = End::find(&bus, Bus::<M>::ROOT)?;
        let (upstream, downstream) = aspm::lnkctl_bits(state);
        if (upstream | downstream) != 0 {
            root.aspm(&bus, upstream)?;
            Self::children(&bus, |end| end.aspm(&bus, downstream))
        } else {
            Self::children(&bus, |end| end.aspm(&bus, 0))?;
            root.aspm(&bus, 0)
        }
    }
    fn effective(&self) -> LinkState {
        if self.blockers == 0 {
            self.allowed
        } else {
            LinkState(self.allowed.0 & !LinkState::L1.0)
        }
    }
    /// Allow the states in `wanted` that both ends have and return them.
    /// Call it after enumeration and after each restart, with the
    /// endpoint in D0. Links behind a switch belong to the PCI core.
    pub fn set_link_power(&mut self, wanted: LinkState) -> Result<LinkState> {
        self.running()?;
        if !bus::up(&self.w)? {
            return Err(Fault::Down.into());
        }
        let bus = Bus::new(&self.w, &self.cfg);
        let root = End::find(&bus, Bus::<M>::ROOT)?;
        let mut state = LinkState(wanted.0 & Self::supported(&bus, &root)?.0);
        if !state.contains(LinkState::L1) {
            state = LinkState(state.0 & !LinkState::L1SS.0);
        }
        state = LinkState(state.0 & !LinkState::CLKPM.0);
        self.aspm(LinkState::NONE)?;
        Self::children(&bus, |end| end.substates(&bus, 0, None))?;
        root.substates(&bus, 0, None)?;
        let bits = aspm::l1ss_ctl1_bits(state);
        if bits != 0 {
            let t = self.cfg.threshold;
            root.substates(&bus, bits, t)?;
            Self::children(&bus, |end| end.substates(&bus, bits, t))?;
        }
        self.allowed = state;
        self.aspm(self.effective())?;
        Ok(state)
    }
    /// Keep the link out of L1 for `client` (0–31) and wait for L0. On
    /// an error the client holds nothing.
    pub async fn block_l1(&mut self, h: &(impl Sleep + Diag + ?Sized), client: u8) -> Result<()> {
        self.running()?;
        if client > 31 {
            return Err(Invalid::Client.into());
        }
        let first = self.blockers == 0;
        self.blockers |= 1 << client;
        if !first {
            return Ok(());
        }
        let result = self.leave_l1(h).await;
        if result.is_err() {
            self.blockers = 0;
            if result != Err(Error::Gone) {
                self.permit_l1()?;
            }
        }
        result
    }
    async fn leave_l1(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        modify(&self.w.parf, p::PM_CTRL, |x| x.with(p::Pm::REFUSE_L1, 1))?;
        self.aspm(self.effective())?;
        wait::until(h, Wait::Active, self.cfg.timeouts.active, || {
            match self.ltssm() {
                Ok(s) => s.active().then_some(Ok(())),
                Err(error) => Some(Err(error)),
            }
        })
        .await??;
        Ok(())
    }
    fn permit_l1(&self) -> Result<()> {
        self.aspm(self.effective())?;
        modify(&self.w.parf, p::PM_CTRL, |x| x.without(p::Pm::REFUSE_L1))
    }
    /// Release `client`'s hold. The last one allows L1 again.
    pub fn unblock_l1(&mut self, client: u8) -> Result<()> {
        self.running()?;
        if client > 31 {
            return Err(Invalid::Client.into());
        }
        let old = self.blockers;
        self.blockers &= !(1 << client);
        if old != 0 && self.blockers == 0 {
            self.permit_l1()?;
        }
        Ok(())
    }
    /// Live training state.
    pub fn ltssm(&self) -> Result<Ltssm> {
        let state = read(&self.w.parf, p::LTSSM)?.get(p::Training::STATE);
        Ok(Ltssm(state as u8))
    }
    async fn retrain(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        speed: LinkSpeed,
    ) -> Result<LinkStatus> {
        let m = &self.w.ecam;
        modify(m, d::LINK_CONTROL2, |x| {
            x.with(d::Target::SPEED, u32::from(speed.code()))
        })?;
        // A stale bandwidth status would end the wait at once.
        m.write(d::LINK_STATUS, LnkSta::LBMS.mask());
        modify(m, d::LINK_CONTROL, |x| x | c::PCI_EXP_LNKCTL_RL)?;
        let status = wait::until(h, Wait::Change, self.cfg.timeouts.change, || {
            match read(m, d::LINK_STATUS) {
                Err(error) => Some(Err(error)),
                Ok(s) => {
                    let s = LnkSta(s);
                    (s.is_set(LnkSta::LBMS) && !s.is_set(LnkSta::LT)).then_some(Ok(s.0))
                }
            }
        })
        .await??;
        Ok(LinkStatus::decode(status))
    }
    async fn quiet(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        modify(&self.w.parf, p::PM_CTRL, |x| x.with(p::Pm::REFUSE_L1, 1))?;
        self.aspm(LinkState::NONE)?;
        let bus = Bus::new(&self.w, &self.cfg);
        wait::until(h, Wait::Active, self.cfg.timeouts.active, || {
            // Traffic brings a link out of L0s.
            let _ = bus.read16(Bus::<M>::ENDPOINT, 0);
            match self.ltssm() {
                Ok(s) => (s == Ltssm::L0).then_some(Ok(())),
                Err(error) => Some(Err(error)),
            }
        })
        .await??;
        Ok(())
    }
    async fn change(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        from: LinkSpeed,
        to: LinkSpeed,
    ) -> Result<()> {
        self.quiet(h).await?;
        if to > from {
            self.perform(op, Performance::Link(to)).await?;
        }
        let result = self.retrain(h, to).await;
        if result == Err(Error::Gone) {
            return Err(Error::Gone);
        }
        // Keep the level of whatever speed the link has now.
        let now = LinkStatus::decode(read(&self.w.ecam, d::LINK_STATUS)?);
        let speed = match now.speed {
            Some(s) if now.active && s <= self.cfg.scaled => s,
            _ => return Err(Fault::Down.into()),
        };
        self.perform(op, Performance::Link(speed)).await?;
        self.aspm(self.effective())?;
        if self.blockers == 0 {
            modify(&self.w.parf, p::PM_CTRL, |x| x.without(p::Pm::REFUSE_L1))?;
        }
        result?;
        if speed != to {
            return Err(Fault::Speed {
                speed: speed.code(),
            }
            .into());
        }
        Ok(())
    }
    /// Retrain at `speed`, up to the configured one. A link that keeps
    /// another speed stays usable and is reported as [`Fault::Speed`] or a
    /// timeout. Any other error needs [`Self::recover`].
    pub async fn set_speed(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        speed: LinkSpeed,
    ) -> Result<()> {
        if speed > self.cfg.speed {
            return Err(Invalid::Link.into());
        }
        let Some(from) = self.status()?.speed else {
            let status = read(&self.w.ecam, d::LINK_STATUS)?;
            return Err(Fault::Link { status }.into());
        };
        if from == speed {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let result = self.change(h, op, from, speed).await;
        let usable = matches!(
            result,
            Ok(())
                | Err(Error::Timeout {
                    waiting_for: Wait::Change,
                    ..
                } | Error::Device(Fault::Speed { .. }))
        );
        enter(
            h,
            &mut self.state,
            if usable {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Give clocks and rails to the state manager: it follows CLKREQ#, and
    /// with `sleep` also turns them off after the configured idle time in
    /// an L1 substate. The endpoint keeps its context. Mask the global
    /// interrupt first and stop all configuration accesses.
    pub async fn hand_over(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        sleep: bool,
    ) -> Result<()> {
        let Some(speed) = self.status()?.speed else {
            return Err(Fault::Down.into());
        };
        enter(h, &mut self.state, State::Changing);
        self.handed = true;
        let result = self.give(op, speed, sleep).await;
        self.finish(h, result, State::Handed)
    }
    async fn give(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        speed: LinkSpeed,
        sleep: bool,
    ) -> Result<()> {
        if sleep {
            let m = &self.w.parf;
            let reset = p::Timer(0).with(p::Timer::RESET, 1);
            m.write(p::L1SS_TIMER, reset);
            m.write(
                p::L1SS_TIMER,
                reset.with(p::Timer::TICKS, self.cfg.idle_ticks() as u32),
            );
        }
        self.hold(op, Resource::ClkreqWake, true).await?;
        self.perform(op, Performance::Handover(speed)).await
    }
    /// Raise the port's level, then drop everything the hand-over set.
    pub(crate) async fn regain(&mut self, op: &mut impl AsyncFnMut(Request) -> bool) -> Result<()> {
        let speed = match self.performance() {
            Some(Performance::Handover(s) | Performance::Link(s)) => s,
            _ => self.cfg.scaled,
        };
        self.perform(op, Performance::Link(speed)).await?;
        self.w.parf.write(p::L1SS_TIMER, p::Timer(0));
        self.hold(op, Resource::ClkreqWake, false).await?;
        modify(&self.w.parf, p::CLKREQ_OVERRIDE, |x| {
            x.without(p::ClkreqOverride::ENABLE)
                .without(p::ClkreqOverride::VALUE)
        })?;
        self.handed = false;
        Ok(())
    }
    /// Take clocks and rails back and check that the link survived.
    pub async fn take_back(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if self.state != State::Handed {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        let mut result = self.regain(op).await;
        if result.is_ok() {
            result = match bus::up(&self.w) {
                Ok(true) => Ok(()),
                Ok(false) => Err(Fault::Down.into()),
                Err(error) => Err(error),
            };
        }
        self.finish(h, result, State::Running)
    }
}
