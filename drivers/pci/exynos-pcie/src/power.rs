//! L1 substates, directed link changes, PME and system sleep.
//! linux: `pcie-exynos-rc.c` exynos_pcie_rc_set_l1ss,
//! exynos_pcie_l1_exit, exynos_pcie_rc_change_link_speed,
//! exynos_pcie_send_pme_turn_off, exynos_pcie_rc_suspend_noirq and
//! exynos_pcie_rc_resume_noirq.
use crate::{
    Bus, Controller, Error, Fault, Invalid, LinkSpeed, LinkStatus, Ltssm, Profile, Resource,
    Result, State, Unsupported, Wait, atu,
    regs::{dbi as d, elbi as e},
    setup::{modify, read},
};
use hw::{Diag, Mmio, PciConfig, Sleep, lifecycle::enter, wait};
use pci::{
    ConfigSpace, regs as p,
    wire::aspm::{self, LinkState},
};

/// Deepest permitted idle link state. L1.1 and L1.2 include supported
/// PCI-PM substates as well as their ASPM counterparts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkPower {
    /// No ASPM or L1 PM substates.
    Off,
    /// Basic L1.
    L1,
    /// L1 plus L1.1.
    L11,
    /// L1 plus L1.2 and L1.1 where supported.
    L12,
}
impl LinkPower {
    fn control(self, capable: LinkState) -> Result<u32> {
        if self == Self::Off {
            return Ok(0);
        }
        if !capable.contains(LinkState::L1) {
            return Err(Unsupported::Capability.into());
        }
        let bits = aspm::l1ss_ctl1_bits(capable);
        match self {
            Self::L1 => Ok(0),
            Self::L11 if capable.contains(LinkState::L1_1) => {
                Ok(bits & !p::PCI_L1SS_CTL1_L1_2_MASK)
            }
            Self::L12 if capable.contains(LinkState::L1_2) => Ok(bits),
            _ => Err(Unsupported::Capability.into()),
        }
    }
}
/// System sleep behavior.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Suspend {
    /// Leave the link and all contexts powered and enable wake routing.
    Retain,
    /// Exchange PME messages, enter L2, and remove power.
    PowerOff,
}

// The WLAN endpoint layout is explicitly selected through Profile
// (WIFI_L1SS_CONTROL, WIFI_L1SS_LTR_LATENCY, WIFI_L1SS_LINKCTRL).
struct Endpoint {
    link: u16,
    devctl: u16,
    substates: Option<u16>,
    radio: bool,
}
impl Endpoint {
    fn locate(cfg: &impl PciConfig, profile: Profile) -> Result<Self> {
        if cfg.read32(0) == u32::MAX {
            return Err(Error::Gone);
        }
        if matches!(profile, Profile::Broadcom | Profile::Qualcomm) {
            return Ok(Self {
                link: 0xbc,
                devctl: 0xd4,
                substates: Some(0x240),
                radio: true,
            });
        }
        let cap = cfg.find_capability(p::PCI_CAP_ID_EXP).ok_or_else(|| {
            if cfg.read32(0) == u32::MAX {
                Error::Gone
            } else {
                Error::Unsupported(Unsupported::Capability)
            }
        })?;
        let substates = hw::pci::find_ext_capability(cfg, p::PCI_EXT_CAP_ID_L1SS).map(|c| c.offset);
        if cap.offset > 0xd4 || substates.is_some_and(|n| n > 0xff0) {
            return Err(Unsupported::Capability.into());
        }
        Ok(Self {
            link: cap.at(p::PCI_EXP_LNKCTL),
            devctl: cap.at(p::PCI_EXP_DEVCTL2),
            substates,
            radio: false,
        })
    }
}

fn config16(c: &impl PciConfig, pos: u16) -> Result<u16> {
    match c.read16(pos) {
        u16::MAX => Err(Error::Gone),
        x => Ok(x),
    }
}
fn config32(c: &impl PciConfig, pos: u16) -> Result<u32> {
    match c.read32(pos) {
        u32::MAX => Err(Error::Gone),
        x => Ok(x),
    }
}
const TIMING: u32 = p::PCI_L1SS_CTL1_CM_RESTORE_TIME
    | p::PCI_L1SS_CTL1_LTR_L12_TH_VALUE
    | p::PCI_L1SS_CTL1_LTR_L12_TH_SCALE;
const POWER_ON: u32 = p::PCI_L1SS_CTL2_T_PWR_ON_SCALE | p::PCI_L1SS_CTL2_T_PWR_ON_VALUE;

impl<M: Mmio> Controller<'_, M> {
    fn substates(
        &self,
        cfg: &impl PciConfig,
        ep: &Endpoint,
        base: u16,
        bits: u32,
        ctl1: u32,
    ) -> Result<()> {
        let d = &self.w.dbi;
        let cap = read(d, d::L1SS_CAP)?;
        let child = config32(cfg, base + p::PCI_L1SS_CAP)?;
        let timer = aspm::calc_l12_info(cap, child);
        let (root, remote, power) = if ep.radio {
            (0x40a0_2000, 0x40a0_0a00, 0xa1)
        } else if self.cfg.profile == Profile::Modem {
            (0x2000, 0, 0xa1)
        } else {
            (
                timer.ctl1,
                timer.ctl1 & !p::PCI_L1SS_CTL1_CM_RESTORE_TIME,
                timer.ctl2,
            )
        };
        // Both ports are out of L1 and the child was disabled first.
        modify(d, d::L1SS_CONTROL2, |x| (x & !POWER_ON) | power)?;
        if ep.radio {
            d.write(d::L1_DURATION, 0xea);
            cfg.write32(0x1b4, 0x1003_1003);
        }
        modify(d, d::DEVCTL2, |x| x | p::PCI_EXP_DEVCTL2_LTR_EN)?;
        cfg.write16(
            ep.devctl,
            config16(cfg, ep.devctl)? | p::PCI_EXP_DEVCTL2_LTR_EN,
        );
        let ctl2 = base + p::PCI_L1SS_CTL2;
        cfg.write32(ctl2, (config32(cfg, ctl2)? & !POWER_ON) | power);
        if self.cfg.profile == Profile::Modem {
            let pos = d::ACK.offset as u16;
            cfg.write32(
                pos,
                d::Latency(config32(cfg, pos)?).with(d::Latency::ENTRY, 7).0,
            );
        }
        let root_mask = if self.cfg.profile == Profile::Modem {
            p::PCI_L1SS_CTL1_CM_RESTORE_TIME
        } else {
            TIMING
        };
        modify(d, d::L1SS_CONTROL, |x| (x & !root_mask) | root | bits)?;
        let remote_mask = if ep.radio {
            TIMING
        } else if self.cfg.profile == Profile::Modem {
            0
        } else {
            TIMING & !p::PCI_L1SS_CTL1_CM_RESTORE_TIME
        };
        cfg.write32(
            base + p::PCI_L1SS_CTL1,
            (ctl1 & !remote_mask) | remote | bits,
        );
        Ok(())
    }
    fn apply_power(&self, mode: LinkPower) -> Result<()> {
        if !atu::link(&self.w.elbi)?.up() {
            return Err(Fault::Down.into());
        }
        let bus = Bus::new(&self.w, &self.cfg);
        let cfg = bus.function(bus.endpoint());
        let ep = Endpoint::locate(&cfg, self.cfg.profile)?;
        let d = &self.w.dbi;
        let caps = aspm::supported(
            read(d, d::LINK_CAP)?.0,
            config32(&cfg, ep.link - 4)?,
            Some(read(d, d::L1SS_CAP)?),
            ep.substates
                .map(|base| config32(&cfg, base + p::PCI_L1SS_CAP))
                .transpose()?,
            true,
        );
        let bits = mode.control(caps)?;
        let child = config16(&cfg, ep.link)? & !p::PCI_EXP_LNKCTL_ASPMC;
        let root = read(d, d::LINK_CONTROL)? & !p::PCI_EXP_LNKCTL_ASPMC;
        // Disable from the endpoint up. Change timing with L1.2 off.
        cfg.write16(ep.link, child);
        d.write(d::LINK_CONTROL, root);
        let ctl1 = if let Some(base) = ep.substates {
            let pos = base + p::PCI_L1SS_CTL1;
            let x = config32(&cfg, pos)? & !p::PCI_L1SS_CTL1_L1SS_MASK;
            cfg.write32(pos, x);
            x
        } else {
            0
        };
        modify(d, d::L1SS_CONTROL, |x| x & !p::PCI_L1SS_CTL1_L1SS_MASK)?;
        if let Some(base) = ep.substates
            && bits != 0
        {
            self.substates(&cfg, &ep, base, bits, ctl1)?;
        }
        if mode != LinkPower::Off {
            let mut flags = p::PCI_EXP_LNKCTL_ASPM_L1;
            if self.cfg.profile != Profile::Generic {
                flags |= p::PCI_EXP_LNKCTL_CCC;
            }
            d.write(d::LINK_CONTROL, root | flags);
            if self.cfg.profile != Profile::Generic {
                flags |= p::PCI_EXP_LNKCTL_CLKREQ_EN;
            }
            cfg.write16(ep.link, child | flags);
        }
        let got = config16(&cfg, ep.link)? & p::PCI_EXP_LNKCTL_ASPMC;
        let wanted = if mode == LinkPower::Off {
            0
        } else {
            p::PCI_EXP_LNKCTL_ASPM_L1
        };
        if got != wanted {
            return Err(Fault::Readback {
                offset: usize::from(ep.link),
                wanted: u32::from(wanted),
                got: u32::from(got),
            }
            .into());
        }
        Ok(())
    }
    /// Set the maximum idle state for a single directly connected
    /// function in D0. A request while blocked is applied on the last
    /// unblock. Use the PCI subsystem for generic multi-function links.
    pub fn set_link_power(&mut self, mode: LinkPower) -> Result<()> {
        self.running()?;
        if self.blockers == 0 {
            self.apply_power(mode)?;
        }
        self.power = mode;
        Ok(())
    }
    /// Effective idle state considering all client votes.
    #[must_use]
    pub const fn link_power(&self) -> LinkPower {
        if self.blockers == 0 {
            self.power
        } else {
            LinkPower::Off
        }
    }
    /// Gate link power transitions by caller-assigned client number (0–31).
    /// Multiple clients can block the same link independently.
    pub fn block_l1(&mut self, client: u8, block: bool) -> Result<()> {
        self.running()?;
        if client >= 32 {
            return Err(Invalid::Power.into());
        }
        let new = if block {
            self.blockers | (1 << client)
        } else {
            self.blockers & !(1 << client)
        };
        if self.power != LinkPower::Off && (new == 0) != (self.blockers == 0) {
            self.apply_power(if new == 0 { self.power } else { LinkPower::Off })?;
        }
        self.blockers = new;
        Ok(())
    }
    /// Request L0 with the software L1 exit pin. Restore hardware mode
    /// after the wait, including when the endpoint fails to wake.
    pub async fn exit_l1(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.running()?;
        let m = &self.w.elbi;
        let original = read(m, e::EXIT_L1_MODE)?;
        enter(h, &mut self.state, State::Configuring);
        m.write(e::REQ_EXIT_L1, 1);
        m.write(e::EXIT_L1_MODE, original.without(e::Exit::HARDWARE));
        let result = wait::field(
            h,
            Wait::Exit,
            m,
            e::STATE,
            e::Link::LTSSM,
            u32::from(Ltssm::L0.0),
            self.cfg.timeouts.exit,
        )
        .await
        .map(|_| ())
        .map_err(Error::from);
        if result != Err(Error::Gone) {
            m.write(e::EXIT_L1_MODE, original.with(e::Exit::HARDWARE, 1));
            m.write(e::REQ_EXIT_L1, 0);
        }
        self.finish(h, result, State::Running)
    }
    pub(crate) async fn turn_off(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.w.elbi;
        let t = self.cfg.timeouts.turn_off;
        m.write(e::REQ_EXIT_L1, 1);
        modify(m, e::EXIT_L1_MODE, |x| {
            x.without(e::Exit::HARDWARE).with(e::Exit::NAK, 1)
        })?;
        m.write(e::IRQ0, e::Primary(e::Primary::PME_ACK.mask()));
        m.write(e::XMIT_PME_TURNOFF, 1);
        let ack = wait::bit(h, Wait::Ack, m, e::IRQ0, e::Primary::PME_ACK, true, t)
            .await
            .map_err(Error::from);
        if matches!(ack, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        if ack.is_ok() {
            wait::delay(h, self.cfg.timeouts.reset).await;
        }
        m.write(e::XMIT_PME_TURNOFF, 0);
        ack?;
        m.write(e::IRQ0, e::Primary(e::Primary::PME_ACK.mask()));
        wait::field(
            h,
            Wait::L2,
            m,
            e::STATE,
            e::Link::LTSSM,
            u32::from(Ltssm::L2.0),
            t,
        )
        .await?;
        Ok(())
    }

    async fn change(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        speed: LinkSpeed,
        width: u8,
        resize: bool,
    ) -> Result<()> {
        let m = &self.w.dbi;
        if resize {
            let ctrl = read(m, d::MULTI_LANE)?
                .with(d::Multi::TARGET, u32::from(width))
                .with(d::Multi::UPCFG, 1);
            m.write(d::MULTI_LANE, ctrl.without(d::Multi::DIRECT));
            m.write(d::MULTI_LANE, ctrl.with(d::Multi::DIRECT, 1));
        } else {
            modify(m, d::LINK_CONTROL2, |x| {
                (x & !p::PCI_EXP_LNKCTL2_TLS) | u16::from(speed.code())
            })?;
            modify(m, d::WIDTH, |x| x.without(d::Speed::DIRECT))?;
            modify(m, d::WIDTH, |x| x.with(d::Speed::DIRECT, 1))?;
        }
        wait::until(h, Wait::Change, self.cfg.timeouts.change, || {
            let ready = (|| {
                let link = atu::link(&self.w.elbi)?;
                let current = LinkStatus::decode(read(m, d::LINK_STATUS)?);
                Ok(link.stable()
                    && current.is_trained()
                    && current.speed == Some(speed)
                    && current.width == width)
            })();
            match ready {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Select speed and width together for the next cold training.
    /// Set this before first start or while power is fully off. BAR
    /// and MSI reservations survive a powered-off suspend. The maximum
    /// speed and the physical lane count still bound the target.
    ///
    /// linux: modem_ctrl_s5100.c s5100_poweron_pcie selects Gen1 x1
    /// for ROM and trains the full-width link after image delivery.
    pub fn training_target(&mut self, speed: LinkSpeed, width: u8) -> Result<()> {
        if !matches!(
            (self.state, self.sleep),
            (State::Attached | State::Stopped, _) | (State::Suspended, Some(Suspend::PowerOff))
        ) {
            return Err(Invalid::State.into());
        }
        if speed > self.cfg.speed || width == 0 || width > self.cfg.port.lanes() {
            return Err(Invalid::Link.into());
        }
        self.speed = speed;
        self.width = width;
        Ok(())
    }
    /// Change speed or width one at a time. Keep bus masters quiescent.
    /// Failure requires recovery. The successful targets survive sleep.
    pub async fn change_link(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        speed: LinkSpeed,
        width: u8,
    ) -> Result<()> {
        self.running()?;
        if speed > self.cfg.speed || width == 0 || width > self.cfg.port.lanes() {
            return Err(Invalid::Link.into());
        }
        let actual = self.status()?;
        let resize = actual.width != width;
        if resize && actual.speed != Some(speed) {
            return Err(Invalid::Link.into());
        }
        if actual.speed == Some(speed) && !resize {
            self.speed = speed;
            self.width = width;
            return Ok(());
        }
        let previous = self.link_power();
        if previous != LinkPower::Off {
            self.apply_power(LinkPower::Off)?;
        }
        enter(h, &mut self.state, State::Configuring);
        let mut result = self.change(h, speed, width, resize).await;
        if result.is_ok() {
            self.speed = speed;
            self.width = width;
            if previous != LinkPower::Off {
                result = self.apply_power(previous);
            }
        }
        self.finish(h, result, State::Running)
    }
    /// Suspend a quiescent port. A powered-off link loses endpoint
    /// state. Retention keeps MSI banks live and arms the main wire.
    pub async fn suspend(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
        mode: Suspend,
    ) -> Result<()> {
        self.running()?;
        if mode == Suspend::Retain {
            self.prepare_wake()?;
        }
        enter(h, &mut self.state, State::Suspending);
        self.sleep = Some(mode);
        let result = match mode {
            Suspend::PowerOff => self.off(h, op, true).await,
            Suspend::Retain => self.retain(op).await,
        };
        self.finish(h, result, State::Suspended)
    }
    async fn retain(&mut self, op: &mut impl AsyncFnMut(Resource, bool) -> bool) -> Result<()> {
        if !atu::link(&self.w.elbi)?.up() {
            return Err(Fault::Down.into());
        }
        if self.cfg.msi.is_some_and(|m| m.separate) {
            modify(&self.w.elbi, e::IRQ2_EN, |x| {
                x | e::Secondary::MSI_RISE.mask()
            })?;
            crate::setup::verify(
                &self.w.elbi,
                e::IRQ2_EN,
                e::Secondary::MSI_RISE.mask(),
                e::Secondary::MSI_RISE.mask(),
            )?;
        }
        self.vote(op, Resource::Wake, true).await
    }
    async fn restore(&mut self, op: &mut impl AsyncFnMut(Resource, bool) -> bool) -> Result<()> {
        self.vote(op, Resource::Wake, false).await?;
        if self.cfg.msi.is_some_and(|m| m.separate) {
            modify(&self.w.elbi, e::IRQ2_EN, |x| {
                x & !e::Secondary::MSI_RISE.mask()
            })?;
            crate::setup::verify(&self.w.elbi, e::IRQ2_EN, 0, e::Secondary::MSI_RISE.mask())?;
        }
        if !atu::link(&self.w.elbi)?.up() {
            return Err(Fault::Down.into());
        }
        self.sleep = None;
        Ok(())
    }
    /// Resume the link. Restore endpoint configuration and reapply L1
    /// policy after power-off before restarting transfers.
    pub async fn resume(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        match self.sleep.ok_or(Invalid::State)? {
            Suspend::PowerOff => self.start_inner(h, op).await,
            Suspend::Retain => {
                enter(h, &mut self.state, State::Resuming);
                let result = self.restore(op).await;
                self.finish(h, result, State::Running)
            }
        }
    }
}
