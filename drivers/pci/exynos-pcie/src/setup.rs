//! DBI setup, link training and link history.
//! linux: `pcie-designware-host.c` dw_pcie_setup_rc and
//! `pcie-exynos-rc.c` exynos_pcie_setup_rc, exynos_pcie_rc_set_iocc,
//! exynos_pcie_rc_establish_link and exynos_pcie_rc_print_link_history.
use crate::{
    Controller, Error, Fault, Flags, History, Invalid, LinkSpeed, LinkStatus, Ltssm, Port, Profile,
    Resource, Result, Unsupported, Wait, atu,
    regs::{dbi as d, elbi as e, pcs, pma, sysreg, udbg},
};
use hw::{
    Diag, Mmio, Reg, Register, Sleep,
    mmio::Access,
    wait::{self, delay},
};
use pci::{regs as p, wire::bridge::BusNumbers};

pub(crate) fn read<T: Access + Register>(m: &impl Mmio, reg: Reg<T>) -> Result<T> {
    let value = m.read(reg);
    if value.is_all_ones() {
        return Err(Error::Gone);
    }
    Ok(value)
}
pub(crate) fn modify<T: Access + Register>(
    m: &impl Mmio,
    reg: Reg<T>,
    f: impl FnOnce(T) -> T,
) -> Result<()> {
    let value = read(m, reg)?;
    m.write(reg, f(value));
    Ok(())
}
pub(crate) fn verify<T: Access + Register<Raw = u32>>(
    m: &impl Mmio,
    reg: Reg<T>,
    wanted: u32,
    mask: u32,
) -> Result<()> {
    let got = read(m, reg)?.raw();
    if (wanted ^ got) & mask != 0 {
        return Err(Fault::Readback {
            offset: reg.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

impl<M: Mmio> Controller<'_, M> {
    pub(crate) fn coherency(&self, enable: bool) -> Result<()> {
        if self.cfg.flags.contains(Flags::COHERENT) {
            let value = if enable { 0x1010_1010 } else { 0 };
            self.w.dbi.write(d::COHERENCY, value);
            let reg = match self.cfg.port {
                Port::Single => sysreg::SHARE_SINGLE,
                Port::Dual => sysreg::SHARE_DUAL,
            };
            let share = if enable { 3 } else { 0 };
            modify(&self.w.sysreg, reg, |x| (x & !3) | share)?;
            verify(&self.w.dbi, d::COHERENCY, value, u32::MAX)?;
            verify(&self.w.sysreg, reg, share, 3)?;
        }
        Ok(())
    }
    fn root_config(&self) -> Result<()> {
        let m = &self.w.dbi;
        let header = read(m, d::HEADER)?;
        if header & p::PCI_HEADER_TYPE_MASK != p::PCI_HEADER_TYPE_BRIDGE {
            return Err(Unsupported::Bridge { header }.into());
        }
        let mode = if self.width == 1 { 1 } else { 3 };
        modify(m, d::PORT, |x| {
            x.with(d::Mode::DLL, 1)
                .without(d::Mode::FAST)
                .with(d::Mode::ENABLE, mode)
        })?;
        modify(m, d::WIDTH, |x| {
            x.with(d::Speed::LANES, u32::from(self.width))
        })?;
        m.write(d::BAR0, 4);
        m.write(d::BAR1, 0);
        m.write(d::PIN, 1);
        let buses = BusNumbers {
            primary: self.cfg.primary,
            secondary: self.cfg.primary + 1,
            subordinate: self.cfg.last,
            sec_latency: 0,
        };
        m.write(d::BUSES, buses.encode());
        modify(m, d::COMMAND, |x| {
            x | p::PCI_COMMAND_IO
                | p::PCI_COMMAND_MEMORY
                | p::PCI_COMMAND_MASTER
                | p::PCI_COMMAND_SERR
        })?;
        m.write(d::BAR0, 0);
        m.write(d::CLASS, p::PCI_CLASS_BRIDGE_PCI);
        modify(m, d::WIDTH, |x| x.with(d::Speed::DIRECT, 1))?;
        if self.cfg.profile == Profile::Modem {
            m.write(d::SHADOW_BAR0, 0);
            m.write(d::SHADOW_ROM, 0);
        }
        m.write(d::ID, self.cfg.port.id());
        modify(m, d::LINK_CAP, |x| {
            x.with(d::Cap::SPEED, 3)
                .with(d::Cap::WIDTH, u32::from(self.cfg.port.lanes()))
                .with(d::Cap::L1_EXIT, 7)
        })?;
        m.write(d::AUX_FREQ, u32::from(self.cfg.aux_mhz));
        m.write(d::L1_DURATION, 0xea);
        m.write(d::PM_CTRL, 0);
        modify(m, d::LINK_CONTROL2, |x| {
            (x & !p::PCI_EXP_LNKCTL2_TLS) | u16::from(self.speed.code())
        })?;
        modify(m, d::DEVCTL2, |x| (x & !15) | 5)?;
        verify(m, d::ID, self.cfg.port.id(), u32::MAX)?;
        verify(m, d::BUSES, buses.encode(), 0xff_ffff)?;
        Ok(())
    }
    fn configure(&self) -> Result<()> {
        let m = &self.w.elbi;
        modify(m, e::EXIT_L1_MODE, |x| {
            x.with(e::Exit::HARDWARE, 1).with(e::Exit::NAK, 1)
        })?;
        m.write(e::LINK_RESET, 2);
        m.write(e::TRANSFER_PENDING, 1);
        modify(m, e::QCH, |x| {
            x.without(e::Clock::AXI)
                .without(e::Clock::APB)
                .without(e::Clock::PMU)
        })?;
        m.write(e::MASTER_NAK, 1);
        m.write(e::DBI_L1_EXIT_DISABLE, 1);
        let protection = read(&self.w.dbi, d::MISC)?;
        self.w
            .dbi
            .write(d::MISC, protection.with(d::Protect::RO_WRITE, 1));
        let result = self.root_config();
        self.w
            .dbi
            .write(d::MISC, protection.without(d::Protect::RO_WRITE));
        result?;
        self.coherency(true)?;
        modify(m, e::HISTORY, |x| x.without(e::Control::CONDITION))?;
        m.write(e::POWER_SLAVE, u32::MAX);
        m.write(e::POWER_MASTER, u32::MAX);
        modify(m, e::HISTORY, |x| {
            x.with(e::Control::ENABLE, 1).with(e::Control::CLEAR, 1)
        })?;
        Ok(())
    }
    fn check_status(&self) -> Result<LinkStatus> {
        let raw = read(&self.w.dbi, d::LINK_STATUS)?;
        let status = LinkStatus::decode(raw);
        if status.speed.is_none_or(|s| s > LinkSpeed::Gt8)
            || !status.is_trained()
            || status.width > self.cfg.port.lanes()
        {
            return Err(Fault::Link { status: raw }.into());
        }
        Ok(status)
    }
    async fn train_once(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<LinkStatus> {
        self.vote(op, Resource::PhyClocks, true).await?;
        self.calibrate(h).await?;
        self.vote(op, Resource::Override, true).await?;
        match self.cfg.port {
            Port::Dual => modify(&self.w.udbg, udbg::PHY_CLOCK, |x| x & !(3 << 5))?,
            Port::Single => self.w.udbg.write(udbg::PHY_CLOCK, 0x421),
        }
        self.w.pma.write(pma::INPUT, 0);
        self.w.dbi.write(d::EQ, 0x12000);
        self.vote(op, Resource::PerstReleased, true).await?;
        delay(h, self.cfg.perst).await;
        self.configure()?;
        let m = &self.w.elbi;
        m.write(e::LTSSM, e::Training(1));
        let t = &self.cfg.timeouts;
        wait::field(
            h,
            Wait::Link,
            m,
            e::STATE,
            e::Link::LTSSM,
            u32::from(Ltssm::L0.0),
            t.link,
        )
        .await?;
        if self.speed != LinkSpeed::Gt2_5 {
            delay(h, t.settle).await;
        }
        wait::until(h, Wait::Stable, t.link, || match atu::link(m) {
            Ok(state) => state.stable().then_some(Ok(())),
            Err(err) => Some(Err(err)),
        })
        .await??;
        self.check_status()
    }
    pub(crate) async fn train(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        for attempt in 1..=self.cfg.retries.attempts {
            let last = attempt == self.cfg.retries.attempts;
            match self.train_once(h, op).await {
                Ok(status) => {
                    if status.speed == Some(self.speed) && status.width == self.width {
                        break;
                    }
                    if last {
                        if self.cfg.flags.contains(Flags::REQUIRE_TARGET) {
                            return Err(Fault::Downgrade {
                                speed: status.speed.map_or(0, LinkSpeed::code),
                                width: status.width,
                            }
                            .into());
                        }
                        break;
                    }
                }
                Err(Error::Timeout {
                    waiting_for: Wait::Link | Wait::Stable,
                    ..
                }) if !last => {}
                Err(err) => return Err(err),
            }
            self.vote(op, Resource::PerstReleased, false).await?;
            self.w.elbi.write(e::LTSSM, e::Training(0));
            self.vote(op, Resource::Override, false).await?;
            self.vote(op, Resource::PhyClocks, false).await?;
        }
        self.clear_interrupts()?;
        self.program_atu(h).await?;
        self.init_interrupts()?;
        self.w.elbi.write(e::TRANSFER_PENDING, 0);
        if self.cfg.port == Port::Dual {
            self.w.pcs.write(pcs::POWER, 0x3_00d5);
            read(&self.w.pcs, pcs::POWER)?;
        }
        verify(&self.w.elbi, e::TRANSFER_PENDING, 0, 1)?;
        self.vote(op, Resource::Irq, true).await?;
        Ok(())
    }
    /// Live LTSSM code.
    pub fn link(&self) -> Result<Ltssm> {
        self.running()?;
        atu::link(&self.w.elbi)
    }
    /// Negotiated link parameters.
    pub fn status(&self) -> Result<LinkStatus> {
        if !self.link()?.up() {
            return Err(Fault::Down.into());
        }
        self.check_status()
    }
    /// Read a hardware history entry by physical index (0–31). The
    /// hardware can update the history between calls.
    pub fn history(&self, index: u8) -> Result<History> {
        if !self.can_read_history() {
            return Err(Invalid::State.into());
        }
        if index >= 32 {
            return Err(Invalid::Index.into());
        }
        Ok(History::decode(read(
            &self.w.elbi,
            e::ENTRY.at(usize::from(index), 4),
        )?))
    }
}
