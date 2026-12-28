//! State manager program, wrapper, PHY, equalization and training.
//! linux: `pci-msm.c` msm_pcie_cesta_load_sm_seq, msm_pcie_enable_link,
//! pcie_phy_init, msm_pcie_link_train, msm_pcie_config_core_preset,
//! msm_pcie_config_controller_phy and msm_pcie_config_controller.
use crate::{
    Bus, Controller, Fault, LinkSpeed, LinkStatus, Performance, Request, Reset, Result,
    Unsupported, Wait, bus,
    ctrl::{modify, read},
    irq::ENABLED,
    regs::{dbi as d, elbi as e, parf as p, phy},
};
use hw::{
    Diag, Mmio, PciConfig, Sleep,
    time::us,
    wait::{self, delay},
};
use pci::{ConfigSpace, regs as c};

impl<M: Mmio> Controller<'_, M> {
    /// The state manager keeps its program only while the subsystem has
    /// power, so load it on every start.
    pub(crate) fn load_sequencer(&self) -> Result<()> {
        let m = &self.w.manager;
        let start = self.cfg.sequencer.start();
        let value = m.read32(start);
        if value == u32::MAX {
            return Err(crate::Error::Gone);
        }
        for (offset, word) in self.cfg.sequencer.words() {
            m.write32(offset, word);
        }
        m.write32(start, value | 1);
        Ok(())
    }
    fn wrapper(&self) -> Result<()> {
        let m = &self.w.parf;
        let version = read(m, p::VERSION)?;
        m.write(p::DEVICE_TYPE, p::ROOT_COMPLEX);
        modify(m, p::PM_CTRL, |x| x.without(p::Pm::REFUSE_L1))?;
        modify(m, p::PHY_CTRL, |x| x.without(p::Phy::POWER_DOWN))?;
        m.write(p::SYS_CTRL, p::Sys(p::SYS_ROOT));
        modify(m, p::CLOCK_RESET, |x| x.with(p::ClockReset::ENABLE, 1))?;
        m.write(p::INT_CLEAR, ENABLED);
        m.write(p::INT_MASK, ENABLED);
        // Decode the port's own windows once, without mirrors above them.
        m.write(p::DBI_BASE, self.cfg.ecam as u32);
        m.write(p::DBI_BASE_HIGH, (self.cfg.ecam >> 32) as u32);
        m.write(p::ATU_BASE, self.cfg.atu as u32);
        m.write(p::ATU_BASE_HIGH, (self.cfg.atu >> 32) as u32);
        m.write(p::SPACE, 0);
        m.write(p::SPACE_HIGH, p::SPACE_TOP);
        modify(m, p::WRITE_HALT, |x| x.without(p::WriteHalt::ENABLE))?;
        modify(m, p::READ_HALT, |x| x.without(p::Halt::ENABLE))?;
        modify(m, p::REQUESTER_HALT, |x| x.without(p::Halt::ENABLE))?;
        modify(m, p::INT2_TYPE, |x| {
            x.without(p::Second::BANDWIDTH)
                .without(p::Second::AUTONOMOUS)
        })?;
        modify(m, p::CONFIG3, |x| {
            let x = x.without(p::Config3::VETO);
            if version < p::VERSION_UPCONFIGURE {
                x.with(p::Config3::UPCONFIGURE, 1)
            } else {
                x
            }
        })
    }
    async fn calibrate(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.w.phy;
        m.write(phy::POWER_DOWN, phy::POWER_UP);
        for w in self.cfg.phy.iter() {
            m.write32(usize::from(w.offset), w.value);
            delay(h, us(u64::from(w.delay_us))).await;
        }
        delay(h, self.cfg.timeouts.settle).await;
        wait::bit(
            h,
            Wait::Phy,
            m,
            phy::STATUS,
            phy::Status::BUSY,
            false,
            self.cfg.timeouts.phy,
        )
        .await?;
        Ok(())
    }
    fn unlock(&self, open: bool) -> Result<()> {
        modify(&self.w.ecam, d::MISC, |x| {
            x.with(d::Misc::RO_WRITE, u32::from(open))
        })
    }
    /// The port has no message table behind its MSI-X capability.
    fn unlink_msix(&self) {
        let bus = Bus::new(&self.w, &self.cfg);
        let port = bus.function(Bus::<M>::ROOT);
        let mut link = c::PCI_CAPABILITY_LIST;
        for cap in hw::pci::Capabilities::new(&port) {
            if cap.id == c::PCI_CAP_ID_MSIX {
                port.write8(link, cap.next);
                return;
            }
            link = u16::from(cap.offset) + 1;
        }
    }
    fn header(&self) -> Result<()> {
        let m = &self.w.ecam;
        modify(m, d::CLASS, |x| {
            x.with(d::Class::CODE, u32::from(c::PCI_CLASS_BRIDGE_PCI) << 8)
        })?;
        modify(m, d::BRIDGE, |x| x.with(d::Bridge::PIN, 1))?;
        self.unlink_msix();
        self.presets()
    }
    /// One hint word for each two lanes at Gen3, four at Gen4.
    fn presets(&self) -> Result<()> {
        let cap = read(&self.w.ecam, d::LINK_CAP)?;
        let bus = Bus::new(&self.w, &self.cfg);
        let port = bus.function(Bus::<M>::ROOT);
        for (speed, id, offset, lanes) in [
            (LinkSpeed::Gt8, c::PCI_EXT_CAP_ID_SECPCI, 0xc, 2),
            (LinkSpeed::Gt16, c::PCI_EXT_CAP_ID_PL_16GT, 0x20, 4),
        ] {
            if cap.get(d::Cap::SPEED) < u32::from(speed.code()) {
                break;
            }
            let table = hw::pci::find_ext_capability(&port, id).ok_or(Unsupported::Capability)?;
            for i in 0..(cap.get(d::Cap::WIDTH) as u16).div_ceil(lanes) {
                table.write32(&port, offset + i * 4, self.cfg.equalization.presets);
            }
        }
        Ok(())
    }
    fn equalization(&self) -> Result<()> {
        let m = &self.w.ecam;
        let eq = self.cfg.equalization;
        let max = read(m, d::LINK_CAP)?.get(d::Cap::SPEED);
        for shadow in 0..=max.min(4).saturating_sub(3) {
            if max < 3 {
                break;
            }
            modify(m, d::GEN3, |x| x.with(d::Gen3::RATE, shadow))?;
            modify(m, d::EQ_CONTROL, |x| {
                x.with(d::EqControl::PRESETS, u32::from(eq.requests))
            })?;
            modify(m, d::GEN3, |x| x.without(d::Gen3::NONCOMPLIANT))?;
            modify(m, d::EQ_CHANGE, |x| {
                x.with(d::EqChange::MIN_PHASE23, u32::from(eq.min_phase23))
            })?;
        }
        Ok(())
    }
    fn core(&self) -> Result<()> {
        let m = &self.w.ecam;
        let max = read(m, d::LINK_CAP)?.get(d::Cap::SPEED) as u8;
        if max < self.cfg.speed.code() {
            return Err(Unsupported::Speed { max }.into());
        }
        modify(m, d::LANE_SKEW, |x| x | d::UPCONFIGURE)?;
        modify(m, d::GEN2, |x| x.with(d::Gen2::LANES, 1))?;
        self.equalization()?;
        self.unlock(true)?;
        let header = self.header();
        self.unlock(false)?;
        header?;
        modify(m, d::LINK_CONTROL2, |x| {
            x.with(d::Target::SPEED, u32::from(self.cfg.speed.code()))
        })?;
        modify(m, d::DEVICE, |x| {
            x.with(d::Device::READ_REQUEST, u32::from(self.cfg.read_request))
        })
    }
    async fn train(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<LinkStatus> {
        modify(&self.w.parf, p::LTSSM, |x| x.with(p::Training::ENABLE, 1))?;
        wait::until(h, Wait::Link, self.cfg.timeouts.link, || {
            match (read(&self.w.elbi, e::SYS_STTS), bus::up(&self.w)) {
                (Err(error), _) | (_, Err(error)) => Some(Err(error)),
                (Ok(s), Ok(true)) if s.is_set(e::Status::LINK_UP) => Some(Ok(())),
                _ => None,
            }
        })
        .await??;
        Ok(LinkStatus::decode(read(&self.w.ecam, d::LINK_STATUS)?))
    }
    fn map_streams(&self) -> Result<()> {
        let m = &self.w.parf;
        for i in 0..256 {
            m.write(p::STREAM.at(i, 4), p::Stream(0));
        }
        for (slot, entry) in self.streams.iter() {
            m.write(p::STREAM.at(usize::from(slot), 4), entry);
        }
        modify(m, p::STREAM_CONFIG, |x| x.without(p::StreamConfig::BYPASS))
    }
    fn reports(&self) -> Result<()> {
        let m = &self.w.ecam;
        modify(m, d::ACK, |x| x.with(d::Ack::COMMON_FTS, 1))?;
        m.write(d::AUX_FREQ, u32::from(self.cfg.aux_mhz));
        modify(m, d::BRIDGE, |x| {
            x.with(d::Bridge::PARITY, 1).with(d::Bridge::SERR, 1)
        })?;
        modify(m, d::DEVICE, |x| x.with(d::Device::ERRORS, 15))
    }
    /// From released core resets to a trained, routed link.
    pub(crate) async fn connect(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.wrapper()?;
        self.calibrate(h).await?;
        delay(h, self.cfg.endpoint).await;
        self.core()?;
        self.reset(op, Reset::Endpoint, false).await?;
        delay(h, self.cfg.timeouts.perst).await;
        let link = self.train(h).await?;
        let speed = match link.speed {
            Some(s) if link.width != 0 && s <= self.cfg.scaled => s,
            _ => {
                let status = read(&self.w.ecam, d::LINK_STATUS)?;
                return Err(Fault::Link { status }.into());
            }
        };
        if speed < self.cfg.scaled {
            modify(&self.w.ecam, d::LINK_CONTROL2, |x| {
                x.with(d::Target::SPEED, u32::from(speed.code()))
            })?;
            self.perform(op, Performance::Link(speed)).await?;
        }
        self.map_streams()?;
        self.reports()?;
        self.open_ecam()?;
        modify(&self.w.parf, p::MANAGER, |x| {
            x.with(p::Manager::CLKREQ, 1)
                .with(p::Manager::L1SS_TIMEOUT, 1)
        })
    }
}
