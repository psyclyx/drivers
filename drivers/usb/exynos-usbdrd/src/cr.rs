//! Parallel control-register port shared by USB and DP.
//! linux: `phy-exynos-snps-usbdp.c` cr_port_clear, cr_read, cr_write,
//! check_fw_update_done and phy_sram_ext_ld_done.
use crate::{
    Ack, Controller, Result, Wait,
    ctrl::{change, read},
    regs::combo as r,
};
use hw::{
    Diag, Mmio, Sleep,
    wait::{Paced, delay},
};

impl<M: Mmio> Controller<'_, M> {
    pub(crate) async fn edge(&self, h: &(impl Sleep + ?Sized), high: bool) -> Result<()> {
        change(&self.m.combo, r::PHY_CR_PARA_CON0, |v| {
            v.with(r::Cr::CLK, u32::from(high))
        })?;
        delay(h, self.cfg.timeouts.edge).await;
        Ok(())
    }
    async fn cycle(&self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        self.edge(h, true).await?;
        self.edge(h, false).await
    }
    async fn cr_clear(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.m.combo;
        m.write(r::PHY_CR_PARA_CON1, r::CrRead(0));
        m.write(r::PHY_CR_PARA_CON2, r::CrWrite(0));
        m.write(r::PHY_CR_PARA_CON0, r::Cr(0).with(r::Cr::SEL, 1));
        let mut poll = Paced::start(h, Wait::CrIdle, self.cfg.timeouts.cr);
        loop {
            self.cycle(h).await?;
            let val = read(m, r::PHY_CR_PARA_CON0)?;
            if !val.is_set(r::Cr::ACK) {
                return poll.ready(Ok(()));
            }
            poll.not_yet(val.0).await?;
        }
    }
    async fn acknowledged(&self, h: &(impl Sleep + Diag + ?Sized), ack: Ack) -> Result<()> {
        let mut poll = Paced::start(h, Wait::CrAck, self.cfg.timeouts.cr);
        loop {
            self.edge(h, true).await?;
            let v = read(&self.m.combo, r::PHY_CR_PARA_CON0)?;
            self.edge(h, false).await?;
            if ack == Ack::Posted || v.is_set(r::Cr::ACK) {
                return poll.ready(Ok(()));
            }
            poll.not_yet(v.0).await?;
        }
    }
    fn select(&self, addr: u16) -> Result<()> {
        change(&self.m.combo, r::PHY_CR_PARA_CON0, |v| {
            v.with(r::Cr::ADDR, u32::from(addr)).with(r::Cr::CLK, 1)
        })
    }
    pub(crate) async fn cr_write(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        addr: u16,
        data: u16,
        ack: Ack,
    ) -> Result<()> {
        let m = &self.m.combo;
        self.cr_clear(h).await?;
        self.select(addr)?;
        self.edge(h, false).await?;
        let value = r::CrWrite(0).with(r::CrWrite::DATA, u32::from(data));
        m.write(r::PHY_CR_PARA_CON2, value.with(r::CrWrite::EN, 1));
        self.cycle(h).await?;
        m.write(r::PHY_CR_PARA_CON2, value);
        self.acknowledged(h, ack).await
    }
    pub(crate) async fn cr_read(&self, h: &(impl Sleep + Diag + ?Sized), addr: u16) -> Result<u16> {
        let m = &self.m.combo;
        self.cr_clear(h).await?;
        self.select(addr)?;
        m.write(r::PHY_CR_PARA_CON1, r::CrRead(0).with(r::CrRead::EN, 1));
        self.edge(h, false).await?;
        self.edge(h, true).await?;
        m.write(r::PHY_CR_PARA_CON1, r::CrRead(0));
        self.edge(h, false).await?;
        self.acknowledged(h, Ack::Required).await?;
        let v = read(m, r::PHY_CR_PARA_CON1)?.0.to_be_bytes();
        Ok(u16::from_be_bytes([v[0], v[1]]))
    }
    pub(crate) async fn cr_change(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        addr: u16,
        clear: u16,
        set: u16,
    ) -> Result<()> {
        let v = self.cr_read(h, addr).await?;
        self.cr_write(h, addr, (v & !clear) | set, Ack::Required)
            .await
    }
    pub(crate) async fn sram_ready(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        patch: bool,
    ) -> Result<()> {
        let (cycles, what) = if patch {
            (8, Wait::Patch)
        } else {
            (10, Wait::Sram)
        };
        let mut poll = Paced::start(h, what, self.cfg.timeouts.sram);
        loop {
            for _ in 0..cycles {
                self.cycle(h).await?;
            }
            let val = read(&self.m.combo, r::PHY_SRAM_CON)?;
            if val.is_set(r::Sram::INIT_DONE) {
                return poll.ready(Ok(()));
            }
            poll.not_yet(val.0).await?;
        }
    }
}
