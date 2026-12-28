//! The second PDC, which wakes the PCIe block out of its own sleep.
//! linux: drivers/soc/qcom/pcie-pdc.c.
use crate::{
    Error, Invalid, Result, Trigger,
    regs::{IRQ_CFG, IRQ_GP_SELECT, Pin as Cfg},
};
use hw::Mmio;

/// A GPIO and its way through the PDC. linux: struct irq_map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// GPIO of the pin controller.
    pub gpio: u16,
    /// Input of the multiplexer.
    pub input: u8,
    /// Pin of the PDC.
    pub pin: u8,
}
/// `pdc@b370000` of SM8850. The place of a route is its multiplexer.
/// linux: canoe_irq_map.
pub const SM8850: &[Route] = &[Route {
    gpio: 103,
    input: 63,
    pin: 10,
}];

/// The PDC of the PCIe block.
pub struct Pcie<M> {
    m: M,
    routes: &'static [Route],
}
impl<M: Mmio> Pcie<M> {
    /// Attach without an access. There is nothing to start.
    pub const fn new(m: M, routes: &'static [Route]) -> Self {
        Self { m, routes }
    }
    /// Let a GPIO wake the block, or stop it from doing so.
    /// linux: pcie_pdc_cfg_irq.
    pub fn configure(&mut self, gpio: u16, trigger: Trigger, on: bool) -> Result<()> {
        let (i, route) = self
            .routes
            .iter()
            .enumerate()
            .find(|(_, r)| r.gpio == gpio)
            .ok_or(Invalid::Gpio(gpio))?;
        let select = IRQ_GP_SELECT.at(i, 0x14);
        let input = if on { u32::from(route.input) } else { 0 };
        self.m.write(select, input);
        let r = IRQ_CFG.at(usize::from(route.pin), 4);
        let v = Cfg(0)
            .with(Cfg::TYPE, trigger as u32)
            .with(Cfg::ENABLE, u32::from(on));
        self.m.write(r, v);
        // Linux does not look. The block sleeps soon after, so the writes
        // must have arrived.
        if self.m.read(r) == Cfg(u32::MAX) {
            return Err(Error::Gone);
        }
        Ok(())
    }
}
