//! Simulated thermal-zone consumer for a CP report feed.
#![forbid(unsafe_code)]
use cp_thermal::{Config, Report, Update};
use thermal::Zones;

/// Integration errors observed by the zone consumer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Consumer removed.
    Gone,
    /// Missing registration, stale reading or wrong ordering.
    Order,
}
/// Checks notification order against the controller's published cache.
pub struct Model {
    config: Config,
    enabled: u16,
    gone: bool,
    /// Triggered policy evaluations in order.
    pub notifications: Vec<Report>,
}
impl Model {
    /// Initially disabled thermal zones.
    pub fn new(config: Config) -> Result<Self, Fault> {
        config.validate().map_err(|_| Fault::Order)?;
        Ok(Self {
            config,
            enabled: 0,
            gone: false,
            notifications: Vec::new(),
        })
    }
    /// Initial registration map.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Current zone mask.
    pub const fn enabled(&self) -> u16 {
        self.enabled
    }
    /// Remove the thermal consumer.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Check one event and record any immediate update.
    pub fn apply(&mut self, c: &impl Zones<Id = u8>, event: Update) -> Result<(), Fault> {
        if self.gone {
            return Err(Fault::Gone);
        }
        let r = event.report;
        if r.sensor >= self.config.sensors
            || c.cached_temperature(r.sensor) != Some(r.milli_celsius)
        {
            return Err(Fault::Order);
        }
        let bit = 1 << r.sensor;
        let bound = self.config.registered & bit != 0;
        if event.enable != (bound && self.enabled & bit == 0)
            || event.notify != (bound && r.trigger)
        {
            return Err(Fault::Order);
        }
        if event.enable {
            self.enabled |= bit;
        }
        if event.notify {
            self.notifications.push(r);
        }
        Ok(())
    }
    /// Verify invalidation and disable the selected zones.
    pub fn disable(&mut self, c: &impl Zones<Id = u8>, mask: u16) -> Result<(), Fault> {
        if self.gone {
            return Err(Fault::Gone);
        }
        if mask & !self.enabled != 0 {
            return Err(Fault::Order);
        }
        for i in 0..self.config.sensors {
            if mask & (1 << i) != 0 && c.cached_temperature(i).is_some() {
                return Err(Fault::Order);
            }
        }
        self.enabled &= !mask;
        Ok(())
    }
}
