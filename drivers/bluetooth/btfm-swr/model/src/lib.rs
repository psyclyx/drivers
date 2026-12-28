//! WCN radio on a SoundWire link. A reset takes it off the link until
//! it has been looked for a few times, then it returns at a new number.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use soundwire::{Bus, Id, Manager, Number, Port, Schedule, wire};
use soundwire_model::{Memory, Model, Peripheral};

/// Enumeration behavior.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Identity of the radio.
    pub id: Id,
    /// Number at first.
    pub first: Number,
    /// Number after a reset.
    pub second: Number,
    /// Accesses that find nobody after a reset.
    pub absent: usize,
}
impl ModelConfig {
    /// Same number before and after, back at the third look.
    #[must_use]
    pub const fn new(id: Id) -> Self {
        Self {
            id,
            first: Number::FIRST,
            second: Number::FIRST,
            absent: 2,
        }
    }
}
/// One-shot faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next schedule is applied, but reported as failed.
    Late,
    /// The next schedule is refused.
    Refuse,
    /// The radio does not return after the next reset.
    Lost,
}
/// Link with one radio.
pub struct Radio {
    cfg: ModelConfig,
    fault: Option<Fault>,
    away: Option<usize>,
    generation: u64,
    /// The link.
    pub link: Model<Memory>,
    /// Resets seen.
    pub resets: usize,
    /// Schedules applied.
    pub schedules: usize,
}
impl Radio {
    /// Radio attached at its first number.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut link = Model::new(soundwire_model::ModelConfig::default());
        link.attach(Peripheral::new(cfg.first, cfg.id, Memory::default()));
        Self {
            cfg,
            fault: None,
            away: None,
            generation: 0,
            link,
            resets: 0,
            schedules: 0,
        }
    }
    /// Settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Arm a fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the link for good.
    pub fn vanish(&mut self) {
        self.link.vanish();
    }
    /// Enabled channels of a port on the radio, zero if it is away.
    #[must_use]
    pub fn channels(&self, port: Port) -> u8 {
        let mut nodes = self.link.devices.values();
        nodes.next().map_or(0, |d| d.channels(port))
    }
    fn access(&mut self) {
        match self.away {
            Some(0) => {
                self.away = None;
                self.generation += 1;
                self.link.attach(Peripheral::new(
                    self.cfg.second,
                    self.cfg.id,
                    Memory::default(),
                ));
            }
            Some(usize::MAX) | None => {}
            Some(n) => self.away = Some(n - 1),
        }
    }
}
impl Bus for Radio {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        Some(self.generation)
    }
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> impl Future<Output = Result<u8, Kind>> {
        self.access();
        self.link.read(h, device, reg)
    }
    async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> Result<(), Kind> {
        self.access();
        let done = self.link.write(h, device, reg, value).await;
        if reg == wire::CONTROL && value & wire::RESET != 0 {
            self.resets += 1;
            self.link.devices.clear();
            self.away = Some(if self.fault == Some(Fault::Lost) {
                usize::MAX
            } else {
                self.cfg.absent
            });
        }
        done
    }
}
impl Manager for Radio {
    async fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        schedule: Schedule<'_>,
    ) -> Result<(), Kind> {
        let fault = self.fault.take();
        if fault == Some(Fault::Refuse) {
            return Err(Kind::Device);
        }
        self.link.configure(h, schedule).await?;
        self.schedules += 1;
        if fault == Some(Fault::Late) {
            return Err(Kind::Timeout);
        }
        Ok(())
    }
}
