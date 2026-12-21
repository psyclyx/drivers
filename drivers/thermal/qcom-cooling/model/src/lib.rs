//! RPM and regulator thermal targets. Simulate failure before applying
//! a request or after the firmware accepts it.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Diag, Kind, Sleep};
use regulator::{Level, Standby};
use rpm::{Resource, Rpm, Set, Value, Vote};
use sim::Presence;

/// Simulated response latency.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Delay between application and acknowledgement.
    pub delay: Duration,
}
/// A failure on the next operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// No effect on the device.
    Reject,
    /// Missing acknowledgement after application.
    Lost,
}
/// Applied rail slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    /// This client needs its rail powered.
    pub enabled: bool,
    /// Requested performance level.
    pub level: u16,
}
/// Two endpoints at one emulated power manager.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Injection>,
    /// In-memory RPM context view.
    pub firmware: rpm_model::Model,
    /// Submitted rail requests, including withdrawals.
    pub slots: Vec<Option<Slot>>,
}
impl Model {
    /// Unconfigured endpoints.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            fault: None,
            firmware: rpm_model::Model::default(),
            slots: Vec::new(),
        }
    }
    /// Initial settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Fail the next submission.
    pub fn inject(&mut self, fault: Injection) {
        self.fault = Some(fault);
    }
    /// Disconnect both endpoints.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Read back the applied temperature band.
    #[must_use]
    pub fn band(&self) -> Option<u32> {
        match self.firmware.get(
            Set::Active,
            qcom_cooling::target::RESOURCE,
            qcom_cooling::target::KEY,
        ) {
            Some(Value::Word(w)) => Some(w),
            _ => None,
        }
    }
    fn accept(&self) -> Result<(), Kind> {
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
    fn submit(&mut self) -> Result<bool, Kind> {
        self.accept()?;
        match self.fault.take() {
            Some(Injection::Reject) => Err(Kind::Device),
            Some(Injection::Lost) => Ok(false),
            None => Ok(true),
        }
    }
    async fn ack<H: Sleep + ?Sized>(&self, h: &H, reply: bool) -> Result<(), Kind> {
        hw::wait::delay(h, self.cfg.delay).await;
        if reply { Ok(()) } else { Err(Kind::Timeout) }
    }
    async fn rail<H: Sleep + ?Sized>(&mut self, h: &H, slot: Option<Slot>) -> Result<(), Kind> {
        let reply = self.submit()?;
        self.slots.push(slot);
        self.ack(h, reply).await
    }
}
impl Rpm for Model {
    type Error = Kind;
    async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        r: Resource,
        values: &[Vote],
    ) -> Result<(), Kind> {
        if set != Set::Active
            || r.kind != 0x6d72_6874
            || r.id != 0
            || !matches!(
                values,
                [Vote {
                    key: 1,
                    value: Value::Word(1..=7)
                }]
            )
        {
            return Err(Kind::Invalid);
        }
        let reply = self.submit()?;
        self.firmware.apply(set, r, values)?;
        self.ack(h, reply).await
    }
}
impl Level for Model {
    type Error = Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        self.rail(
            h,
            (level > 0).then_some(Slot {
                enabled: true,
                level,
            }),
        )
        .await
    }
}
impl Standby for Model {
    async fn standby<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        self.rail(
            h,
            Some(Slot {
                enabled: false,
                level,
            }),
        )
        .await
    }
}
