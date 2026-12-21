//! Simulated connector with an unloaded detection interval and thermal cache.
#![forbid(unsafe_code)]
use charger::{Gate, GateMode};
use core::time::Duration;
use hw::{Diag, Instant, Kind, Sleep, time::ms};
use usbc_cooling::Intervals;
/// Intervals for a deterministic example.
pub const TEST: Intervals = Intervals {
    poll: ms(30),
    connected: ms(10),
    unplug: ms(40),
};
/// Sensor cache. Zone zero monitors the connector.
#[derive(Default)]
pub struct Sensor(pub Option<i32>);
impl thermal::Zones for Sensor {
    type Id = u8;
    fn cached_temperature(&self, id: u8) -> Option<i32> {
        if id == 0 { self.0 } else { None }
    }
}
/// Electrical presence and gate programming.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// Change inhibit or contact detection.
    Set(GateMode),
    /// Request the current plug state.
    Read,
}
/// Simulated external port.
pub struct Port {
    /// Actual gate state.
    pub mode: GateMode,
    /// Physical contact.
    pub cc: bool,
    /// Independently driven VBUS.
    pub vbus: bool,
    /// Transport latency.
    pub latency: Duration,
    /// Earliest negative contact sample.
    pub settling: Duration,
    /// Time and purpose of attempted operations.
    pub log: Vec<(Instant, Operation)>,
    /// One-based operation number and failure to inject.
    pub fault: Option<(usize, Kind)>,
    ready: Instant,
    presence: sim::Presence,
}
impl Default for Port {
    fn default() -> Self {
        Self {
            mode: GateMode::Open,
            cc: false,
            vbus: false,
            latency: Duration::ZERO,
            settling: TEST.connected,
            log: Vec::new(),
            fault: None,
            ready: Instant::ZERO,
            presence: sim::Presence::new(1),
        }
    }
}
impl Port {
    async fn access<H: Sleep + ?Sized>(&mut self, h: &H, op: Operation) -> Result<(), Kind> {
        self.log.push((h.now(), op));
        hw::wait::delay(h, self.latency).await;
        if let Some((n, k)) = self.fault
            && self.log.len() == n
        {
            if k == Kind::Gone {
                self.presence.vanish();
            }
            return Err(k);
        }
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
}
impl Gate<()> for Port {
    type Error = Kind;
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        mode: GateMode,
    ) -> Result<(), Kind> {
        self.access(h, Operation::Set(mode)).await?;
        if mode != GateMode::Block && self.mode != GateMode::Block {
            return Err(Kind::Invalid);
        }
        self.mode = mode;
        if mode == GateMode::Detect {
            self.ready = h.now() + self.settling;
        }
        Ok(())
    }
    async fn plugged<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
    ) -> Result<bool, Kind> {
        self.access(h, Operation::Read).await?;
        if self.mode == GateMode::Block {
            return Err(Kind::Invalid);
        }
        if self.cc || self.vbus {
            return Ok(true);
        }
        if self.mode == GateMode::Detect && h.now() < self.ready {
            return Err(Kind::Device);
        }
        Ok(false)
    }
}
