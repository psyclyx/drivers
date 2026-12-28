//! Monitors and the firmware that runs them.
#![forbid(unsafe_code)]
use coresight_uetm::{Firmware, Kind, Unit, wire};
use hw::ByteSource;
use sim::{Ctx, Device, Presence, Width};

/// Registers of one monitor.
pub struct Model {
    presence: Presence,
    /// Register image as written.
    pub words: [u64; 54],
}
impl Model {
    /// A window of this many bytes.
    pub const fn new(bytes: usize) -> Self {
        Self {
            presence: Presence::new(bytes),
            words: [0; 54],
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(4096)
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.words.get(o / 8).copied().unwrap_or(0))
    }
    fn mmio_write(&mut self, _: &mut Ctx, o: usize, w: Width, v: u64) {
        assert_eq!((w, o % 8), (Width::W64, 0), "64-bit registers only");
        if self.presence.accepts(o, w)
            && let Some(r) = self.words.get_mut(o / 8)
        {
            *r = v;
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// Request to the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Call {
    /// Read a parameter.
    Get(u32),
    /// Take over the registers of a monitor.
    Set(u32),
    /// Start a monitor.
    Start(u32),
    /// Stop a monitor.
    Stop(u32),
}
/// The power firmware.
#[derive(Default)]
pub struct Scmi {
    /// Its monitors. `None` answers with an error.
    pub units: Vec<Option<Unit>>,
    /// Monitors whose registers it took over.
    pub ready: Vec<u32>,
    /// Running monitors.
    pub running: Vec<u32>,
    /// Everything it was asked.
    pub calls: Vec<Call>,
    /// Fail the call with this number. The flag says whether it runs anyway.
    pub fail: Option<(usize, hw::Kind, bool)>,
    /// Never answer the call with this number, but run it.
    pub hang: Option<usize>,
    /// Everything from this call on finds the firmware gone.
    pub vanish_at: Option<usize>,
}
impl Scmi {
    /// The twelve monitors of the SM8850: six cores and two, each cluster
    /// with an uncore and a matrix monitor.
    pub fn canoe() -> Self {
        let mut units = Vec::new();
        let mut add = |kind, cluster, core| {
            let index = units.len() as u32;
            units.push(Some(Unit {
                index,
                kind,
                base: 0x1200_0000 + u64::from(index) * 0x1000,
                size: 0x1000,
                cluster,
                core,
            }));
        };
        for cluster in 0..2 {
            for core in 0..if cluster == 0 { 6 } else { 2 } {
                add(Kind::Core, cluster, core);
            }
            add(Kind::Uncore, cluster, 0);
            add(Kind::Matrix, cluster, 0);
        }
        Self {
            units,
            ..Self::default()
        }
    }
    async fn call(&mut self, call: Call) -> Result<(), hw::Kind> {
        let n = self.calls.len();
        if self.vanish_at.is_some_and(|at| n >= at) {
            self.running.clear();
            return Err(hw::Kind::Gone);
        }
        self.calls.push(call);
        let failure = self.fail.filter(|f| f.0 == n);
        if failure.is_some_and(|f| !f.2) {
            return Err(failure.unwrap().1);
        }
        match call {
            Call::Set(i) => self.ready.push(i),
            Call::Start(i) => {
                if !self.ready.contains(&i) {
                    return Err(hw::Kind::Invalid);
                }
                self.running.push(i);
            }
            Call::Stop(i) => self.running.retain(|r| *r != i),
            Call::Get(_) => {}
        }
        if self.hang == Some(n) {
            core::future::pending::<()>().await;
        }
        failure.map_or(Ok(()), |f| Err(f.1))
    }
}
impl Firmware for Scmi {
    async fn get(&mut self, param: u32, request: &[u8], reply: &mut [u8]) -> Result<(), hw::Kind> {
        self.call(Call::Get(param)).await?;
        if param == wire::GET_COUNT {
            assert_eq!((request.len(), reply.len()), (0, 4));
            reply.copy_from_slice(&(self.units.len() as u32).to_le_bytes());
            return Ok(());
        }
        assert_eq!((param, request.len()), (wire::GET_RECORD, 4));
        let unit = self
            .units
            .get(request.u32_at(0) as usize)
            .copied()
            .flatten()
            .ok_or(hw::Kind::Invalid)?;
        reply.copy_from_slice(&record(unit));
        Ok(())
    }
    async fn set(&mut self, param: u32, value: &[u8]) -> Result<(), hw::Kind> {
        assert_eq!((param, value.len()), (wire::SET_CONFIG, 4));
        self.call(Call::Set(value.u32_at(0))).await
    }
    async fn start(&mut self, activity: u32, value: &[u8]) -> Result<(), hw::Kind> {
        assert_eq!((activity, value.len()), (wire::TRACE, 4));
        self.call(Call::Start(value.u32_at(0))).await
    }
    async fn stop(&mut self, activity: u32, value: &[u8]) -> Result<(), hw::Kind> {
        assert_eq!((activity, value.len()), (wire::TRACE, 4));
        self.call(Call::Stop(value.u32_at(0))).await
    }
}
/// Encode a record like the firmware.
pub fn record(unit: Unit) -> [u8; wire::RECORD] {
    let mut raw = [0; wire::RECORD];
    raw[0] = unit.kind as u8;
    raw[1..9].copy_from_slice(&unit.base.to_le_bytes());
    raw[9..13].copy_from_slice(&unit.size.to_le_bytes());
    raw[13] = unit.cluster;
    raw[14] = unit.core;
    raw
}
