//! Synthetic SSC firmware and the TCSR arbitration device.
#![forbid(unsafe_code)]
use core::cell::Cell;
use hw::{BusAddr, DmaBuffer};
use oplus_sensors::{
    feedback::Event,
    layout::{Algorithm, Hardware, Sensor, Source, Virtual},
    sm8850,
};
pub use qcom_smem_model::{ModelConfig, firmware};
use rpmh_stats::Record;
use sim::{Ctx, Device, Width};

/// One incorrect out-of-band length or a fault on the hardware lock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Report the supplied count regardless of the published events.
    Count(usize),
    /// Inject arbitration failure in the SMEM lock.
    Lock(qcom_smem_model::Fault),
}
/// Peer and SMEM arbitration.
pub struct Model {
    lock: qcom_smem_model::Model,
    count: Option<usize>,
}
impl Model {
    /// Initialize the simulated SMEM lock.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            lock: qcom_smem_model::Model::new(cfg),
            count: None,
        }
    }
    /// Lock configuration at construction.
    pub const fn config(&self) -> ModelConfig {
        self.lock.config()
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Count(n) => self.count = Some(n),
            Fault::Lock(f) => self.lock.inject(f),
        }
    }
    /// Remove the link's MMIO window. The SMEM lock owns the single
    /// [`sim::Presence`] used by both readers and writers.
    pub fn vanish(&mut self) {
        self.lock.vanish();
    }
    /// Inspect one host-written sensor using independent C layout constants.
    pub fn sensor(cx: &mut Ctx, base: BusAddr, sensor: Sensor, source: Source) -> Hardware {
        let bus = cx.bus();
        let vector = base.0 + 4 + 372 * (sensor as u64);
        assert_eq!(bus.read_u32_le(BusAddr(vector)), sensor as u32);
        let addr = vector + 4 + 184 * (source as u64);
        let mut header = [0; 4];
        bus.read(BusAddr(addr), &mut header);
        let word = |i: usize| {
            bus.read_u32_le(BusAddr(addr + 4 + i as u64 * 4))
                .cast_signed()
        };
        Hardware {
            name: header[0],
            bus: header[1],
            direction: header[2],
            irq: header[3],
            registers: core::array::from_fn(word),
            parameters: core::array::from_fn(|i| word(i + 10)),
            features: core::array::from_fn(|i| word(i + 35)),
        }
    }
    /// Inspect a virtual sensor.
    pub fn algorithm(cx: &mut Ctx, base: BusAddr, algorithm: Algorithm) -> Virtual {
        let bus = cx.bus();
        let addr = base.0 + 4096 + 84 * (algorithm as u64);
        assert_eq!(bus.read_u32_le(BusAddr(addr)), algorithm as u32);
        let word = |i: usize| {
            bus.read_u32_le(BusAddr(addr + 4 + i as u64 * 4))
                .cast_signed()
        };
        Virtual {
            algorithm,
            parameters: core::array::from_fn(word),
            features: core::array::from_fn(|i| word(i + 15)),
        }
    }
    /// Publish feedback and return the count to pass to the controller.
    pub fn feedback(&mut self, cx: &mut Ctx, base: BusAddr, events: &[Event]) -> usize {
        assert!(events.len() <= 109);
        let bus = cx.bus();
        for (i, event) in events.iter().enumerate() {
            let at = base.0 + 20 * i as u64;
            bus.write_u32_le(BusAddr(at), 0x55aa_0000 | u32::from(event.id));
            bus.write_u32_le(BusAddr(at + 4), event.count);
            for (j, n) in event.details.iter().enumerate() {
                bus.write_u32_le(BusAddr(at + 8 + 4 * j as u64), n.cast_unsigned());
            }
        }
        self.count.take().unwrap_or(events.len())
    }
    /// The same with the records of SM8850.
    pub fn feedback_sm8850(
        &mut self,
        cx: &mut Ctx,
        base: BusAddr,
        events: &[sm8850::Event],
    ) -> usize {
        assert!(events.len() <= 109);
        let bus = cx.bus();
        for (i, event) in events.iter().enumerate() {
            let at = base.0 + 32 * i as u64;
            bus.write_u32_le(BusAddr(at), 0x55aa_0000 | u32::from(event.id));
            bus.write_u32_le(BusAddr(at + 4), event.count);
            bus.write_u32_le(BusAddr(at + 8), event.name);
            for (j, n) in event.details.iter().enumerate() {
                bus.write_u32_le(BusAddr(at + 12 + 4 * j as u64), n.cast_unsigned());
            }
        }
        self.count.take().unwrap_or(events.len())
    }
    /// Update one subsystem's RPMh accounting.
    pub fn master(cx: &mut Ctx, base: BusAddr, record: Record) {
        let bus = cx.bus();
        bus.write_u32_le(base, record.version);
        bus.write_u32_le(BusAddr(base.0 + 4), record.count);
        bus.write_u64_le(BusAddr(base.0 + 8), record.last_entered);
        bus.write_u64_le(BusAddr(base.0 + 16), record.last_exited);
        bus.write_u64_le(BusAddr(base.0 + 24), record.accumulated);
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        self.lock.mmio_read(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        self.lock.mmio_write(cx, offset, width, value);
    }
}
/// Firmware that changes its counter at consecutive host synchronizations.
/// The underlying DMA object still handles ordinary accesses.
pub struct Updating<D> {
    inner: D,
    limit: u32,
    observed: Cell<u32>,
}
impl<D> Updating<D> {
    /// Update the count at most `limit` times.
    pub const fn new(inner: D, limit: u32) -> Self {
        Self {
            inner,
            limit,
            observed: Cell::new(0),
        }
    }
}
impl<D: DmaBuffer> DmaBuffer for Updating<D> {
    fn bus_addr(&self) -> BusAddr {
        self.inner.bus_addr()
    }
    fn len(&self) -> usize {
        self.inner.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.inner.read_bytes(offset, dst);
        if offset == 4 && dst.len() == 4 {
            dst.copy_from_slice(&self.observed.get().to_le_bytes());
        }
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.inner.write_bytes(offset, src);
    }
    fn sync_for_device(&self, offset: usize, len: usize) {
        self.inner.sync_for_device(offset, len);
    }
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        self.inner.sync_for_cpu(offset, len);
        self.observed
            .set(self.observed.get().saturating_add(1).min(self.limit));
    }
}
