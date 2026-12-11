//! Shared scaffolding for the scenario tests: a simulated HID-over-I2C
//! device on the ideal adapter `SimI2c`, a `sim::Sim` as the clock
//! and executor, and the shortened bounds the fault tests run with.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::Bound;
use i2c::{Addr, Client};
use i2c_hid::{Config, HidDesc, I2cHid, ResetAck, Timeouts};
use i2c_hid_model::{I2cHidModel, ModelConfig, regs};
use i2c_model::{BusEvent, SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

/// The clock: the device lives on the I2C bus, so the Sim's own device
/// is an empty register file.
pub type S = Sim<FlatRegs>;

/// Where the device sits.
pub const ADDR: Addr = Addr::new(0x2c);

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
pub fn us(n: u64) -> Duration {
    Duration::from_micros(n)
}

/// Linux's bounds (the delays are what the tests check; virtual time
/// makes them free).
pub fn linux_cfg() -> Config {
    Config::new(regs::HID_DESC)
}

/// Linux's bounds with the reset acknowledgement wait shortened.
pub fn fast() -> Timeouts {
    Timeouts {
        reset_ack: Bound::new(ms(50), ms(1)),
        ..Timeouts::LINUX
    }
}

/// A simulation around a model built from `cfg`, with Linux's defaults.
pub fn world(cfg: ModelConfig) -> (S, SimI2c, I2cHid) {
    world_with(cfg, linux_cfg())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, SimI2c, I2cHid) {
    let sim = Sim::new(FlatRegs::new(4), DMA_BASE);
    let bus = SimI2c::new(TargetBus::new().with(ADDR, I2cHidModel::new(cfg)));
    let dev = I2cHid::new(Client::new(ADDR), config).expect("valid address");
    (sim, bus, dev)
}

/// The device's interrupt line, as a test's interrupt controller sees it
/// at the simulation's current time.
pub fn attn(sim: &S) -> impl FnMut(&mut SimI2c) -> bool + Copy + '_ {
    move |b: &mut SimI2c| {
        b.bus.tick(sim.now());
        b.bus.irq_asserted(ADDR)
    }
}

/// The model.
pub fn model(bus: &mut SimI2c) -> &mut I2cHidModel {
    bus.bus
        .target_mut::<I2cHidModel>(ADDR)
        .expect("model attached")
}

/// Identify, parse (reset + report descriptor), start: what Linux'"'"'s probe
/// and `hid_add_device` do. Returns the descriptor and the report
/// descriptor.
pub fn bring_up(sim: &S, bus: &mut SimI2c, dev: &mut I2cHid) -> (HidDesc, Vec<u8>) {
    let desc = sim.run(dev.identify(bus, sim)).expect("identify");
    let mut rdesc = vec![0u8; 4096];
    let n = sim
        .run(dev.parse(bus, sim, attn(sim), &mut rdesc))
        .expect("parse");
    rdesc.truncate(n);
    sim.run(dev.start(bus, sim)).expect("start");
    (desc, rdesc)
}

/// Reset only (after identify), returning how it ended.
pub fn reset(sim: &S, bus: &mut SimI2c, dev: &mut I2cHid) -> ResetAck {
    sim.run(dev.reset(bus, sim, attn(sim))).expect("reset")
}

/// Every write transaction's bytes, in order (a START in write direction
/// to the device, the bytes written).
pub fn writes(bus: &SimI2c) -> Vec<Vec<u8>> {
    let mut out: Vec<Vec<u8>> = Vec::new();
    let mut cur: Option<Vec<u8>> = None;
    for e in bus.bus.events() {
        match *e {
            BusEvent::Start { read, .. } => {
                if let Some(w) = cur.take() {
                    out.push(w);
                }
                if !read {
                    cur = Some(Vec::new());
                }
            }
            BusEvent::Write { byte, .. } => {
                if let Some(w) = cur.as_mut() {
                    w.push(byte);
                }
            }
            BusEvent::Stop => {
                if let Some(w) = cur.take() {
                    out.push(w);
                }
            }
            BusEvent::Read(_) => {}
        }
    }
    out
}

/// The command-register writes (`[5, 0, ...]` on the default model).
pub fn commands(bus: &SimI2c) -> Vec<Vec<u8>> {
    let c = regs::COMMAND.to_le_bytes();
    writes(bus)
        .into_iter()
        .filter(|w| w.len() >= 4 && w[..2] == c)
        .collect()
}

pub const SET_POWER_ON: [u8; 4] = [0x05, 0x00, 0x00, 0x08];
pub const SET_POWER_SLEEP: [u8; 4] = [0x05, 0x00, 0x01, 0x08];
pub const RESET: [u8; 4] = [0x05, 0x00, 0x00, 0x01];
