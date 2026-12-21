//! Gauge and pack EEPROM cycle retention on independent buses.
#[path = "cycles/history.rs"]
mod history;
use at24::{Chip, Config, Controller};
use at24_model::{EepromModel, Fault as MemoryFault};
use core::pin::pin;
use hw::{exec::step, time::ms};
use i2c::Addr;
use i2c_model::{PauseAfter, SimI2c};
use max77779::{Error, Fault, Gauge, Invalid, Sense, Timeouts, gauge::cycle_count, record::Cycles};
use max77779_model::{FG, Fault as Injection, ModelConfig, WordBank, Words};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const ADDR: Addr = Addr::new(0x54);
// Split a counter across two EEPROM pages.
const OFFSET: u32 = 15;

fn eeprom(storage: &mut SimI2c) -> &mut EepromModel {
    storage.bus.target_mut::<EepromModel>(ADDR).unwrap()
}
fn words(bus: &mut SimI2c) -> &mut Words {
    &mut bus.bus.target_mut::<WordBank>(FG).unwrap().device
}
struct Fixture {
    sim: Sim<FlatRegs>,
    bus: SimI2c,
    gauge: Gauge,
    storage: SimI2c,
    rom: Controller,
    cell: Cycles,
}
fn setup(value: u16, latency: u64) -> Fixture {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let bus = SimI2c::new(ModelConfig::default().bus());
    let gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let mut storage = SimI2c::default();
    let mut model = at24_model::ModelConfig::new(ADDR, Chip::C08, 16);
    model.cycle = ms(latency);
    at24_model::install(&mut storage.bus, model).unwrap();
    eeprom(&mut storage).data_mut()[15..17].copy_from_slice(&value.to_le_bytes());
    let mut cfg = Config::new(ADDR, Chip::C08);
    cfg.page_size = 16;
    let mut rom = Controller::new(cfg).unwrap();
    sim.run(rom.start(&mut storage, &sim)).unwrap();
    let cell = sim
        .run(Cycles::load(&mut rom, &mut storage, &sim, OFFSET))
        .unwrap();
    Fixture {
        sim,
        bus,
        gauge,
        storage,
        rom,
        cell,
    }
}
impl Fixture {
    fn refresh(&mut self) -> max77779::Result<u16> {
        self.sim
            .run(self.cell.refresh(&mut self.gauge, &mut self.bus, &self.sim))
    }
    fn flush(&mut self) -> max77779::Result<()> {
        self.sim
            .run(self.cell.flush(&mut self.rom, &mut self.storage, &self.sim))
    }
    fn restart(&mut self) {
        self.sim
            .run(self.rom.start(&mut self.storage, &self.sim))
            .unwrap();
    }
    fn secure(&mut self) {
        self.sim
            .run(self.gauge.secure(&mut self.bus, &self.sim))
            .unwrap();
        assert_eq!(words(&mut self.bus).reg[0xff] & 0xe, 0xe);
    }
}

#[test]
fn retain() {
    let mut f = setup(0xffff, 5);
    let at = f.storage.transfers;
    assert!(matches!(
        f.sim
            .run(Cycles::load(&mut f.rom, &mut f.storage, &f.sim, u32::MAX)),
        Err(Error::Invalid(Invalid::Range))
    ));
    assert_eq!(f.storage.transfers, at);
    assert_eq!(f.cell.quarters(), 0);
    words(&mut f.bus).reg[0x17] = 0;
    assert_eq!(f.refresh(), Ok(0));
    assert!(!f.cell.dirty());
    f.flush().unwrap();
    assert_eq!(f.storage.transfers, at);
    words(&mut f.bus).reg[0x17] = 0x1fe;
    assert_eq!(f.refresh(), Ok(128));
    assert!(f.cell.dirty());
    f.flush().unwrap();
    let mem = eeprom(&mut f.storage);
    assert_eq!(mem.writes(), 2);
    assert_eq!(&mem.data()[14..18], &[0xff, 0xfe, 1, 0xff]);
    assert!(!f.cell.dirty());
    let at = f.storage.transfers;
    assert_eq!(f.refresh(), Ok(128));
    f.flush().unwrap();
    assert_eq!(at, f.storage.transfers);
    f.cell = f
        .sim
        .run(Cycles::load(&mut f.rom, &mut f.storage, &f.sim, OFFSET))
        .unwrap();
    words(&mut f.bus).reg[0x17] = 0;
    assert_eq!(f.refresh(), Ok(128));
    assert_eq!(words(&mut f.bus).reg[0x17], 0x1fe);
    assert!(!f.cell.dirty());
    let sample = f.sim.run(f.gauge.sample(&mut f.bus, &f.sim)).unwrap();
    assert_eq!(sample.cycle_count(), 128);
    assert_eq!(words(&mut f.bus).reg[0xff], 0x10e);
}

#[test]
fn interruption_during_restore() {
    for nth in 1..=16 {
        let mut f = setup(400, 0);
        {
            let mut bus = PauseAfter::new(&mut f.bus, nth);
            assert!(step(pin!(f.cell.refresh(&mut f.gauge, &mut bus, &f.sim))).is_pending());
        }
        assert_eq!(f.cell.quarters(), 400);
        assert!(!f.cell.dirty());
        f.secure();
        assert_eq!(f.refresh(), Ok(100));
        assert_eq!(words(&mut f.bus).reg[0x17], 400);
        assert_eq!(words(&mut f.bus).reg[0xff], 0x10e);
    }
}

#[test]
fn torn_writes() {
    for nth in 1..=5 {
        let mut f = setup(0x00ff, 0);
        words(&mut f.bus).reg[0x17] = 0x0101;
        assert_eq!(f.refresh(), Ok(64));
        {
            let mut bus = PauseAfter::new(&mut f.storage, nth);
            assert!(step(pin!(f.cell.flush(&mut f.rom, &mut bus, &f.sim))).is_pending());
        }
        assert!(f.cell.dirty());
        assert_eq!(f.cell.quarters(), 257);
        f.restart();
        // The in-memory value remains authoritative through a gauge loss.
        words(&mut f.bus).reg[0x17] = 0;
        assert_eq!(f.refresh(), Ok(64));
        assert_eq!(words(&mut f.bus).reg[0x17], 257);
        f.flush().unwrap();
        assert_eq!(&eeprom(&mut f.storage).data()[15..17], &[1, 1]);
        assert!(!f.cell.dirty());
    }
}

#[test]
fn faults() {
    let mut f = setup(400, 0);
    for (bits, error) in [(8, Fault::Missing), (2, Fault::Reset)] {
        words(&mut f.bus).reg[0] = bits;
        assert_eq!(f.refresh(), Err(error.into()));
        assert_eq!(words(&mut f.bus).reg[0x17], 56);
    }
    words(&mut f.bus).reg[0] = 0;
    words(&mut f.bus).inject(Some(Injection::Ignore(0x17)));
    assert_eq!(f.refresh(), Err(Fault::Mismatch(0x17).into()));
    assert_eq!(words(&mut f.bus).reg[0xff], 0x10e);
    words(&mut f.bus).reg[0x17] = 0xffff;
    assert_eq!(f.refresh(), Err(Fault::Counter.into()));
    assert!(!f.cell.dirty());
    words(&mut f.bus).reg[0x17] = 456;
    assert_eq!(f.refresh(), Ok(114));
    eeprom(&mut f.storage).inject(MemoryFault::Corrupt);
    assert!(f.flush().is_err());
    assert!(f.cell.dirty());
    f.restart();
    f.flush().unwrap();
    assert_eq!(eeprom(&mut f.storage).data()[15..17], 456u16.to_le_bytes());
    words(&mut f.bus).reg[0x17] = 458;
    assert_eq!(f.refresh(), Ok(115));
    f.storage.vanish();
    assert_eq!(f.flush(), Err(Error::Gone));
    assert!(f.cell.dirty());
    f.bus.vanish();
    assert_eq!(f.refresh(), Err(Error::Gone));
}

#[test]
fn futures() {
    let mut f = setup(1, 0);
    let hal = hw::NopHal;
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    {
        let future = Cycles::load(&mut f.rom, &mut bus, &hal, OFFSET);
        hw::testing::assert_send(&future);
        println!("read cycles {}", size_of_val(&future));
    }
    {
        let future = f.cell.refresh(&mut f.gauge, &mut bus, &hal);
        hw::testing::assert_send(&future);
        println!("restore cycles {}", size_of_val(&future));
    }
    {
        let future = f.cell.flush(&mut f.rom, &mut bus, &hal);
        hw::testing::assert_send(&future);
        println!("save cycles {}", size_of_val(&future));
    }
}

proptest! {
    #[test]
    fn rounding(raw:u16){
        let expected=(u32::from(raw)*25+50)/100;
        prop_assert_eq!(u32::from(cycle_count(raw)),expected);
    }
    #[test]
    fn monotonic(stored:u16,live in 0..u16::MAX){
        let mut f=setup(stored,0);
        words(&mut f.bus).reg[0x17]=live;
        let saved=if stored==u16::MAX{0}else{stored};
        let value=live.max(saved);
        prop_assert_eq!(f.refresh(),Ok(cycle_count(value)));
        prop_assert_eq!(f.cell.quarters(),value);
        prop_assert_eq!(words(&mut f.bus).reg[0x17],value);
        prop_assert_eq!(f.cell.dirty(),value>saved);
    }
}
