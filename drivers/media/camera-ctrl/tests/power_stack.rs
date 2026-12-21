//! Synthetic resource wiring. One simulated timeline advances GENI,
//! the PMIC, GDSC, GCC, TLMM and CCI. The second supply also has a
//! separately powered user. No firmware settings or machine data.
mod common;
use camera_ctrl::{
    Chip, Error, Fault, Result, Sensor,
    power::{Action, Ports, Sequence, State, Step},
};
use camera_ctrl_model::sensor::{ModelConfig as SensorConfig, SensorModel};
use clock::Demand;
use common::{ADDRESS, setup, table};
use gpio::{
    Bias, Line,
    output::{Checked, Local},
};
use hw::{Instant, Window, time::us};
use pm8008::{Controller as Pmic, Drive, Rail};
use pm8008_model::{ROUTING, bus, chip_enabled};
use qcom_cc::{
    Block, Config as ClockConfig, Controller as Clock, Inputs,
    gcc::{GCC_CAMSS_CCI_1_CLK as CONTROL, GCC_CAMSS_MCLK0_CLK as MASTER},
};
use qcom_cc_model::{Model as Gcc, Stall, Supplies};
use qcom_cci::{Config as CciConfig, Controller as Cci, Master::M0, Speed, Timing};
use qcom_cci_model::{CciModel, ModelConfig as CciOptions};
use qcom_gdsc::{Config as DomainConfig, Controller as Domain, Vote};
use qcom_gdsc_model::Model as DomainModel;
use qcom_geni::{Config as SerialConfig, Controller as Serial, Protocol};
use qcom_geni_model::{GeniModel, ModelConfig as SerialOptions};
use qcom_i2c_pmic::Controller as Bridge;
use qcom_tlmm::{Controller as Pins, Mode, Pin};
use qcom_tlmm_model::TlmmModel;
use regulator::{
    Level,
    demand::{Consumer, Demand as Supply, Manager, Slot, Switch},
};
use sim::{Ctx, DMA_BASE, Device, Sim, SimMmio, Width};

// Nonoverlapping synthetic windows. None of the drivers needs to know
// where the other devices are mapped.
const WINDOW: usize = 1 << 24;
const HZ: u32 = 37_500_000;
const CLK: u32 = 24_000_000;
const SERIAL: SerialConfig = SerialConfig::holi(Protocol::I2c { hz: 400_000 }, 19_200_000);
const CHIP: Chip = Chip::Imx471;
struct Fabric {
    serial: GeniModel,
    domain: DomainModel,
    clocks: Gcc,
    pins: TlmmModel,
    cci: CciModel,
}
impl Fabric {
    fn new() -> Self {
        let mut serial = GeniModel::new(SerialOptions::new(3));
        serial.i2c = bus(pm8008_model::ModelConfig::default());
        let mut cci = CciModel::new(CciOptions::default());
        cci.bus_mut(M0)
            .attach(ADDRESS, SensorModel::new(SensorConfig::new(CHIP)));
        Self {
            serial,
            domain: DomainModel::default(),
            clocks: Gcc::new(Block::Gcc),
            pins: TlmmModel::default(),
            cci,
        }
    }
    fn device(&mut self, address: usize) -> &mut dyn Device {
        match address / WINDOW {
            0 => &mut self.serial,
            1 => &mut self.domain,
            2 => &mut self.clocks,
            3 => &mut self.pins,
            4 => &mut self.cci,
            _ => panic!("unmapped aperture"),
        }
    }
}
impl Device for Fabric {
    fn mmio_read(&mut self, c: &mut Ctx, off: usize, w: Width) -> u64 {
        self.device(off).mmio_read(c, off % WINDOW, w)
    }
    fn mmio_write(&mut self, c: &mut Ctx, off: usize, w: Width, value: u64) {
        self.device(off).mmio_write(c, off % WINDOW, w, value);
    }
    fn tick(&mut self, c: &mut Ctx) -> Option<Instant> {
        [
            self.serial.tick(c),
            self.domain.tick(c),
            self.clocks.tick(c),
            self.pins.tick(c),
            self.cci.tick(c),
        ]
        .into_iter()
        .flatten()
        .min()
    }
    fn irq_asserted(&self) -> bool {
        self.serial.irq_asserted()
            || self.domain.irq_asserted()
            || self.clocks.irq_asserted()
            || self.pins.irq_asserted()
            || self.cci.irq_asserted()
    }
}

type Entry = Step<u16, Pin>;
fn reset() -> Line<Pin> {
    Line {
        pin: Pin::new(5).unwrap(),
        active_low: true,
    }
}
fn scripts() -> ([Entry; 7], [Entry; 6]) {
    let assert = Step::new(Action::Drive(reset(), true)).settle(us(5));
    let gate = Step::new(Action::ClockDomain);
    let supply = |n| Step::new(Action::Supply(n)).settle(us(10));
    let vote = |id, hz| Step::new(Action::Clock(id, Demand::Rate(hz)));
    let off = |id| Step::new(Action::Clock(id, Demand::Off));
    (
        [
            assert,
            supply(0),
            supply(1),
            gate,
            vote(CONTROL, u64::from(HZ)),
            vote(MASTER, u64::from(CLK)).settle(us(50)),
            Step::new(Action::Drive(reset(), false)).settle(us(120)),
        ],
        [
            assert,
            off(MASTER),
            off(CONTROL),
            gate,
            supply(0),
            supply(1),
        ],
    )
}
fn supplies(m: &Manager<Rail, 3>) -> [Switch<Slot<Rail>>; 2] {
    let requests = [
        Supply {
            enabled: true,
            voltage: Some((928_000, 1_000_000)),
            load_ua: Some(32_000),
        },
        Supply {
            enabled: true,
            voltage: Some((2_720_000, 2_800_000)),
            load_ua: Some(6_000),
        },
    ];
    Switch::array(m.consumers([0, 1]).unwrap(), requests).unwrap()
}
fn manager() -> Manager<Rail, 3> {
    Manager::new([Rail::L1, Rail::L4, Rail::L4])
}
fn clocks() -> ClockConfig {
    ClockConfig::new(Block::Gcc, Inputs::default())
}
type M = Window<SimMmio<Fabric>>;
type Plan<'a> = Sequence<'a, u16, Pin>;
struct Stack {
    sim: Sim<Fabric>,
    pmic: Pmic,
    bus: Bridge<Serial<M>, 2>,
    supplies: [Switch<Slot<Rail>>; 2],
    votes: Manager<Rail, 3>,
    gate: Vote,
    domain: Domain<M>,
    source: Clock<M>,
    power: Supplies,
    clients: clock::Manager<u16, 4>,
    pins: Pins<M>,
    saved: qcom_tlmm::Snapshot,
    cci: Cci<M>,
}
impl Stack {
    fn new() -> Self {
        for (id, hz) in [(CONTROL, HZ), (MASTER, CLK)] {
            assert_eq!(Block::Gcc.table_floor(id, hz), Ok(hz));
        }
        let sim = Sim::new(Fabric::new(), DMA_BASE);
        let window = |n: usize| Window::new(sim.mmio(), n * WINDOW);
        let mut serial = Serial::new(window(0), SERIAL).unwrap();
        sim.run(serial.start(&sim)).unwrap();
        let mut bus = Bridge::new(serial, ROUTING).unwrap();
        let mut pmic = Pmic::new(pm8008::Config::linux(0, 1)).unwrap();
        sim.run(pmic.start(&mut bus, &sim)).unwrap();
        let votes = manager();
        let supplies = supplies(&votes);
        let mut domain = Domain::new(window(1), DomainConfig::DIRECT).unwrap();
        sim.run(domain.start(&sim)).unwrap();
        let mut source = Clock::new(window(2), clocks());
        let mut power = Supplies::default();
        sim.run(source.start(&mut power, &sim)).unwrap();
        let mut pins = Pins::new(window(3));
        let saved = pins.save(reset().pin).unwrap();
        pins.configure(reset().pin, Mode::Output(false), Bias::None, 4)
            .unwrap();
        let cci = Cci::new(
            window(4),
            CciConfig::new(HZ, [Timing::linux(HZ, Speed::Fast), None]),
        )
        .unwrap();
        Self {
            sim,
            pmic,
            bus,
            supplies,
            votes,
            gate: Vote::new(),
            domain,
            source,
            power,
            clients: clock::Manager::new(),
            pins,
            saved,
            cci,
        }
    }

    fn request(&mut self, seq: &mut Plan<'_>, enable: bool) -> Result<()> {
        let mut ports = Ports {
            supplies: (
                &mut self.supplies,
                &mut self.votes.bind(&mut self.pmic, &mut self.bus),
            ),
            domain: (&mut self.gate, &mut self.domain),
            clocks: (&mut self.clients.port(&mut self.source, 3), &mut self.power),
            pins: (&mut Local(&mut Checked(&mut self.pins)), &mut ()),
        };
        if enable {
            self.sim.run(ports.start(seq, &self.sim))
        } else {
            self.sim.run(ports.stop(seq, &self.sim))
        }
    }

    fn sensor(&mut self) {
        assert!(self.domain.status().unwrap().powered);
        assert_eq!(self.source.rate(CONTROL), Ok(HZ));
        assert_eq!(self.source.rate(MASTER), Ok(CLK));
        assert!(!reset().read(&self.pins).unwrap());
        assert!(self.pmic.settings(Rail::L1).unwrap().enabled);
        assert!(self.pmic.settings(Rail::L4).unwrap().enabled);
        let s = &self.sim;
        s.run(self.cci.start(s)).unwrap();
        let mut port = self.cci.port(M0);
        let mut sensor = Sensor::new(ADDRESS, CHIP).unwrap();
        s.run(sensor.start(&mut port, s)).unwrap();
        let values = table(CHIP);
        s.run(sensor.configure(&mut port, s, setup(CHIP, &values)))
            .unwrap();
        s.run(sensor.stream_on(&mut port, s)).unwrap();
        s.with_device(|m, _| {
            let frame = m
                .cci
                .bus_mut(M0)
                .target_mut::<SensorModel>(ADDRESS)
                .unwrap()
                .frame()
                .unwrap();
            assert_eq!((frame.width, frame.height, frame.coarse), (1600, 1200, 990));
        });
        s.run(sensor.stop(&mut port, s)).unwrap();
        s.run(self.cci.stop(s)).unwrap();
    }

    fn finish(mut self) {
        let s = &self.sim;
        assert_eq!(self.pmic.inputs().unwrap(), [0; 5]);
        assert!(!s.with_device(|m, _| chip_enabled(&mut m.serial.i2c)));
        assert!(!self.gate.held());
        assert!(!self.domain.status().unwrap().powered);
        assert!(reset().read(&self.pins).unwrap());
        assert_eq!(self.source.requested(MASTER), Ok(Demand::Off));
        assert_eq!(self.source.requested(CONTROL), Ok(Demand::Off));
        self.pins.restore(self.saved).unwrap();
        s.run(self.source.stop(&mut self.power, s)).unwrap();
        s.run(self.domain.stop(s)).unwrap();
        self.pmic.stop(s).unwrap();
        s.run(self.bus.bus_mut().stop(s)).unwrap();
        assert!(!s.irq_asserted());
        let records = s.records();
        assert_eq!(
            probe::audit::fences(&records, qcom_geni::regs::GENI).count(),
            0
        );
        assert_eq!(
            probe::audit::sync(&records, qcom_geni::regs::GENI).count(),
            0
        );
    }
}

#[test]
fn regulator_bank_and_independent_domain_vote_span_two_probe_cycles() {
    let mut stack = Stack::new();
    let (up, down) = scripts();
    let mut seq = Sequence::new(&up, &down).unwrap();
    let [mut aux] = stack.votes.consumers([2]).unwrap();
    let mut domain = Vote::new();
    let held = Supply {
        enabled: true,
        voltage: Some((2_640_000, 2_880_000)),
        load_ua: Some(5_000),
    };
    stack
        .sim
        .run(aux.demand(
            &mut stack.votes.bind(&mut stack.pmic, &mut stack.bus),
            &stack.sim,
            held,
        ))
        .unwrap();
    stack
        .sim
        .run(domain.level(&mut stack.domain, &stack.sim, 1))
        .unwrap();
    for _ in 0..2 {
        stack.request(&mut seq, true).unwrap();
        assert_eq!(seq.state(), State::On);
        assert_eq!(stack.domain.users(), 2);
        let setting = stack.pmic.settings(Rail::L4).unwrap();
        assert_eq!(
            (setting.uv, setting.primary),
            (2_720_000, Drive::Normal.code())
        );
        stack.sensor();
        stack.request(&mut seq, false).unwrap();
        assert_eq!(seq.state(), State::Off);
        assert_eq!(stack.domain.users(), 1);
        assert!(stack.domain.status().unwrap().powered);
        let setting = stack.pmic.settings(Rail::L4).unwrap();
        assert!(setting.enabled);
        assert_eq!(
            (setting.uv, setting.primary),
            (2_640_000, Drive::Idle.code())
        );
        assert!(reset().read(&stack.pins).unwrap());
    }
    stack
        .sim
        .run(domain.level(&mut stack.domain, &stack.sim, 0))
        .unwrap();
    stack
        .sim
        .run(aux.demand(
            &mut stack.votes.bind(&mut stack.pmic, &mut stack.bus),
            &stack.sim,
            Supply::OFF,
        ))
        .unwrap();
    stack.finish();
}

#[test]
fn clock_fault_restores_provider_then_unwinds_partial_start() {
    let mut stack = Stack::new();
    let (up, down) = scripts();
    let mut seq = Sequence::new(&up, &down).unwrap();
    stack
        .sim
        .with_device(|m, _| m.clocks.stall = Some(Stall::Update));
    assert!(matches!(
        stack.request(&mut seq, true),
        Err(Error::Device(Fault::Power { step: 4, .. }))
    ));
    assert_eq!(stack.clients.pending(), Some(CONTROL));
    assert_eq!(seq.reached(), 5);
    assert!(stack.gate.held());
    assert!(reset().read(&stack.pins).unwrap());
    stack.sim.with_device(|m, _| m.clocks.stall = None);
    stack
        .sim
        .run(stack.source.restore(&mut stack.power, &stack.sim))
        .unwrap();
    stack
        .sim
        .run(
            stack
                .clients
                .recover(&mut stack.source, &mut stack.power, &stack.sim),
        )
        .unwrap();
    stack.request(&mut seq, false).unwrap();
    assert_eq!(stack.domain.users(), 0);
    assert_eq!(stack.pmic.inputs().unwrap(), [0; 5]);
    stack.request(&mut seq, true).unwrap();
    stack.sensor();
    stack.request(&mut seq, false).unwrap();
    stack.finish();
}

#[test]
fn pmic_nak_needs_both_layers_of_rollback_before_retry() {
    let mut stack = Stack::new();
    let (up, down) = scripts();
    let mut seq = Sequence::new(&up, &down).unwrap();
    stack.sim.with_device(|m, _| {
        pm8008_model::output(&mut m.serial.i2c, Rail::L4).inject(pm8008_model::Fault::NakHigh);
    });
    assert!(matches!(
        stack.request(&mut seq, true),
        Err(Error::Device(Fault::Power { step: 2, .. }))
    ));
    assert_eq!(stack.votes.pending(), Some(Rail::L4));
    assert_eq!(seq.reached(), 3);
    assert!(!stack.gate.held());
    stack
        .sim
        .run(stack.pmic.restore(&mut stack.bus, &stack.sim))
        .unwrap();
    stack
        .sim
        .run(
            stack
                .votes
                .bind(&mut stack.pmic, &mut stack.bus)
                .recover(&stack.sim),
        )
        .unwrap();
    stack.request(&mut seq, true).unwrap();
    stack.sensor();
    stack.request(&mut seq, false).unwrap();
    stack.finish();
}

#[test]
fn complete_stack_futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{PresetMmio, ZeroMmio, assert_send},
    };
    use qcom_geni::regs::{GENI_FW_REVISION_RO, SE_HW_PARAM_0, SE_HW_PARAM_1};
    let serial = Serial::new(
        PresetMmio(&[
            (GENI_FW_REVISION_RO.offset, 0x300),
            (SE_HW_PARAM_0.offset, 0x2010_0000),
            (SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        SERIAL,
    )
    .unwrap();
    let mut bus = Bridge::new(serial, ROUTING).unwrap();
    let mut pmic = Pmic::new(pm8008::Config::linux(0, 1)).unwrap();
    let mut rails = manager();
    let mut clients = clock::Manager::<u16, 4>::new();
    let mut source = Clock::new(ZeroMmio, clocks());
    let mut ports = Ports {
        supplies: (&mut supplies(&rails), &mut rails.bind(&mut pmic, &mut bus)),
        domain: (
            &mut Vote::new(),
            &mut Domain::new(ZeroMmio, DomainConfig::DIRECT).unwrap(),
        ),
        clocks: (&mut clients.port(&mut source, 3), &mut Supplies::default()),
        pins: (&mut Local(&mut Checked(&mut Pins::new(ZeroMmio))), &mut ()),
    };
    let (up, down) = scripts();
    let mut seq = Sequence::new(&up, &down).unwrap();
    {
        let f = ports.start(&mut seq, &NopHal);
        assert_send(&f);
        println!("power up {}", size_of_val(&f));
        assert!(size_of_val(&f) < 4096);
    }
    let f = ports.stop(&mut seq, &NopHal);
    assert_send(&f);
    println!("power down {}", size_of_val(&f));
    assert!(size_of_val(&f) < 4096);
}
