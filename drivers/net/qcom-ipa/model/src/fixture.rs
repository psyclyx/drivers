//! Synthetic two-environment assignment used by integration tests and
//! the standalone example. Slots, endpoints and addresses are arbitrary.
use crate::{GSI, MEMORY, Model, RESERVED, SRAM};
use hw::{Bound, Mmio, Window, time::us};
use ipa::{Ip, Table};
use qcom_gsi::{self as gsi, ChannelKind, EventRing, Queues, RingBuffers, Slot};
use qcom_ipa::{
    Area, Buffer, Bus, Commands, Config, Controller, Data, Direction, Endpoint, Fabric, Layout,
    Limit, Partition as P, Pipe, Resources, Tx, command::Buffers,
};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub mod v5;
/// Immediate command producer.
pub const CMD: u8 = 1;
/// Exception consumer.
pub const LAN: u8 = 9;
/// Host uplink producer.
pub const UP: u8 = 3;
/// Host downlink consumer.
pub const DOWN: u8 = 10;
/// Coalescing consumer.
pub const COAL: u8 = 11;
/// Remote producer.
pub const REMOTE_TX: u8 = 6;
/// Remote consumer.
pub const REMOTE_RX: u8 = 12;
/// Peer execution environment.
pub const EE: u8 = 2;
/// Non-overlapping firmware areas in this model.
pub const PARTITIONS: [P; 23] = [
    P::new(Area::Control, 0x0, 128, 0),
    P::new(Area::Info, 0x80, 64, 0),
    P::new(Area::Plain(Table::Filter(Ip::V4)), 0x100, 64, 2),
    P::new(Area::Hashed(Table::Filter(Ip::V4)), 0x150, 64, 2),
    P::new(Area::Plain(Table::Route(Ip::V4)), 0x1a0, 64, 2),
    P::new(Area::Hashed(Table::Route(Ip::V4)), 0x1f0, 64, 2),
    P::new(Area::Plain(Table::Filter(Ip::V6)), 0x240, 64, 2),
    P::new(Area::Hashed(Table::Filter(Ip::V6)), 0x290, 64, 2),
    P::new(Area::Plain(Table::Route(Ip::V6)), 0x2e0, 64, 2),
    P::new(Area::Hashed(Table::Route(Ip::V6)), 0x330, 64, 2),
    P::new(Area::ModemHeader, 0x400, 64, 2),
    P::new(Area::ApHeader, 0x440, 64, 0),
    P::new(Area::ModemContexts, 0x500, 64, 2),
    P::new(Area::ApContexts, 0x540, 64, 0),
    P::new(Area::Modem, 0x600, 128, 2),
    P::new(Area::Nat, 0x700, 256, 2),
    P::new(Area::Pdn, 0x808, 32, 2),
    P::new(Area::ModemQuota, 0x900, 48, 2),
    P::new(Area::ApQuota, 0x930, 96, 0),
    P::new(Area::Tether, 0xa00, 256, 2),
    P::new(Area::Drops, 0xc00, 64, 2),
    P::new(Area::Counters, 0xd00, 512, 2),
    P::new(Area::End, 0x1100, 0, 1),
];
/// AP and peer configuration.
pub fn pipes() -> [Pipe; 7] {
    [
        Pipe::ap(CMD, 4, Endpoint::new(0, Direction::Transmit(Tx::dma(LAN)))),
        Pipe::ap(LAN, 6, Endpoint::lan(0, None)),
        Pipe::ap(UP, 5, Endpoint::uplink(0, true, Some(REMOTE_RX))).filtered(),
        Pipe::ap(DOWN, 7, Endpoint::downlink(0, true, None)),
        Pipe::ap(COAL, 8, Endpoint::downlink(0, true, None)),
        Pipe::remote(REMOTE_TX, 3, EE, true).filtered(),
        Pipe::remote(REMOTE_RX, 1, EE, false),
    ]
}
/// Small timing bounds and two QSB masters.
pub fn config(pipes: &[Pipe]) -> Config<'_> {
    let layout = Layout {
        partitions: &PARTITIONS,
        mapped: (RESERVED + MEMORY) as u32,
        modem_routes: 3,
    };
    let mut c = Config::new(
        layout,
        pipes,
        CMD,
        LAN,
        Fabric::xo(
            Bus {
                writes: 8,
                reads: 9,
                beats: 100,
            },
            Resources {
                source: [[Limit::fixed(2); 3]; 5],
                destination: [[Limit::fixed(3); 3]; 2],
            },
        ),
    );
    c.fabric.masters[1] = Bus {
        writes: 3,
        reads: 2,
        beats: 18,
    };
    let t = Bound::new(us(100), us(10));
    c.timeouts.handoff = t;
    c.timeouts.command = t;
    c.timeouts.transfer = t;
    c.timeouts.pipeline = t;
    c.timeouts.aggregate = t;
    c.timeouts.modem = t;
    c
}
/// Simulated AP mailbox, SRAM and DMA engine.
pub type System = Sim<Model>;
/// Simulation DMA allocation.
pub type Dma = SimDma<Model>;
/// Full mapping.
pub type Map = SimMmio<Model>;
/// AP register owner.
pub type Core<'a> = Controller<'a, Map, Window<Map>>;
/// DMA register owner.
pub type Engine = gsi::Controller<Window<Map>>;
/// Synthetic system with firmware boot queued.
pub fn system(pipes: &[Pipe]) -> System {
    let mut model = Model::new(pipes);
    model.boot(qcom_ipa::uc::VERSION);
    Sim::new(model, DMA_BASE)
}
/// AP configure and firmware acquisition.
pub fn boot<'a>(s: &System, pipes: &'a [Pipe]) -> (Core<'a>, Engine) {
    boot_with(s, config(pipes))
}
/// Apply caller-selected fabric, producer hold and firmware settings.
pub fn boot_with<'a>(s: &System, cfg: Config<'a>) -> (Core<'a>, Engine) {
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), cfg).unwrap();
    let mut g = gsi::Controller::new(Window::new(s.mmio(), GSI), gsi::Config::LINUX);
    c.configure(s).unwrap();
    s.run(g.handoff(s)).unwrap();
    s.run(c.wait_uc(s)).unwrap();
    c.handoff(s, &g).unwrap();
    (c, g)
}
/// Allocate a power-of-two transfer ring for one assignment.
pub fn ring<'a>(s: &System, pipe: Pipe, slots: &'a mut [Slot]) -> RingBuffers<'a, Dma> {
    let n = slots.len() * 16;
    let kind = if pipe.id == CMD {
        ChannelKind::Command
    } else if pipe.id == COAL {
        ChannelKind::Coalescing
    } else if pipe.transmit() {
        ChannelKind::Transmit
    } else {
        ChannelKind::Receive
    };
    RingBuffers {
        channel: gsi::Channel::new(pipe.channel, kind, (slots.len() / 2) as u8),
        ring: s.alloc(n, n as u64),
        slots,
    }
}
/// Allocate an event queue and attach its channels to the GSI subwindow.
pub fn group<'a, M: Mmio, const N: usize>(
    s: &System,
    map: M,
    id: u8,
    channels: [RingBuffers<'a, Dma>; N],
) -> Queues<'a, Window<M>, Dma, N> {
    Queues::new(
        Window::new(map, GSI),
        EventRing::new(id),
        gsi::Buffers {
            events: s.alloc(256, 256),
            update: None,
            channels,
        },
    )
    .unwrap()
}
/// Allocate command memory, including the permanent empty rule.
pub fn buffers(s: &System) -> Buffers<Dma> {
    Buffers {
        payloads: s.alloc(320, 64),
        empty: s.alloc(128, 128),
        data: s.alloc(1024, 64),
    }
}
/// Start the command queue and initialize local IPA tables.
pub fn initialize<'a>(
    s: &System,
    c: &mut Controller<'_, impl Mmio, impl Mmio>,
    g: &mut gsi::Controller<impl Mmio>,
    slots: &'a mut [Slot],
) -> Commands<'a, Window<Map>, Dma> {
    let mut q = group(
        s,
        s.mmio(),
        2,
        [ring(s, c.config().pipe(CMD).unwrap(), slots)],
    );
    s.run(g.setup(s, &mut q)).unwrap();
    s.run(g.start(s, &mut q)).unwrap();
    let mut cmds = Commands::new(q, buffers(s)).unwrap();
    s.run(c.initialize(s, &mut cmds)).unwrap();
    cmds
}
/// One LAN receive queue with a single pre-posted buffer and a live route.
pub fn start<'a, 'b>(
    s: &System,
    c: &mut Controller<'_, impl Mmio, impl Mmio>,
    g: &mut gsi::Controller<impl Mmio>,
    slots: &'a mut [Slot],
    pool: &'b mut [Buffer<Dma>],
) -> Data<'a, 'b, Window<Map>, Dma> {
    let pipe = c.config().pipe(LAN).unwrap();
    let mut q = group(s, s.mmio(), 3, [ring(s, pipe, slots)]);
    s.run(g.setup(s, &mut q)).unwrap();
    s.run(g.start(s, &mut q)).unwrap();
    let mut lan = Data::new(q, [pipe], pool).unwrap();
    lan.post(s, 0, 0).unwrap();
    c.start(s, lan.queue()).unwrap();
    lan
}

macro_rules! windows {
    ($core:path, $dma:path) => {
        &{
            let parts = [
                (0, $core),
                (SRAM + RESERVED, qcom_ipa::regs::uc::UC),
                (crate::MAILBOX, qcom_ipa::monitor::MAILBOX),
                (GSI, $dma),
            ];
            let mut dst = [$core[0];
                $core.len()
                    + qcom_ipa::regs::uc::UC.len()
                    + qcom_ipa::monitor::MAILBOX.len()
                    + $dma.len()];
            let mut window = 0;
            let mut n = 0;
            while window < parts.len() {
                let (base, map) = parts[window];
                let mut i = 0;
                while i < map.len() {
                    dst[n] = map[i];
                    dst[n].offset += base;
                    n += 1;
                    i += 1;
                }
                window += 1;
            }
            dst
        }
    };
}
/// All four synthetic MMIO windows, for the trace ordering oracles.
pub const MAP: hw::RegMap = windows!(qcom_ipa::regs::IPA, qcom_gsi::regs::GSI);
/// The same windows with the 5.5 registers.
pub const MAP5: hw::RegMap = windows!(qcom_ipa::regs::v5::IPA5, qcom_gsi::regs::v5::GSI5);

/// Event-ring doorbells in `group` return credits to a 256-byte event
/// ring below 4 GiB. They never publish packet memory or another queue.
/// Apply this range to `probe::audit::sync().publishing` when packet
/// pages span several completions. Other doorbells may publish anything.
pub fn publication(offset: usize, value: u64) -> Option<(u64, u64)> {
    let first = GSI + gsi::regs::EV_CH_DOORBELL_0.offset;
    let delta = offset.checked_sub(first)?;
    if delta >= 32 * 8 || !delta.is_multiple_of(8) || value > u64::from(u32::MAX) {
        return None;
    }
    let base = value & !255;
    Some((base, base + 256))
}

/// Assign independent command and response endpoints on the WAN channels.
/// The low-latency TX pipe sends directly to the simulated peer.
pub fn low_latency() -> [Pipe; 7] {
    let mut entries = pipes();
    entries[2] = Pipe::ap(UP, 5, qcom_ipa::data::control::producer(0, REMOTE_RX));
    entries[3] = Pipe::ap(DOWN, 7, qcom_ipa::data::control::consumer(0));
    entries
}
