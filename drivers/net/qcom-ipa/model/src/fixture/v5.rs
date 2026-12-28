//! The SM8850 assignment on the 5.5 model.
use super::{Core, Dma, Engine, Map, System};
use crate::{GSI, Model, ModelConfig, RESERVED, SRAM};
use hw::{Bound, Mmio, Window, time::us};
use qcom_gsi::{self as gsi, Channel, ChannelKind, EventRing, Queues, RingBuffers, Slot};
use qcom_ipa::{
    Area, Buffer, Commands, Config, Controller, Data, Fabric, Layout, Pipe, Resources, Version,
    command::Buffers,
    endpoint::{Aggregation, Framing},
    sm8850::{self as soc, COMMAND, LAN, MODEM_ROUTES, PARTITIONS, Row, WAN_COALESCED},
    v5::MASTERS,
};
use sim::{DMA_BASE, Sim};
/// Local memory after the reservation. The phone reports its own size.
pub const MEMORY: u16 = 0x5000;
/// Bytes of one aggregating receive buffer.
pub const BUFFER: usize = 8192;
/// Every endpoint of a data call. Both ordinary downlinks aggregate 6 KiB in
/// 500 microseconds.
pub fn pipes() -> [Pipe; 18] {
    let generic = Aggregation::receive(BUFFER as u16, Some(2048), 500).unwrap();
    let coalesced = Aggregation {
        format: Framing::Coalescing,
        ..Aggregation::receive(BUFFER as u16, None, 500).unwrap()
    };
    soc::pipes([Some(generic), Some(coalesced), Some(generic)])
}
/// Phone layout with short timeouts.
pub fn config(pipes: &[Pipe]) -> Config<'_> {
    let layout = Layout {
        partitions: &PARTITIONS,
        mapped: (RESERVED + usize::from(MEMORY)) as u32,
        modem_routes: MODEM_ROUTES,
    };
    let mut fabric = Fabric::xo(MASTERS[0], Resources::default());
    fabric.masters = MASTERS;
    let mut c = Config::new(layout, pipes, COMMAND.id, LAN.id, fabric);
    let t = Bound::new(us(100), us(10));
    c.timeouts.handoff = t;
    c.timeouts.command = t;
    c.timeouts.transfer = t;
    c.timeouts.pipeline = t;
    c.timeouts.aggregate = t;
    c.timeouts.modem = t;
    c
}
/// Synthetic system with firmware boot queued.
pub fn system(pipes: &[Pipe]) -> System {
    let mut model = Model::versioned(pipes, ModelConfig::v5(), Version::V5_5);
    let control = PARTITIONS
        .iter()
        .find(|p| p.area == Area::Control)
        .expect("control area");
    let at = RESERVED + usize::from(control.offset);
    model.firmware.control = at;
    model.sram[at..at + usize::from(control.size)].fill(0);
    model.boot(qcom_ipa::uc::VERSION);
    Sim::new(model, DMA_BASE)
}
/// AP configure and firmware acquisition.
pub fn boot<'a>(s: &System, pipes: &'a [Pipe]) -> (Core<'a>, Engine) {
    let sram = Window::new(s.mmio(), SRAM);
    let mut c = Controller::versioned(s.mmio(), sram, config(pipes), Version::V5_5).unwrap();
    let window = Window::new(s.mmio(), GSI);
    let mut g = gsi::Controller::versioned(window, gsi::Config::LINUX, gsi::Version::V5);
    c.configure(s).unwrap();
    s.run(g.handoff(s)).unwrap();
    s.run(c.wait_uc(s)).unwrap();
    c.handoff(s, &g).unwrap();
    (c, g)
}
/// Transfer kind of an assigned endpoint.
pub fn kind(row: Row) -> ChannelKind {
    if row == COMMAND {
        ChannelKind::Command
    } else if row == WAN_COALESCED {
        ChannelKind::Coalescing
    } else if row.id < 16 {
        ChannelKind::Transmit
    } else {
        ChannelKind::Receive
    }
}
/// Allocate a power-of-two transfer ring for one assignment.
pub fn ring<'a>(s: &System, row: Row, slots: &'a mut [Slot]) -> RingBuffers<'a, Dma> {
    let n = slots.len() * 16;
    // A small ring cannot hold the longest transfer of the endpoint.
    let channel = Channel {
        tlvs: row.tlvs.min((slots.len() / 2) as u8),
        ..row.channel(kind(row))
    };
    RingBuffers {
        channel,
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
    Queues::versioned(
        Window::new(map, GSI),
        EventRing::new(id),
        gsi::Buffers {
            events: s.alloc(256, 256),
            update: None,
            channels,
        },
        gsi::Version::V5,
    )
    .unwrap()
}
/// Allocate command memory for the larger header area of this layout.
pub fn buffers(s: &System) -> Buffers<Dma> {
    Buffers {
        data: s.alloc(4096, 64),
        ..super::buffers(s)
    }
}
/// Start the command queue and initialize local IPA tables.
pub fn initialize<'a>(
    s: &System,
    c: &mut Controller<'_, impl Mmio, impl Mmio>,
    g: &mut gsi::Controller<impl Mmio>,
    slots: &'a mut [Slot],
) -> Commands<'a, Window<Map>, Dma> {
    let mut q = group(s, s.mmio(), 2, [ring(s, COMMAND, slots)]);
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
    let pipe = c.config().pipe(LAN.id).unwrap();
    let mut q = group(s, s.mmio(), 3, [ring(s, LAN, slots)]);
    s.run(g.setup(s, &mut q)).unwrap();
    s.run(g.start(s, &mut q)).unwrap();
    let mut lan = Data::new(q, [pipe], pool).unwrap();
    lan.post(s, 0, 0).unwrap();
    c.start(s, lan.queue()).unwrap();
    lan
}
