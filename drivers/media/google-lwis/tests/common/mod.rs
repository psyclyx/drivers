//! Camera DMA and interrupt fixtures.
#![allow(dead_code)]
pub(crate) mod memory;
pub(crate) mod processing;
use google_lwis::{
    Bank, Buffer, Config, Controller, Direction, Entry, Response, Result, Timeouts,
    zuma::capture::{Capture, Channel, Layout, Port, Stream, Surface},
};
use google_lwis_model::capture::{Core, ModelConfig, block, format, launch, pointer};
use hw::{Bound, BusAddr, Mmio, time::us};
use sim::{Sim, SimDma, SimMmio};

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        normal: us(5),
        short: us(2),
        max_wait: us(150),
    }
}
pub(crate) const FINISH: Bound = Bound::new(us(100), us(5));
pub(crate) const FIRST: Port = Port::image(0).unwrap();
pub(crate) const LAST: Port = Port::reader(1).unwrap();
pub(crate) const IMAGE: Surface = Surface {
    offset: 64,
    pitch: 32,
    rows: 4,
};
pub(crate) const BANKS: usize = 18;
pub(crate) type Model<'a, const P: usize> = Capture<'a, SimMmio<Core>, SimDma<Core>, P>;
pub(crate) fn world() -> Sim<Core> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Core> {
    Sim::new(Core::new(cfg), BusAddr(0x1_4000_0000))
}
pub(crate) struct Storage {
    pub(crate) banks: [Bank<'static>; BANKS],
    pub(crate) enabled: [u64; BANKS],
}
impl Storage {
    pub(crate) fn new() -> Self {
        Self {
            banks: [Bank::EMPTY; BANKS],
            enabled: [0; BANKS],
        }
    }
    pub(crate) fn attach<'a, M: Mmio, const P: usize>(
        &'a mut self,
        s: &Sim<Core>,
        m: M,
        ports: [Port; P],
    ) -> Result<Capture<'a, M, SimDma<Core>, P>> {
        self.attach_surfaces(s, m, ports, [IMAGE; P])
    }
    pub(crate) fn attach_surfaces<'a, M: Mmio, const P: usize>(
        &'a mut self,
        s: &Sim<Core>,
        m: M,
        ports: [Port; P],
        surfaces: [Surface; P],
    ) -> Result<Capture<'a, M, SimDma<Core>, P>> {
        self.attach_channels(
            m,
            ports,
            core::array::from_fn(|i| channel_for(s, ports[i], surfaces[i])),
        )
    }
    pub(crate) fn images<'a, M: Mmio, const P: usize>(
        &'a mut self,
        s: &Sim<Core>,
        m: M,
        ports: [Port; P],
        surfaces: [Surface; P],
    ) -> Result<Capture<'a, M, SimDma<Core>, P>> {
        let (io, tree) = self.image_io(m, ports)?;
        let channels = core::array::from_fn(|i| image(s, tree, ports[i], surfaces[i]));
        Capture::new(io, tree, channels)
    }

    pub(crate) fn stream<M: Mmio>(
        &mut self,
        s: &Sim<Core>,
        m: M,
    ) -> Result<Stream<'_, M, SimDma<Core>>> {
        let (io, tree) = self.image_io(m, [FIRST])?;
        let pair = [
            IMAGE,
            Surface {
                offset: 32,
                ..IMAGE
            },
        ]
        .map(|surface| image(s, tree, FIRST, surface));
        Stream::new(io, tree, pair)
    }

    pub(crate) fn image_io<M: Mmio, const P: usize>(
        &mut self,
        m: M,
        ports: [Port; P],
    ) -> Result<(Controller<'_, M, 1>, Layout)> {
        let tree = Layout::new(0, 0, &ports)?;
        let banks = tree.banks(&mut self.banks)?;
        let io = Controller::new(
            [block(m)],
            &mut self.enabled,
            Config {
                event_budget: 2 * google_lwis::zuma::capture::Raw10::ENTRIES * P,
                ..Config::new(17, banks)
            },
        )?;
        Ok((io, tree))
    }

    pub(crate) fn attach_channels<M: Mmio, D: hw::DmaBuffer, const P: usize>(
        &mut self,
        m: M,
        ports: [Port; P],
        channels: [Channel<D>; P],
    ) -> Result<Capture<'_, M, D, P>> {
        let tree = Layout::new(0, 0, &ports)?;
        let banks = tree.banks(&mut self.banks)?;
        let io = Controller::new(
            [block(m)],
            &mut self.enabled,
            Config {
                timeouts: fast(),
                ..Config::new(17, banks)
            },
        )?;
        Capture::new(io, tree, channels)
    }
}
pub(crate) fn image(
    s: &Sim<Core>,
    tree: Layout,
    port: Port,
    surface: Surface,
) -> Channel<SimDma<Core>> {
    let dma = s.alloc(surface.offset + surface.bytes().unwrap(), 64);
    s.with_device(|d, _| d.map(&dma));
    let buffer = Buffer::new(dma, Direction::FromDevice).unwrap();
    Channel::new(port, tree.image_pointer(port).unwrap(), buffer, surface).unwrap()
}

pub(crate) fn channel(s: &Sim<Core>, port: Port) -> Channel<SimDma<Core>> {
    channel_for(s, port, IMAGE)
}
fn channel_for(s: &Sim<Core>, port: Port, surface: Surface) -> Channel<SimDma<Core>> {
    let dma = s.alloc(256.max(surface.offset + surface.bytes().unwrap()), 64);
    s.with_device(|d, _| d.map(&dma));
    let dir = if port.reads() {
        Direction::ToDevice
    } else {
        Direction::FromDevice
    };
    Channel::new(port, pointer(port), Buffer::new(dma, dir).unwrap(), surface).unwrap()
}
pub(crate) fn bring_up<'a, const P: usize>(
    s: &Sim<Core>,
    storage: &'a mut Storage,
    ports: [Port; P],
) -> Model<'a, P> {
    let mut owner = storage.attach(s, s.mmio(), ports).unwrap();
    owner.start(s).unwrap();
    for p in ports {
        s.run(owner.configure(s, &format(p, 24, 32, 4), &mut Response::empty()))
            .unwrap();
        if !p.reads() {
            s.with_device(|d, _| {
                d.queue(p, [[p.index() + 1; 24]; 4].iter().map(<[u8; 24]>::as_slice));
            });
        }
    }
    owner
}
pub(crate) fn launch_first() -> [Entry<'static>; 3] {
    [Entry::Ignore, Entry::Ignore, launch(FIRST.bit())]
}
