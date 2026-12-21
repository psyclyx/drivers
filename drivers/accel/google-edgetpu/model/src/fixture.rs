//! Non-executable firmware and remap buffers for synthetic test buses.
use crate::{Model, space};
use gcip::image::{Generation, Image, Target};
use gcip_runtime::{Access, Grant, Window};
use google_edgetpu::{
    Buffers, Config, Hardware, Memory, Queues, Registers, Rings,
    wire::{PeerProfile, Queue},
};
use hw::{DmaBuffer, Mmio, Window as View};
use sim::{Device, Sim, SimDma};

/// Allocate independently translated register views on a test bus.
pub fn registers<M: Mmio + Clone>(m: M, peers: u8) -> Registers<View<M>> {
    let at = |offset| View::new(m.clone(), offset);
    Registers {
        processor: at(space::PROCESSOR),
        shareability: at(space::SYSREG),
        routes: [at(space::LEFT), at(space::RIGHT)],
        control: at(space::CONTROL),
        user: at(space::USER),
        peers: core::array::from_fn(|i| {
            (peers & (1 << i) != 0).then(|| at(space::EXTERNAL + i * space::STRIDE))
        }),
    }
}
/// Opaque bytes, sufficient for layout checking. No firmware is executed.
pub struct File {
    /// Mutable bytes for negative tests.
    pub bytes: Vec<u8>,
}
impl File {
    fn new<D: DmaBuffer>(memory: &Memory<D>, count: u8) -> Self {
        let generation = Generation::Legacy1;
        let mut bytes = vec![0; 4096 + 128];
        let base = generation.magic();
        bytes[base..base + 4].copy_from_slice(&(Target::Tpu as u32).to_le_bytes());
        bytes[base + 4] = 1;
        bytes[base + 12] = 128;
        bytes[4096..].fill(0x59);
        let mut file = Self { bytes };
        let code = memory.code.physical().start();
        file.set(0, code as u32);
        file.set(4, code as u32);
        file.set(8, 4096);
        file.set(12, 5);
        file.set(16, 2);
        file.set(28, 3);
        file.set(192, (code >> 32) as u32);
        file.set(196, memory.shared.device() as u32);
        file.set(200, 0x0001_0100 | u32::from(count));
        file.set(224, memory.shared.physical() as u32);
        file.set(228, memory.shared.bytes());
        file
    }
    /// Set a configuration word at a byte offset.
    pub fn set(&mut self, off: usize, value: u32) {
        let pos = Generation::Legacy1.config() + off;
        self.bytes[pos..pos + 4].copy_from_slice(&value.to_le_bytes());
    }
    /// Parse the generated container.
    pub fn parse(&self) -> gcip::Result<Image<'_>> {
        Image::parse(&self.bytes, Target::Tpu)
    }
}
/// Select telemetry, hardware trace and external contexts.
#[derive(Debug, Clone, Copy)]
pub struct Options {
    /// One or two instances, each containing a log and a trace.
    pub telemetry: u8,
    /// Allocate a separate hardware trace page.
    pub hardware: bool,
    /// External context mask.
    pub peers: u8,
}
impl Default for Options {
    fn default() -> Self {
        Self {
            telemetry: 2,
            hardware: true,
            peers: 7,
        }
    }
}
/// Set up a standalone simulation.
pub fn buffers<const J: usize>(
    s: &Sim<Model>,
    cfg: &Config,
    options: Options,
) -> (Buffers<SimDma<Model>>, File) {
    attach::<J, _>(s, |m| m, cfg, options)
}
/// Set up one processor on a shared simulation bus.
pub fn attach<const J: usize, D: Device>(
    s: &Sim<D>,
    device: fn(&mut D) -> &mut Model,
    cfg: &Config,
    options: Options,
) -> (Buffers<SimDma<D>>, File) {
    let page = |bytes: usize| s.alloc(bytes.next_multiple_of(4096), 4096);
    let code = page(4096);
    let pa = code.bus_addr().0 + (1 << 32);
    let code = Window::new(code, pa).unwrap();
    let telemetry = core::array::from_fn(|i| {
        (i < usize::from(options.telemetry)).then(|| Rings {
            log: page(4096),
            trace: page(4096),
        })
    });
    let control = page(cfg.control.layout(1).unwrap().bytes());
    let user = page(cfg.user.layout(J).unwrap().bytes());
    let peers = core::array::from_fn(|i| {
        (options.peers & (1 << i) != 0).then(|| Queues {
            command: page(4096),
            response: page(4096),
            profile: PeerProfile {
                command: Queue {
                    bytes: 3072,
                    stride: 48,
                },
                response: Queue {
                    bytes: 1536,
                    stride: 24,
                },
                priority: 2,
                automatic: true,
            },
        })
    });
    let end = peers.iter().flatten().last().map_or(&user, |p| &p.response);
    let bytes = end.bus_addr().0 + end.len() as u64 - code.device().end();
    let shared = Grant::new(
        code.device().end(),
        code.physical().end(),
        u32::try_from(bytes).unwrap(),
        Access::ReadWrite,
    )
    .unwrap();
    let memory = Memory {
        code,
        shared,
        secure: None,
    };
    let hardware = options.hardware.then(|| {
        let ring = page(4096);
        let start = ring.bus_addr().0;
        let grant = Grant::new(start, start + (2 << 32), 4096, Access::ReadWrite).unwrap();
        Hardware { grant, ring }
    });
    s.with_device(|machine, _| {
        let m = device(machine);
        m.image(pa);
        m.control.map(&control);
        m.user.map(&user);
        for pair in telemetry.iter().flatten() {
            m.control.map(&pair.log);
            m.control.map(&pair.trace);
        }
        if let Some(hw) = &hardware {
            m.control.map(&hw.ring);
        }
        for (port, supplied) in m.peers.iter_mut().zip(&peers) {
            if let Some(q) = supplied {
                port.map(&q.command);
                port.map(&q.response);
            }
        }
    });
    let file = File::new(&memory, options.telemetry);
    (
        Buffers {
            memory,
            control,
            user,
            telemetry,
            hardware,
            peers,
        },
        file,
    )
}
