//! Synthetic image files and DMA storage for tests and WASI.
use crate::{Model, space};
use gcip::image::{Generation, Target};
use gcip_runtime::Window;
use google_gxp::{
    Arenas, Buffers, Config, Images, Memory, Registers,
    wire::{BOOT_OFFSET, DATA_OFFSET, REMAP, SHARED},
};
use hw::{BusAddr, DmaBuffer, Mmio, Window as View};
use sim::{Sim, SimDma};

/// Partition an arbitrary MMIO implementation into the model apertures.
pub fn registers<M: Mmio + Clone>(m: M, dedicated: bool) -> Registers<View<M>> {
    let at = |offset| View::new(m.clone(), offset);
    Registers {
        processor: at(space::PROCESSOR),
        shareability: at(space::SYSREG),
        routes: [at(space::IDMA), at(space::INST)],
        control: at(space::CONTROL),
        user: at(space::USER),
        fences: dedicated.then(|| at(space::FENCES)),
    }
}

/// Minimal non-executable container set. No production firmware bytes.
pub struct Files {
    /// Management image.
    pub manager: Vec<u8>,
    /// Three DSP code images.
    pub cores: [Vec<u8>; 3],
}
impl Files {
    /// Construct a set with either a split v2 layout or a merged v3 one.
    pub fn new(protocol: u32) -> Self {
        let generation = Generation::Legacy1;
        let file = |id: u8| {
            let mut data = vec![0; 4096 + 64];
            let cfg = generation.config();
            let mut put = |pos: usize, v: u32| data[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
            put(generation.magic(), Target::Dsp as u32);
            put(generation.magic() + 4, 1);
            put(generation.magic() + 12, 64);
            put(cfg + 28, protocol);
            if id != 0 {
                if protocol == 2 {
                    put(cfg + 44, 3);
                    put(cfg + 48, 0x10000);
                    put(cfg + 52, 0x806);
                    put(cfg + 56, 0x20000);
                    put(cfg + 60, 1);
                    put(cfg + 64, 0x30000);
                    put(cfg + 68, 1);
                } else {
                    put(cfg + 44, 2);
                    put(cfg + 48, 0x10000);
                    put(cfg + 52, 3);
                    put(cfg + 56, 0x30000);
                    put(cfg + 60, 1);
                }
            }
            data[4096..].fill(id + 1);
            data
        };
        Self {
            manager: file(0),
            cores: [file(1), file(2), file(3)],
        }
    }
    /// Parse the files through the production decoder.
    pub fn parse(&self) -> google_gxp::Result<Images<'_>> {
        Images::parse(
            &self.manager,
            [&self.cores[0], &self.cores[1], &self.cores[2]],
        )
    }
}

/// Allocate one aligned synthetic remap and three independent DSP
/// apertures. The caller chooses whether log and trace rings are present.
pub fn buffers<const J: usize>(
    s: &Sim<Model>,
    cfg: &Config,
    telemetry: bool,
) -> Buffers<SimDma<Model>> {
    attach::<J, _>(s, |device| device, cfg, telemetry)
}

/// Provision the same DMA layout on a shared multi-IP simulation bus.
pub fn attach<const J: usize, D: sim::Device>(
    s: &Sim<D>,
    device: fn(&mut D) -> &mut Model,
    cfg: &Config,
    telemetry: bool,
) -> Buffers<SimDma<D>> {
    let win = |d: SimDma<D>| {
        let physical = d.bus_addr().0 + (1 << 32);
        Window::new(d, physical).unwrap()
    };
    let mcu = win(s.alloc(4096, u64::from(REMAP)));
    let shared = win(s.alloc(SHARED as usize, u64::from(DATA_OFFSET)));
    let mut last = 0;
    let mut alloc = |size: usize| {
        let d = s.alloc(size, 4096);
        last = d.bus_addr().0 + size as u64;
        d
    };
    let control = alloc(cfg.control.layout(1).unwrap().bytes());
    let user = alloc(cfg.user.layout(J).unwrap().bytes());
    let fences = cfg.fences.map(|m| alloc(m.layout(1).unwrap().bytes()));
    let log = telemetry.then(|| alloc(4096));
    let trace = telemetry.then(|| alloc(4096));
    let boot_at = mcu.device().start() + u64::from(BOOT_OFFSET);
    if last < boot_at {
        drop(s.alloc((boot_at - last) as usize, 1));
    }
    let boot = win(s.alloc(4096, 4096));
    assert_eq!(boot.device().start(), boot_at);
    let cores: [Window<_>; 3] = core::array::from_fn(|_| win(s.alloc(4096, 4096)));
    s.with_device(|block, _| {
        let m = device(block);
        m.images(
            [
                mcu.physical().start(),
                cores[0].physical().start(),
                cores[1].physical().start(),
                cores[2].physical().start(),
            ],
            BusAddr(boot_at),
        );
        m.control.map(&control);
        m.user.map(&user);
        if let Some(d) = fences.as_ref() {
            m.fences.map(d);
        }
        if let Some(d) = log.as_ref() {
            m.control.map(d);
        }
        if let Some(d) = trace.as_ref() {
            m.control.map(d);
        }
    });
    Buffers {
        memory: Memory {
            mcu,
            shared,
            boot,
            cores,
        },
        arenas: Arenas {
            control,
            user,
            fences,
            log,
            trace,
        },
    }
}
