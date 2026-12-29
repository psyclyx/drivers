//! The whole stack with no operating system underneath: `halos-mali-csf`
//! bringing up the GPU model, whose firmware then runs a kernel job, built
//! for `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-mali-csf-model --example mali_csf_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mali_csf_wasm_demo.wasm

use hw::DmaBuffer;
use hw::time::us;
use iommu::arm::tree::Extent;
use mali_csf::jobs::{Jobs, SYNC_BYTES, Stream};
use mali_csf::mmu::{Attributes, MemoryType, Space};
use mali_csf::sched::{Class, Endpoints, Group, Groups, Queue};
use mali_csf::wire::{image::Image, timer::Source};
use mali_csf::{Config, Controller, Rails};
use mali_csf_model::{Model, ModelConfig, asm};
use sim::{SimDma, SimMmio};

const PAGE: usize = 4096;
const RING: u64 = 0x10_0000;
const SYNC: u64 = 0x20_0000;
const WORK: u64 = 0x30_0000;
const RW: Attributes = Attributes {
    memory: MemoryType::Uncached,
    write: true,
    execute: false,
    pbha: 0,
};

type Dma = SimDma<Model>;

fn main() {
    let model = ModelConfig::default();
    let file = model.firmware.clone();
    let sim = mali_csf_model::sim(model);
    sim.set_tracing(false);
    let alloc = |pages: usize| {
        let mut d = sim.alloc(pages * PAGE, PAGE as u64);
        d.zero(0, pages * PAGE);
        d.sync_for_device(0, pages * PAGE);
        d
    };
    let extent = |d: &Dma| {
        core::iter::once(Extent {
            pa: d.bus_addr().0,
            len: d.len() as u64,
        })
    };

    // One rung at a time, as on a first run.
    let image = Image::parse(&file).expect("image");
    let memory = alloc(image.footprint() as usize / PAGE);
    let cfg = Config::zuma_pro(Source::Timestamp(24_576_000));
    let mut gpu: Controller<SimMmio<Model>, Dma, 8, 2> =
        Controller::new(sim.mmio(), memory, alloc(16), &cfg);
    let chip = gpu.identify(&sim).expect("identify");
    println!("identify: {}, cores {:#x}", chip.name, chip.cores);
    println!("reset: {:?}", sim.run(gpu.reset(&sim)).expect("reset"));
    sim.run(gpu.power_l2(&sim)).expect("L2");
    println!("power_l2: L2 on");
    sim.run(gpu.boot(&sim, &image)).expect("boot");
    let layout = *gpu.interface().expect("booted");
    println!("boot: {} group slots", layout.groups);
    sim.run(gpu.init_global(&sim)).expect("init");
    println!("init_global: firmware configured and alive");

    // An address space with a ring, sync objects and a page to work in.
    let mut space: Space<Dma, 4> = gpu.new_space(alloc(16)).map_err(|(e, _)| e).expect("space");
    let (ring, sync, mut work) = (alloc(1), alloc(1), alloc(1));
    let program = asm::bytes(&[
        asm::mov48(0, WORK + 0x800),
        asm::mov32(2, 42),
        asm::store(2, 0, 1, 0),
        asm::wait(asm::ALL_SCOREBOARDS),
    ]);
    work.write_bytes(0, &program);
    work.sync_for_device(0, program.len());
    for (va, d) in [(RING, &ring), (SYNC, &sync), (WORK, &work)] {
        sim.run(gpu.map(&sim, &mut space, va, extent(d), RW))
            .expect("map");
    }

    // A group with one queue that the kernel fills.
    let mut jobs =
        Jobs::<_, { PAGE / SYNC_BYTES }>::new(ring, 4096, sync, SYNC, 0, layout.features)
            .map_err(|(e, ..)| e)
            .expect("jobs");
    let queue = Queue::new(alloc(2), RING, 4096, 0)
        .map_err(|(e, _)| e)
        .expect("queue");
    let state = alloc(layout.suspend_size as usize / PAGE);
    let mut group = Group::new(state, Class::Medium, Endpoints::all(&chip));
    assert!(group.set_queue(0, queue).is_ok());
    let mut groups = Groups::<_, 2, 4>::new();
    let group = groups.insert(group).ok().expect("room");
    sim.run(gpu.attach(&sim, &mut groups, group, &mut space))
        .expect("attach");
    let stream = Stream {
        va: WORK,
        len: program.len() as u32,
    };
    let (point, _) = gpu
        .submit(&sim, &mut groups, group, 0, &mut jobs, stream)
        .expect("submit");
    loop {
        sim.run(gpu.tick(&sim, &mut groups, |_, _| None))
            .expect("tick");
        let progress = gpu
            .poll_jobs(&sim, &groups, group, 0, &mut jobs)
            .expect("a queue");
        if progress.done {
            break;
        }
        sim.advance(us(10));
    }
    let done = jobs.next_done().expect("polled");
    assert_eq!(done.point, point);
    work.sync_for_cpu(0x800, 4);
    println!(
        "job {}: failed {}, wrote {}",
        done.point.seqno,
        done.failed,
        work.read_u32_le(0x800)
    );

    sim.run(gpu.suspend(&sim, &mut groups)).expect("suspend");
    println!("suspend: the rails may go");
    println!(
        "resume: {:?}",
        sim.run(gpu.resume(&sim, Rails::Lost)).expect("resume")
    );
    let bad = sim.with_device(|m, _| m.take_violations());
    println!("violations: {bad:?}, virtual time: {:?}", sim.now());
}
