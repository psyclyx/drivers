//! Start the GPU, let a compute shader fill a buffer in a process's own
//! address space, and shut down again.
use adreno::{
    ChipId, Config, Controller, Globals, Microcode, Outcome, PAGE, Pages, Queue, Refused,
    SecureExit, SecureWorld, Space, StallsTerminated, Table, Variant, regs,
};
use adreno_model::{Model, ModelConfig};
use core::future::{Future, ready};
use hw::time::us;
use hw::{DmaBuffer, Window};
use iommu::arm::tree::Extent;
use iommu::prot::Prot;
use sim::{Sim, SimDma};

const DATA: u64 = 0x40_0000_0000;
const CODE: u64 = 0x40_0010_0000;

struct Firmware<'a>(&'a Sim<Model>);
impl SecureWorld for Firmware<'_> {
    fn open_aperture(&mut self) -> impl Future<Output = Result<(), Refused>> {
        self.0.with_device(|m, _| m.set_aperture(true));
        ready(Ok(()))
    }
    fn load_zap(&mut self) -> impl Future<Output = Result<SecureExit, Refused>> {
        self.0.with_device(Model::load_zap);
        ready(Ok(SecureExit::ZapLoaded))
    }
}

fn space(s: &Sim<Model>, globals: &Globals, asid: u16) -> Space<SimDma<Model>, 1> {
    let chunk = s.alloc(16 * PAGE, PAGE as u64);
    let Ok(space) = Space::new(s, chunk, globals, asid, asid.into()) else {
        panic!("a chunk of 16 pages holds an empty space")
    };
    space
}

fn map(s: &Sim<Model>, to: &mut Space<SimDma<Model>, 1>, va: u64, bytes: &[u8]) -> SimDma<Model> {
    let mut page = s.alloc(PAGE, PAGE as u64);
    page.zero(0, PAGE);
    page.write_bytes(0, bytes);
    page.sync_for_device(0, PAGE);
    let backing = [Extent {
        pa: page.bus_addr().0,
        len: PAGE as u64,
    }];
    to.map(s, va, backing.into_iter(), Prot::RW).unwrap();
    page
}

fn main() {
    let s = adreno_model::world(ModelConfig::holi());
    let image = s.with_device(|m, _| m.config().microcode.clone());
    let image: Vec<u8> = image.iter().flat_map(|w| w.to_le_bytes()).collect();
    let microcode = Microcode::parse(&image).unwrap();
    println!("microcode {:#x}", microcode.version());

    let config = Config::for_chip(ChipId(0x0601_0900), Variant::Wrapper).unwrap();
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let pages = Pages {
        ring: page(0x8000),
        shadow: page(PAGE),
        fence: page(PAGE),
        microcode: page(microcode.body().len()),
    };
    let base = Globals::VENDOR_BASE;
    let Ok(mut queue) = Queue::<_, 8>::new(config.chip, pages, &microcode, base, 1) else {
        panic!("the pages are large enough")
    };
    // The space the GPU starts in. It must outlive every other.
    let kernel_space = space(&s, &queue.globals(), 1);
    let kernel: Table = kernel_space.table();
    let mut process = space(&s, &queue.globals(), 9);

    // The platform's part: rails, clocks, SMMU.
    s.with_device(|m, cx| {
        m.power_up(cx);
        m.mmu.start(kernel.ttbr0);
    });
    let mut gpu = Controller::new(
        Window::new(s.mmio(), 0),
        Window::new(s.mmio(), regs::WRAPPER_BASE),
        config,
    );
    s.run(gpu.start(&s, &mut queue, kernel, &mut Firmware(&s)))
        .unwrap();
    println!("GPU {:?} after {:?}", gpu.state(), s.now());

    let data = map(&s, &mut process, DATA, &[]);
    let job = adreno_model::Stream::new().shade(DATA, 1024, 0x00ff_8000);
    let bytes = job.bytes();
    map(&s, &mut process, CODE, &bytes);
    let stream = adreno::Stream {
        va: CODE,
        dwords: bytes.len() as u32 / 4,
    };
    let bell = gpu.doorbell();
    let point = queue.submit(&s, &bell, process.table(), &[stream]).unwrap();
    let done = loop {
        if let Some(done) = queue.poll(&s) {
            break done;
        }
        s.advance(us(1));
    };
    assert_eq!((done.point, done.outcome), (point, Outcome::Done));
    data.sync_for_cpu(0, PAGE);
    assert!((0..1024).all(|i| data.read_u32_le(i * 4) == 0x00ff_8000));
    println!("submission {} filled 1024 pixels", point.seqno);

    s.run(gpu.stop(&s, &mut queue)).unwrap();
    let retain = s.run(gpu.halt(&s, StallsTerminated)).unwrap();
    s.run(gpu.power_off(&s, retain)).unwrap();
    s.with_device(Model::power_down);
    gpu.power_lost(&s, &mut queue);
    s.with_device(|m, _| assert_eq!(m.take_violations(), []));
    println!("GPU {:?}, no violations", gpu.state());
}
