//! Bring the GPU up through its GMU, run two jobs with a collapse of the
//! core between them, and shut down again.
use adreno_gen8::rpmh::{Bcm, Buses, CoreLevel, HubLevel, Power, Rails, Tables};
use adreno_gen8::{
    Config, Controller, Gmu, GmuPages, LOG_BYTES, Level, Microcode, PAGE, Pages, Platform, Queue,
    Refused, SecureExit, Table, Windows, fw, hfi, regs,
};
use adreno_gen8_model::{Model, ModelConfig, Stream, firmware, microcode, world};
use core::future::{Future, ready};
use hw::time::us;
use hw::{DmaBuffer, Window};
use iommu::prot::Prot;
use sim::{Sim, SimDma};

const CODE: u64 = 0x40_0000_0000;
const DATA: u64 = 0x40_1000_0000;
type Answer<T> = Result<T, Refused>;

struct Rest<'a>(&'a Sim<Model>);
impl Platform for Rest<'_> {
    fn init_registers(&mut self, _: u32) -> impl Future<Output = Answer<bool>> {
        ready(Ok(true))
    }
    fn ticks(&mut self) -> u64 {
        self.0.now().as_nanos() * 192 / 10_000
    }
    fn vote_memory(&mut self) -> impl Future<Output = Answer<()>> {
        ready(Ok(()))
    }
    fn open_aperture(&mut self) -> impl Future<Output = Answer<()>> {
        self.0.with_device(|m, _| m.set_aperture(true));
        ready(Ok(()))
    }
    fn load_zap(&mut self) -> impl Future<Output = Answer<SecureExit>> {
        self.0.with_device(Model::load_zap);
        ready(Ok(SecureExit::ZapLoaded))
    }
}

/// Made up: the real numbers come from the command database.
fn power() -> Power<'static> {
    const BUS: Bcm = Bcm {
        addr: 0x5_0000,
        unit: 1_000_000,
        width: 32,
        vcd: 0,
    };
    Power {
        rails: Rails {
            gx: &[0, 64, 256],
            cx: &[0, 64, 256],
            mx: &[0, 64, 256],
            gmxc: &[],
        },
        buses: Buses {
            ddr: [BUS; 3],
            cnoc: BUS,
            levels: &[0, 762_000, 8_171_000],
            cnoc_levels: &[0, 100],
        },
        core: &[CoreLevel {
            khz: 160_000,
            corner: 64,
            hub_corner: None,
            acd: None,
        }],
        hub: &[HubLevel {
            khz: 475_000,
            corner: 64,
        }],
    }
}

fn main() {
    let s = world(ModelConfig::canoe());
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let config = Config::for_chip(0x4405_0a01).unwrap();
    println!("{}", config.chip.name);

    let file = firmware(5);
    let image = fw::Image::parse(&file).unwrap();
    let mut wanted = image.regions();
    let mut region = || page(wanted.next().unwrap().len as usize);
    let mem = GmuPages {
        queues: page(hfi::BYTES),
        log: page(LOG_BYTES),
        regions: [region(), region()],
    };
    let tables = Tables::new(config.chip, &power()).unwrap();
    let Ok(mut gmu) = Gmu::new(image, tables, mem) else {
        panic!("the pages are large enough")
    };
    let file = microcode();
    let code = Microcode::parse(&file).unwrap();
    let mem = Pages {
        ring: page(0x8000),
        shared: page(PAGE),
        restore: page(PAGE),
        microcode: page(code.body().len()),
    };
    let queue = Queue::<_, 8>::new(config.chip, mem, &code, 0x1_0000_0000, 1);
    let Ok(mut queue) = queue else {
        panic!("the pages are large enough")
    };

    // The platform's part: CX, clocks, SMMU, and two address spaces with the
    // kernel's buffers in them.
    let space = |ttbr0| {
        s.with_device(|m, _| {
            for g in queue.globals() {
                m.maps.map(ttbr0, g.va, g.pa, g.len, g.prot);
            }
        });
        Table { ttbr0, tag: 0 }
    };
    let (kernel, process) = (space(0x1000), space(0x2000));
    let map = |va, bytes: &[u8]| -> SimDma<Model> {
        let mut mem = page(PAGE);
        mem.write_bytes(0, bytes);
        mem.sync_for_device(0, PAGE);
        let pa = mem.bus_addr();
        s.with_device(|m, _| m.maps.map(process.ttbr0, va, pa, PAGE as u64, Prot::RW));
        mem
    };
    let out = map(DATA, &[]);
    s.with_device(|m, cx| {
        for p in gmu.mappings() {
            m.maps.map_gmu(p.va, p.pa, p.len);
        }
        m.power_up(cx, kernel.ttbr0);
    });

    let at = |base| Window::new(s.mmio(), base);
    let windows = Windows {
        core: at(0),
        gmu: at(regs::GMU_BASE),
        misc: at(regs::MISC_BASE),
        rscc: at(regs::RSCC_BASE),
    };
    let level = Level { core: 0, memory: 1 };
    let mut gpu = Controller::new(windows, config, level);
    s.run(gpu.start(&s, &mut gmu, &mut queue, kernel, &mut Rest(&s)))
        .unwrap();
    println!("running at {} us", s.now().as_nanos() / 1000);

    let (bell, irq) = (gpu.doorbell(), gpu.irq_handle());
    irq.take_irq().unwrap();
    for n in 1..=2u32 {
        s.advance(us(1000));
        let on = s.with_device(|m, _| m.core_on());
        let job = Stream::new().work(5000).draw(DATA + u64::from(n) * 4, n);
        let bytes = job.bytes();
        let va = CODE + u64::from(n) * 0x1000;
        let _job = map(va, &bytes);
        let stream = adreno_gen8::Stream {
            va,
            dwords: (bytes.len() / 4) as u32,
        };
        let sent = queue.submit(&s, &bell, process, &[stream]).unwrap();
        s.run(queue.flush(&s, &bell)).unwrap();
        while !s.irq_asserted() {
            s.advance(us(1));
        }
        irq.take_irq().unwrap();
        let done = queue.poll(&s).unwrap();
        assert_eq!(done.point, sent.point);
        out.sync_for_cpu(0, 16);
        let wrote = out.read_u32_le(n as usize * 4);
        println!(
            "job {n}: {:?}, wrote {wrote}, core was on: {on}",
            done.outcome
        );
        assert_eq!(wrote, n);
    }

    s.run(gpu.stop(&s, &mut queue)).unwrap();
    s.run(gpu.slumber(&s, &mut gmu)).unwrap();
    s.with_device(Model::power_down);
    gpu.power_lost(&s, &mut queue);
    assert_eq!(s.with_device(|m, _| m.take_violations()), []);
    println!("off at {} us", s.now().as_nanos() / 1000);
}
