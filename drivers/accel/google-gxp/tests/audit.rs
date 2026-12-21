//! Real register and DMA path including recovery and every access cut.
mod common;
use common::{FAST, World, cfg, channel, make, payload, work, world};
use gcip_mailbox::regs::callisto::CALLISTO as PORT;
use google_gxp::{
    Boot, Context, Error, Result,
    regs::{CALLISTO, SYSREG},
};
use google_gxp_model::{Faults, fixture::Files, space};
use gs_mailbox::regs::MBOX;
use gs_ssmt::regs::SSMT;
use hw::{
    Mmio,
    regmap::{RegInfo, RegMap},
    time::ms,
};
use probe::{Faulty, Removal, audit};
const APERTURES: [(usize, RegMap); 8] = [
    (0, CALLISTO),
    (space::SYSREG, SYSREG),
    (space::IDMA, SSMT),
    (space::INST, SSMT),
    (space::CONTROL, PORT),
    (space::USER, PORT),
    (space::FENCES, PORT),
    (space::GSA, MBOX),
];
const COUNT: usize = CALLISTO.len()
    + SYSREG.len()
    + SSMT.len()
    + SSMT.len()
    + PORT.len()
    + PORT.len()
    + PORT.len()
    + MBOX.len();
const ALL: [RegInfo; COUNT] = {
    let mut regs = [CALLISTO[0]; COUNT];
    let mut bank = 0;
    let mut dest = 0;
    while bank < APERTURES.len() {
        let (base, map) = APERTURES[bank];
        let mut index = 0;
        while index < map.len() {
            let mut item = map[index];
            item.offset += base;
            regs[dest] = item;
            dest += 1;
            index += 1;
        }
        bank += 1;
    }
    regs
};
async fn path(s: &World, m: impl Mmio, rescue: bool) -> Result<()> {
    let mut owner = make(s, &m, &cfg());
    let mut power = gcip_runtime_model::Platform::default();
    let mut manager = channel(s);
    let mut loader = google_gsa::Controller::new(
        hw::Window::new(&m, space::GSA),
        s.alloc(4096, 4096),
        google_gsa::Config { reply: FAST },
    )
    .unwrap();
    let gsa_error = |e| {
        assert_eq!(e, google_gsa::Error::Gone);
        Error::Gone
    };
    loader.start(s).map_err(gsa_error)?;
    loader.acquire(s).await.map_err(gsa_error)?;
    let mut services = google_gxp::Services {
        loader: &mut loader,
        manager: &mut manager,
        resources: &mut power,
    };
    let files = Files::new(3);
    let images = files.parse()?;
    if rescue {
        owner.throttle(s, services.resources, 600_000).await?;
    }
    owner.start(s, &mut services, &Boot::new(&images)).await?;
    owner.snapshot(s)?;
    if !rescue {
        owner.throttle(s, services.resources, 500_000).await?;
        let client = owner
            .open(
                s,
                services.resources,
                Context {
                    id: 2,
                    cores: 2,
                    scratch: &[],
                    payload: &[payload(2)],
                },
            )
            .await?;
        owner.link(s, services.resources, client, 5).await?;
        let t = owner.submit(s, client, work())?;
        assert_eq!(owner.wait(s).await?.ticket, t);
        owner.unlink(s, services.resources, client).await?;
        owner.close(s, services.resources, client).await?;
    }
    owner.stop(s, &mut services).await?;
    loader.release(s).await.map_err(gsa_error)?;
    loader.stop(s).map_err(gsa_error)?;
    assert!(power.idle());
    s.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert_eq!(m.gsa.services.state(gsa::Image::Dsp), 0);
        assert_eq!(m.ports(), [4, 5]);
    });
    Ok(())
}
fn run(k: u64, rescue: bool) -> u64 {
    let s = world();
    if rescue {
        s.with_device(|m, _| {
            m.inject(Faults {
                silent: 1,
                no_shutdown: true,
                ..Faults::default()
            });
        });
    }
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(10), path(&s, regs, rescue))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, &ALL).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, &ALL).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k} rescue {rescue}"),
        }
    }
    plan.accesses()
}
#[test]
fn clean_path() {
    for rescue in [false, true] {
        assert!(run(u64::MAX, rescue) > 120);
    }
}
#[test]
fn surprise_removal() {
    for rescue in [false, true] {
        let count = run(u64::MAX, rescue);
        eprintln!("GXP rescue {rescue} over {count} register accesses");
        for k in 0..=count {
            run(k, rescue);
        }
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use gcip_runtime::Window;
    use gcip_runtime_model::Platform;
    use google_gxp::{Arenas, Buffers, Controller, Memory, Registers, Services};
    use hw::{
        BusAddr, NopHal,
        dma::HostDma,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    let h = NopHal::new();
    let map = |addr, len| HostDma::new(vec![0u8; len], BusAddr(addr));
    let region = |addr, len| Window::new(map(addr, len), addr + (1 << 32)).unwrap();
    let base = 0x0100_0000;
    let buffers = Buffers {
        memory: Memory {
            mcu: region(base, 4096),
            cores: core::array::from_fn(|i| region(base + 0x0040_0000 + (i as u64) * 4096, 4096)),
            shared: region(base + 0x0020_0000, 0x80000),
            boot: region(base + 0x003f_f000, 4096),
        },
        arenas: Arenas {
            control: map(base + 0x0028_0000, 16384),
            user: map(base + 0x0029_0000, 8192),
            fences: Some(map(base + 0x002a_0000, 4096)),
            log: None,
            trace: None,
        },
    };
    let regs = Registers {
        processor: ZeroMmio,
        shareability: ZeroMmio,
        routes: [ZeroMmio, ZeroMmio],
        control: ZeroMmio,
        user: ZeroMmio,
        fences: Some(ZeroMmio),
    };
    let mut owner = Controller::<_, _, 4, 2>::new(regs, buffers, cfg()).unwrap();
    let mut loader = google_gsa::Controller::new(
        ZeroMmio,
        map(4096, 4096),
        google_gsa::Config { reply: FAST },
    )
    .unwrap();
    let mut manager =
        google_gsa::manager::Channel::new(ipc_model::Queue::new(2, 12), gsa::Image::Dsp, FAST)
            .unwrap();
    let mut resources = Platform::default();
    let mut svc = Services {
        resources: &mut resources,
        loader: &mut loader,
        manager: &mut manager,
    };
    let files = Files::new(3);
    let images = files.parse().unwrap();
    let boot = Boot::new(&images);
    let context = Context {
        id: 1,
        cores: 1,
        scratch: &[],
        payload: &[],
    };
    let sizes = [
        measured(owner.start(&h, &mut svc, &boot)),
        measured(owner.open(&h, svc.resources, context)),
        measured(owner.wait(&h)),
        measured(owner.quiesce(&h, &mut svc)),
        measured(owner.release(&h, &mut svc)),
        measured(owner.stop(&h, &mut svc)),
        measured(owner.throttle(&h, svc.resources, 500_000)),
    ];
    eprintln!("GXP control futures {sizes:?}");
    assert!(sizes.iter().all(|v| *v < 4096));
}
