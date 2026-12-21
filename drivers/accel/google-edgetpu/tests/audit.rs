//! Ordered MMIO, DMA publication, surprise removal, Send and stack use.
mod common;
use common::{FAST, World, cfg, channel, context, make, payload, work, world};
use gcip_mailbox::regs::rio::RIO as PORT;
use google_edgetpu::{
    Boot, Error, Result,
    regs::{CMU, RIO, SYSREG},
};
use google_edgetpu_model::{fixture::Options, space};
use gs_mailbox::regs::MBOX;
use gs_ssmt::regs::SSMT;
use hw::{
    Mmio,
    regmap::{RegInfo, RegMap},
    time::ms,
};
use probe::{Faulty, Removal, audit};
const APERTURES: [(usize, RegMap); 11] = [
    (space::PROCESSOR, RIO),
    (space::SYSREG, SYSREG),
    (space::LEFT, SSMT),
    (space::RIGHT, SSMT),
    (space::CONTROL, PORT),
    (space::USER, PORT),
    (space::EXTERNAL, PORT),
    (space::EXTERNAL + space::STRIDE, PORT),
    (space::EXTERNAL + 2 * space::STRIDE, PORT),
    (space::CMU, CMU),
    (space::GSA, MBOX),
];
const COUNT: usize = RIO.len()
    + SYSREG.len()
    + SSMT.len()
    + SSMT.len()
    + PORT.len()
    + PORT.len()
    + PORT.len()
    + PORT.len()
    + PORT.len()
    + CMU.len()
    + MBOX.len();
const ALL: [RegInfo; COUNT] = {
    let mut regs = [RIO[0]; COUNT];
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
    let (mut owner, file) = make(s, &m, &cfg(), Options::default());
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
    let mut services = google_edgetpu::Services {
        loader: &mut loader,
        manager: &mut manager,
        resources: &mut power,
    };

    let image = file.parse().unwrap();
    if rescue {
        owner.throttle(s, services.resources, 600_000).await?;
    }
    owner.start(s, &mut services, &Boot::new(&image)).await?;
    owner.snapshot(s)?;
    owner.observed_rate(&hw::Window::new(&m, space::CMU))?;
    if !rescue {
        owner.throttle(s, services.resources, 500_000).await?;
        let a = owner
            .open(s, services.resources, context(2, 5, &[payload(2)]))
            .await?;
        owner.connect(s, services.resources, a, 7).await?;
        owner.peer_errors(s, a, 2)?;
        let ticket = owner.submit(s, a, work())?;
        assert_eq!(owner.wait(s).await?.ticket, ticket);
        owner.disconnect(s, services.resources, a).await?;
        owner.pause(s, services.resources, a).await?;
        owner.suspend(s, &mut services).await?;
        owner.wake(s, &mut services).await?;
        owner.resume(s, services.resources, a).await?;
        owner.close(s, services.resources, a).await?;
    }
    owner.stop(s, &mut services).await?;
    loader.release(s).await.map_err(gsa_error)?;
    loader.stop(s).map_err(gsa_error)?;
    assert!(power.idle());
    s.with_device(|m, _| {
        assert_eq!(m.violation(), None);
        assert_eq!(m.gsa.services.state(gsa::Image::Tpu), 0);
        assert_eq!(m.ports(), [5, 6]);
    });
    Ok(())
}
fn run(k: u64, rescue: bool) -> u64 {
    let s = world();
    if rescue {
        s.with_device(|m, _| {
            m.control.inject(gcip_mailbox_model::Faults {
                reject: Some((gcip::kci::Opcode::Shutdown, 7)),
                ..gcip_mailbox_model::Faults::default()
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
        eprintln!("Rio rescue {rescue} over {count} register accesses");
        for k in 0..=count {
            run(k, rescue);
        }
    }
}

#[test]
fn futures_are_send_and_bounded() {
    use gcip_runtime::{Access, Grant, Window};
    use gcip_runtime_model::Platform;
    use google_edgetpu::{Buffers, Controller, Memory, Registers, Rings, Services};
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

    let config = cfg();
    let control = config
        .control
        .layout(1)
        .unwrap()
        .bytes()
        .next_multiple_of(4096);
    let user = config
        .user
        .layout(12)
        .unwrap()
        .bytes()
        .next_multiple_of(4096);
    let buffers = Buffers {
        memory: Memory {
            code: region(base, 4096),
            shared: Grant::new(
                base + 4096,
                base + 4096 + (1 << 32),
                (8192 + control + user) as u32,
                Access::ReadWrite,
            )
            .unwrap(),
            secure: None,
        },
        telemetry: [
            Some(Rings {
                log: map(base + 4096, 4096),
                trace: map(base + 8192, 4096),
            }),
            None,
        ],
        hardware: None,
        control: map(base + 12288, control),
        user: map(base + 12288 + control as u64, user),
        peers: [None, None, None],
    };
    let regs = Registers {
        processor: ZeroMmio,
        shareability: ZeroMmio,
        routes: [ZeroMmio, ZeroMmio],
        control: ZeroMmio,
        user: ZeroMmio,
        peers: [None, None, None],
    };
    let mut owner = Controller::<_, _, 12, 2, 8>::new(regs, buffers, config).unwrap();
    let mut loader = google_gsa::Controller::new(
        ZeroMmio,
        map(4096, 4096),
        google_gsa::Config { reply: FAST },
    )
    .unwrap();
    let mut manager =
        google_gsa::manager::Channel::new(ipc_model::Queue::new(2, 12), gsa::Image::Tpu, FAST)
            .unwrap();
    let mut resources = Platform::default();
    let mut svc = Services {
        resources: &mut resources,
        loader: &mut loader,
        manager: &mut manager,
    };

    let (_, file) = make(&world(), ZeroMmio, &config, Options::default());
    let image = file.parse().unwrap();
    let boot = Boot::new(&image);
    let context = context(1, 7, &[]);
    let sizes = [
        measured(owner.start(&h, &mut svc, &boot)),
        measured(owner.open(&h, svc.resources, context)),
        measured(owner.wait(&h)),
        measured(owner.quiesce(&h, &mut svc)),
        measured(owner.release(&h, &mut svc)),
        measured(owner.suspend(&h, &mut svc)),
        measured(owner.wake(&h, &mut svc)),
        measured(owner.stop(&h, &mut svc)),
        measured(owner.throttle(&h, svc.resources, 500_000)),
    ];
    eprintln!("Rio control futures {sizes:?}");
    assert!(sizes.iter().all(|v| *v < 4096));
}
