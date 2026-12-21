//! SNOC startup after WLFW handoff, scan and wireless wake under WASI.
use ath10k::{
    Config, Controller, Depths, Engine, ce, htt,
    target::{self, FRAME},
    wdi,
    wmi::{
        Firmware, Request, Sleep, Workspace,
        scan::{Id, Scan},
        vdev::{Interface, Role},
    },
};
use ath10k_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::Sim;
use wlan::{Band, Channel};
fn main() {
    let sim = Sim::new(Model::new(ModelConfig::firmware()), BusAddr(0x1_0100_0000));
    let depths = Depths([8; target::HOST]);
    let buffers = ce::Buffers {
        pipes: Engine::ALL.map(|engine| sim.alloc(depths.bytes(engine), 64)),
        indices: sim.alloc(target::INDEX_BYTES, 64),
    };
    let mut ctl = Controller::new(
        sim.mmio(),
        buffers,
        Config {
            depths,
            ..Config::LINUX
        },
    )
    .unwrap();
    let cfg = htt::Config {
        tx: 64,
        rx: htt::Layout {
            entries: 128,
            fill: 32,
            ..htt::Layout::LINUX
        },
        ..htt::Config::LINUX
    };
    let mut data = htt::Data::<_, 1>::new(
        htt::Buffers {
            bank: sim.alloc(cfg.tx_bytes(), 64),
            pool: sim.alloc(cfg.rx.bytes(), 64),
            index: sim.alloc(4, 64),
        },
        cfg,
    )
    .unwrap();
    let mut fw = Firmware::new(sim.alloc(4096, 64), htt::Format::Native);
    let mut io = Workspace {
        rx: &mut [0; FRAME],
        tx: &mut [0; FRAME],
    };
    let start = sim
        .run(ctl.start(&sim, &mut fw, &mut data, &mut io, |_| Ok(())))
        .unwrap();
    println!(
        "HTT {}.{} with station {}",
        start.version.major, start.version.minor, start.ready.mac
    );
    let mut owner = fw.management().unwrap();
    let accel = wdi::Config {
        tx_entries: 8,
        ce_entries: 16,
        ..wdi::Config::LINUX
    };
    let layout = accel.layout(cfg).unwrap();
    let ring = |n| sim.alloc(n, n as u64);
    let mut w = wdi::Offload::new(
        wdi::Buffers {
            tx: ring(layout.tx),
            ce: ring(layout.ce),
            rx: ring(layout.rx),
            returns: ring(layout.returns),
            indices: sim.alloc(wdi::INDICES, 64),
            pool: sim.alloc(layout.pool, wdi::SLOT as u64),
        },
        accel,
        &data,
    )
    .unwrap();
    w.prepare(&sim).unwrap();
    let bells = wdi::Doorbells {
        tx: BusAddr(0x2_0000_0010),
        rx: BusAddr(0x2_0000_0020),
    };
    sim.run(w.bind(&mut ctl, &sim, &data, bells, io.rx, |m| owner.observe(m)))
        .unwrap();
    sim.run(w.enable(&mut ctl, &sim, io.rx, |m| owner.observe(m)))
        .unwrap();
    let stats = sim
        .run(w.issue(&mut ctl, &sim, wdi::Request::Stats, io.rx, |m| {
            owner.observe(m)
        }))
        .unwrap();
    assert!(matches!(stats, wdi::Response::Stats(_)));
    sim.run(w.pause(&mut ctl, &sim, io.rx, |m| owner.observe(m)))
        .unwrap();
    println!("WDI2 after pause {:?}", w.state());
    let sta = Interface {
        id: 0,
        role: Role::Station,
        mac: start.ready.mac,
    };
    let channels = [Channel::new(Band::Ghz5, 36).unwrap()];
    let id = Id::linux(0);
    for request in [
        Request::Create(sta),
        Request::Scan(Scan::passive(id, &channels)),
        Request::Cancel(id),
        Request::Echo(0x1234),
    ] {
        sim.run(owner.issue(&mut ctl, &sim, request, &mut io, |_| Ok(())))
            .unwrap();
    }
    sim.run(owner.suspend(&mut ctl, &sim, Sleep::Wireless, &data, &mut io, |_| Ok(())))
        .unwrap();
    let wake = sim
        .run(owner.resume(&mut ctl, &sim, &mut io, |_| Ok(())))
        .unwrap()
        .unwrap();
    println!("Wake reason {}. HTT RX tail {}", wake.reason, data.tail());
    sim.run(owner.issue(&mut ctl, &sim, Request::Delete(0), &mut io, |_| Ok(())))
        .unwrap();
    sim.run(ctl.drain(&sim)).unwrap();
    ctl.quiesce(&sim).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.violations(), [] as [&str; 0]);
        m.reset();
    });
    ctl.after_reset(&sim);
    w.after_reset(&sim);
    fw.after_reset();
    data.after_reset(|_| panic!());
    owner.after_reset(|_| panic!());
}
