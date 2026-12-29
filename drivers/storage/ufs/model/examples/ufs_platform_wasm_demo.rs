//! Vendor-host bring-up and DMA under WASI, using the simulated external
//! providers. Boot image writes and boot LU selection are simulation-only.
//! They exercise a synthetic RAM image with no hardware side effects.
//! All clock rates and lane limits here are model properties.
//!
//!     cargo build -p halos-ufs-model --example ufs_platform_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ufs_platform_wasm_demo.wasm

use gsa::kdn::{Slot, Update, Wrapped};
use hw::{DmaBuffer, Mmio, Window, time::ms};
use scsi::Command;
use sim::{DMA_BASE, Device, Sim, SimDma, SimMmio};
use ufs::{
    Controller, DevCmdSlot, Queue, Quirks, Segment, TaskList, TransferList,
    exynos::{self, DescriptorMode, Windows, fmp::Context},
    platform::{Limits, Series},
    pm::{Embedded, Ports, Session, Target},
    qcom, utmrl_bytes,
};
use ufs_model::{
    exynos::{self as gs, ExynosModel},
    qcom::{self as qmp, QcomModel},
};

type Memory<T> = (TransferList<SimMmio<T>, SimDma<T>>, DevCmdSlot<SimDma<T>>);

// Synthetic boot provisioning independent of the two host types.
// LU0 is the ordinary test disk used for encrypted I/O.
fn add_boot_units(host: &mut ufs_model::ModelConfig) {
    let mut boot = ufs_model::Boot {
        selected: 1,
        ..ufs_model::Boot::default()
    };
    boot.ids[1] = 2;
    boot.ids[2] = 1;
    host.lus = 3;
    host.features.boot = Some(boot);
}

fn simulated_boot<T: Device, P>(
    s: &Sim<T>,
    c: &Controller<SimMmio<T>, P>,
    list: &mut TransferList<SimMmio<T>, SimDma<T>>,
    dev: &mut DevCmdSlot<SimDma<T>>,
    info: &ufs::DeviceInfo,
) {
    use ufs::{
        maintenance::BootId,
        service::{Data, Slot, Transfer},
    };
    let map = s
        .run(c.maintenance(s, dev, list, info).unwrap().boot_luns())
        .unwrap()
        .unwrap();
    let unit = map.unit(BootId::B).unwrap();
    assert_ne!(map.active().unwrap(), unit);
    let mut slot = Slot::new(s.alloc(8192, 4096));
    let disk = s
        .run(
            c.maintenance(s, dev, list, info)
                .unwrap()
                .probe_io(&mut slot, unit.unit_index),
        )
        .unwrap();
    assert_eq!(disk.unit(), unit);
    let blob: Vec<_> = (0..12288u32).map(|n| (n / 257) as u8).collect();
    let mut back = vec![0; blob.len()];
    s.run(slot.transfer(
        c,
        s,
        list,
        &disk,
        Transfer {
            lba: 0,
            fua: false,
            data: Data::Write(&blob),
        },
    ))
    .unwrap();
    s.run(slot.flush(c, s, list, unit.unit_index)).unwrap();
    s.run(slot.transfer(
        c,
        s,
        list,
        &disk,
        Transfer {
            lba: 0,
            fua: false,
            data: Data::Read(&mut back),
        },
    ))
    .unwrap();
    assert_eq!(back, blob);
    let selected = s
        .run(
            c.maintenance(s, dev, list, info)
                .unwrap()
                .select_boot(map.selected(), BootId::B),
        )
        .unwrap();
    assert_eq!(&selected, unit);
    println!(
        "Verified {} bytes and selected simulated boot LU {}",
        slot.confirmed(),
        unit.unit_index
    );
}

fn io<T: Device, P: Embedded<Sim<T>>, M: Mmio>(
    s: &Sim<T>,
    c: &mut Controller<SimMmio<T>, P>,
    tasks: &mut TaskList<M, SimDma<T>>,
    prepare: impl FnOnce(&mut Controller<SimMmio<T>, P>, &mut TransferList<SimMmio<T>, SimDma<T>>),
) -> Memory<T> {
    let cfg = c.list_config(4).unwrap();
    let mut list = TransferList::new(
        cfg,
        s.mmio(),
        s.alloc(cfg.utrl_bytes(), 1024),
        s.alloc(cfg.ucd_bytes(), 128),
    )
    .unwrap();
    let mut dev = c
        .dev_cmd_slot(s.alloc(DevCmdSlot::<SimDma<T>>::BYTES, 128))
        .unwrap();
    let mut info = s.run(c.bring_up(s, &mut list, &mut dev, tasks)).unwrap();
    prepare(c, &mut list);
    simulated_boot(s, c, &mut list, &mut dev, &info);
    let mut out = s.alloc(4096, 4096);
    let back = s.alloc(4096, 4096);
    let data: Vec<_> = (0..4096u32).map(|i| (i * 19 + 7) as u8).collect();
    out.write_bytes(0, &data);
    out.sync_for_device(0, 4096);
    for (cmd, buf) in [
        (Command::write10(1, 1, false, 4096), &out),
        (Command::read10(1, 1, false, 4096), &back),
    ] {
        let tag = list.reserve().unwrap();
        let segments = [Segment::new(buf.bus_addr(), 4096)];
        if c.quirks().contains(Quirks::FMP_PRDT) {
            // Only descriptor formatting and keyslot routing are modeled.
            list.issue_kdn(s, tag, 0, &cmd, &segments, Context { slot: 2, dun: 15 })
                .unwrap();
        } else if c.platform().ice_profile().is_some() {
            list.issue_ice(
                s,
                tag,
                0,
                &cmd,
                &segments,
                qcom_ice::Context {
                    slot: 2,
                    data_unit: 4096,
                    dun: 15,
                },
            )
            .unwrap();
        } else {
            list.issue(s, tag, 0, &cmd, false, &segments).unwrap();
        }
        s.advance(ms(1));
        assert!(list.take(s, tag).unwrap().outcome(c.quirks()).is_good());
    }
    back.sync_for_cpu(0, 4096);
    let mut got = vec![0; 4096];
    back.read_bytes(0, &mut got);
    assert_eq!(got, data);
    s.run(c.lu_reset(s, tasks, 0)).unwrap();
    let mut service = ufs::service::Slot::new(s.alloc(512, 128));
    let ports = Ports {
        host: c,
        list: &mut list,
        dev: &mut dev,
        tasks,
        service: &mut service,
        info: &mut info,
    };
    let mut pm = Session::new(ports, Target::SLEEP, &[0]).unwrap();
    assert!(!s.run(pm.suspend(s)).unwrap().keep_vcc());
    s.run(pm.resume(s)).unwrap();
    assert!(!pm.restarted());
    println!(
        "{} on {} HS-G{} x{} passed write, read, LU reset and retained sleep",
        info.model(),
        c.config().board.name,
        c.pwr_info().gear_rx,
        c.pwr_info().lane_rx
    );
    // Keep the lists and device command slot alive through shutdown.
    (list, dev)
}

fn qunipro() {
    let mut model = qmp::ModelConfig {
        ice: Some(qcom_ice_model::ModelConfig::default()),
        ..qmp::ModelConfig::default()
    };
    add_boot_units(&mut model.host);
    let cfg = qcom::Config::qmp_v3(
        model.rates,
        Limits {
            lanes: 2,
            hs_gear: 3,
            series: Series::B,
        },
    );
    let s = Sim::new(QcomModel::new(model), DMA_BASE);
    let engine = qcom_ice::Engine::new(Window::new(s.mmio(), qmp::ICE), qcom_ice::Config::LINUX);
    let mut c = Controller::new_qcom_with_ice(
        s.mmio(),
        Window::new(s.mmio(), qmp::PHY),
        engine,
        QcomModel::provider(&s),
        cfg,
    )
    .unwrap();
    // This synthetic host keeps its reference pad and PHY register
    // domain powered while the analogue block sleeps.
    c.set_runtime_phy(qcom::RuntimePhy::CollapseKeepPad)
        .unwrap();
    let n = c.nutmrs();
    let mut tasks = TaskList::new(n, c.quirks(), s.mmio(), s.alloc(utmrl_bytes(n), 1024)).unwrap();
    let km = Sim::new(
        qcom_hwkm_model::Model::new(qcom_hwkm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let (mut master, mut keys) = qcom_hwkm_model::attach(
        &km,
        c.platform().profile().unwrap(),
        qcom_hwkm::Config::HOLI,
    );
    let install = qcom_ice::keys::Update::Install {
        slot: 2,
        data_unit: 4096,
        key: qcom_hwkm::Wrapped::parse(&[0; 68]).unwrap(),
    };
    let (mut list, _dev) = io(&s, &mut c, &mut tasks, |_, list| {
        km.run(keys.start(&mut master, &km)).unwrap();
        km.run(list.update_ice(&km, &mut keys, install)).unwrap();
    });
    s.with_device(|m, _| assert_eq!(m.starts(), 1));
    println!("QMP analogue collapse retained PHY calibration and host reference pad");
    km.run(list.update_ice(&km, &mut keys, qcom_ice::keys::Update::Evict(2)))
        .unwrap();
    km.run(keys.stop(&km)).unwrap();
    s.run(c.scale_clocks(
        &s,
        qcom::Rates {
            core: 70_000_000,
            unipro: 37_500_000,
        },
    ))
    .unwrap();
    s.run(c.power_off(&s)).unwrap();
    assert!(s.with_device(|m, _| m.gates().is_empty() && m.encrypted().len() == 2));
}

fn exynos_host() {
    let mut model = gs::ModelConfig {
        kdn: true,
        iocc: Some(0),
        ..gs::ModelConfig::default()
    };
    add_boot_units(&mut model.host);
    let mut cfg = exynos::Config::embedded(
        model.mclk,
        model.reference,
        Limits {
            lanes: 2,
            hs_gear: 4,
            series: Series::B,
        },
        model.fixed_prdt,
    );
    cfg.coherent = model.coherent;
    cfg.descriptor = DescriptorMode::Kdn;
    let s = Sim::new(ExynosModel::new(model), DMA_BASE);
    let map = |origin| Window::new(s.mmio(), origin);
    let windows = Windows {
        hci: map(gs::HCI),
        unipro: map(gs::UNIPRO),
        pma: map(gs::PMA),
    };
    let g = Sim::new(google_gsa_model::Gsa::default(), DMA_BASE);
    let mut client =
        google_gsa::Controller::new(g.mmio(), g.alloc(4096, 4096), google_gsa::Config::LINUX)
            .unwrap();
    client.start(&g).unwrap();
    let keys = gs::Kdn::new(&s, client);
    let mut smc = smccc_model::Model::default();
    smc.status(0);
    smc.status(0);
    let sys = syscon::Direct::new(map(gs::HSI2), 4096);
    let iocc = exynos::Iocc::new(gs::IOCC, 0x30, 0x30).unwrap();
    let provider =
        exynos::fmp::Provider::new(&g, keys, smc, sys, ExynosModel::provider(&s)).with_iocc(iocc);
    let mut c = Controller::new_exynos(s.mmio(), windows, provider, cfg).unwrap();
    let n = c.nutmrs();
    let mut tasks = TaskList::new_exynos(
        n,
        c.quirks(),
        map(0),
        map(gs::HCI),
        s.alloc(utmrl_bytes(n), 1024),
    )
    .unwrap();
    let slot = Slot::new(2).unwrap();
    let (mut list, _dev) = io(&s, &mut c, &mut tasks, |ctrl, list| {
        let keys = ctrl.fmp_provider().keys();
        g.run(keys.service().acquire(&g)).unwrap();
        let key = Wrapped::new(&[0x6c; 96]).unwrap();
        g.run(list.update_kdn(&g, keys, Update::Program(slot, key)))
            .unwrap();
    });
    let keys = c.fmp_provider().keys();
    g.run(list.update_kdn(&g, keys, Update::Evict(slot)))
        .unwrap();
    g.run(keys.service().release(&g)).unwrap();
    g.with_device(|d, _| assert_eq!(d.keys.retained, 0));
    s.run(c.power_off(&s)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.phy_powered());
        assert_eq!(m.crypto().len(), 2);
    });
}

fn main() {
    qunipro();
    exynos_host();
}
