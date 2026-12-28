//! SM8850: QUniPro revision 6 with the QMP v4 PHY, HS-G5, hardware
//! queues and TrustZone key slots.

mod common;

use common::*;
use hw::{Mmio, time::us};
use qcom_ice::{Context, keys::Update};
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma};
use ufs::{
    Controller, DevQuirks, Error, Fault, Invalid, IssueError, McqQueues, Queue, Unsupported,
    platform::Series,
    qcom::{
        self, Action, Gate, Rates, Reset, Resources, RuntimePhy, SharedIce, phy::canoe::regs as p,
        phy::regs as v3, regs as r,
    },
    quirks::ufs_vendor,
    regs::{self, mcq_opr},
    wire::uic::attr,
};
use ufs_model::qcom::{Fault as Inject, ICE, IceRequest, ModelConfig as Model, PHY, QcomModel};

const LOW: Rates = Rates {
    core: 100_000_000,
    unipro: 100_000_000,
};
type Queues = Vec<ufs::mcq::HwQueue<QM, SimDma<QcomModel>>>;

/// Virtual time any one operation may take.
fn bounded<F: Future>(s: &QSim, f: F) -> F::Output {
    s.run_within(ms(5_000), f)
        .expect("operation hung in virtual time")
}

fn config(m: &Model) -> qcom::Config {
    let s = Sim::new(QcomModel::new(m.clone()), DMA_BASE);
    let limits = qcom::sm8850_limits(&s.mmio(), m.host.lanes as u8).unwrap();
    let mut cfg = qcom::Config::sm8850(m.rates, limits);
    cfg.host.timeouts = fast();
    cfg
}

fn queues<P: hw::Mmio, R>(s: &QSim, c: &Controller<QM, qcom::Qcom<P, R>>, n: u8) -> Queues {
    (0..n)
        .map(|i| {
            let q = c.mcq_queue_config(i, i * 8, 8, PRDT).unwrap();
            ufs::mcq::HwQueue::new(
                q,
                s.mmio(),
                s.alloc(q.sq_bytes(), 1024),
                s.alloc(q.cq_bytes(), 1024),
                s.alloc(q.ucd_bytes(), 128),
            )
            .unwrap()
        })
        .collect()
}

struct World<R: Resources<Action>> {
    s: QSim,
    c: QCtrl<R>,
    qs: Queues,
    dev: ufs::DevCmdSlot<SimDma<QcomModel>>,
    tasks: ufs::TaskList<QM, SimDma<QcomModel>>,
}

impl<R: Resources<Action>> World<R> {
    fn new(s: QSim, c: QCtrl<R>) -> Self {
        Self {
            qs: queues(&s, &c, 2),
            dev: make_dev(&s, &c),
            tasks: make_tasks(&s, &c),
            s,
            c,
        }
    }
    fn start(&mut self) -> ufs::Result<ufs::DeviceInfo> {
        let mut q = McqQueues {
            queues: &mut self.qs,
        };
        bounded(
            &self.s,
            self.c
                .bring_up(&self.s, &mut q, &mut self.dev, &mut self.tasks),
        )
    }
    fn finish(&mut self, queue: usize, tag: ufs::Tag) {
        let deadline = self.s.now() + ms(1);
        loop {
            self.s.tick();
            if let Some(done) = self.qs[queue].take(&self.s, tag) {
                assert!(done.outcome(self.c.quirks()).is_good());
                return;
            }
            assert!(self.s.now() < deadline);
            self.s.advance(us(5));
        }
    }
    fn io(&mut self, queue: usize) {
        let mut out = alloc(&self.s, 4096);
        fill(&mut out, 91);
        out.sync_for_device(0, 4096);
        let want = read_all(&out);
        let back = alloc(&self.s, 4096);
        for (cmd, buf) in [
            (scsi::Command::write10(5, 1, false, 4096), &out),
            (scsi::Command::read10(5, 1, false, 4096), &back),
        ] {
            let tag = self.qs[queue].reserve().unwrap();
            self.qs[queue]
                .issue(&self.s, tag, 0, &cmd, false, &[seg(buf)])
                .unwrap();
            self.finish(queue, tag);
        }
        back.sync_for_cpu(0, 4096);
        assert_eq!(read_all(&back), want);
    }
}

fn world(m: Model) -> World<impl Resources<Action>> {
    let cfg = config(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let c = qunipro(&s, cfg);
    World::new(s, c)
}

#[test]
fn gear5_series_b_with_hardware_queues() {
    let mut w = world(Model::sm8850());
    w.start().unwrap();
    let mode = *w.c.pwr_info();
    assert_eq!(
        (mode.gear_rx, mode.gear_tx, mode.hs_rate, mode.lane_rx),
        (5, 5, 2, 2)
    );
    assert_eq!(w.c.platform().revision().major, 6);
    w.io(1);
    let m = w.s.mmio();
    assert_eq!(m.read(r::REG_UFS_SYS1CLK_1US), 403);
    assert_eq!(m.read(r::REG_UFS_CFG0) & r::CFG0_LEGACY, 0);
    assert_eq!(m.read(r::REG_UFS_CFG1), (1 << 31) | (1 << 26) | 1);
    assert_eq!(m.read(r::UFS_AH8_CFG), 0x183c);
    assert_eq!(m.read(r::REG_UFS_MEM_SHARED_ICE_CONFIG), 2);
    assert_eq!(m.read(r::REG_UFS_MEM_SHARED_ICE_ALG3_NUM_CORE), 0x0d0f_1c1c);
    let phy = |r: hw::Reg<u32>| m.read32(PHY + r.offset);
    assert_eq!(phy(p::UFS_PHY_MULTI_LANE_CTRL1), 2);
    assert_eq!(phy(p::UFS_PHY_PCS_CTRL1), 0x41);
    assert_eq!(phy(p::UFS_PHY_TX_HSGEAR_CAPABILITY), 5);
    assert_eq!(phy(p::UFS_PHY_TX_POST_EMP_G4_G5), 8);
    // Nothing goes to the older layout.
    assert_eq!(phy(v3::UFS_PHY_MULTI_LANE_CTRL1), 0);
    w.s.with_device(|m, _| {
        assert_eq!(m.starts(), 1);
        assert_eq!(m.gates().len(), 13);
        assert_eq!(m.host().unipro(r::DME_VS_CORE_CLK_CTRL), Some(0x8193_0200));
        assert_eq!(m.host().unipro(r::PA_VS_CORE_CLK_40NS_CYCLES), Some(16));
        assert_eq!(
            m.host().unipro(attr::PA_TXHSADAPTTYPE),
            Some(attr::PA_INITIAL_ADAPT)
        );
    });
}

#[test]
fn the_phy_powers_up_under_the_host_reset() {
    let mut w = world(Model::sm8850());
    w.start().unwrap();
    let actions = w.s.with_device(|m, _| m.actions().to_vec());
    let at = |a| actions.iter().position(|x| x.1 == a).unwrap();
    let device = at(Action::Reset(Reset::Device, true));
    let host = at(Action::Reset(Reset::Host, true));
    let first = at(Action::Gate(Gate::Qref, true));
    let last = at(Action::Gate(Gate::Pad, true));
    let release = at(Action::Reset(Reset::Host, false));
    let done = at(Action::Reset(Reset::Device, false));
    assert_eq!([device, host, first], [0, 1, 2]);
    assert!(last < release && release < done);
    assert!(actions[release].0.since(actions[last].0) >= us(200));
    assert!(actions[done].0.since(actions[release].0) >= ms(1));
}

#[test]
fn an_older_device_gets_the_gear4_calibration() {
    let mut m = Model::sm8850();
    m.device = 3;
    m.host.spec_version = 0x0310;
    m.host.max_hs_gear = 4;
    let cfg = config(&m);
    assert_eq!((cfg.limits.hs_gear, cfg.limits.series), (4, Series::B));
    let mut w = world(m);
    w.start().unwrap();
    assert_eq!(w.c.pwr_info().gear_rx, 4);
    assert_eq!(
        w.s.mmio()
            .read32(PHY + p::UFS_PHY_RX_HSGEAR_CAPABILITY.offset),
        4
    );
    w.io(0);
}

#[test]
fn legacy_doorbell_mode_remains_available() {
    let mut m = Model::sm8850();
    m.host.lanes = 1;
    let mut cfg = config(&m);
    cfg.host.use_mcq = false;
    cfg.shared_ice = Some(SharedIce::Static { rx_percent: 60 });
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut c = qunipro(&s, cfg);
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    bounded(&s, c.bring_up(&s, &mut list, &mut dev, &mut tasks)).unwrap();
    round_trip(&s, &mut list);
    let m = s.mmio();
    assert_eq!(m.read(r::REG_UFS_MEM_SHARED_ICE_CONFIG), 0);
    // 19 of 32 cores for reception.
    assert_eq!(m.read(r::REG_UFS_MEM_SHARED_ICE_ALG1_NUM_CORE), 0x0d13);
    assert_eq!(
        m.read32(PHY + p::UFS_PHY_MULTI_LANE_CTRL1.offset),
        0xa,
        "single lane"
    );
    assert_eq!(
        c.enable_queue_interrupts(&s, sim::BusAddr(0x1000)),
        Err(Error::Unsupported(Unsupported::Mcq))
    );
    bounded(&s, c.power_off(&s)).unwrap();
}

#[test]
fn load_groups_follow_the_vendor_table() {
    let mut m = Model::sm8850();
    m.host.max_hs_gear = 5;
    let mut cfg = config(&m);
    cfg.shared_ice = Some(SharedIce::LINUX);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut w = World::new(s.clone(), qunipro(&s, cfg));
    w.start().unwrap();
    let word = |off| s.mmio().read32(off);
    assert_eq!(word(0x260c), 1);
    assert_eq!((word(0x2614), word(0x2618)), (0x8000_050c, 0x0000_2000));
    assert_eq!((word(0x265c), word(0x2660)), (0x8000_0a07, 0x2001_2001));
    cfg.shared_ice = Some(SharedIce::Static { rx_percent: 101 });
    let bad = Controller::new_qcom(
        s.mmio(),
        hw::Window::new(s.mmio(), PHY),
        QcomModel::provider(&s),
        cfg,
    );
    assert_eq!(bad.err(), Some(Error::Invalid(Invalid::SharedIce)));
}

#[test]
fn completion_vectors_and_the_shared_line_register() {
    for (revision, vectors) in [(6 << 28, 31 << 12), (7 << 28, 0)] {
        let mut m = Model::sm8850();
        m.revision = revision;
        let mut w = world(m);
        let target = sim::BusAddr(0x1_7100_0040);
        assert_eq!(
            w.c.enable_queue_interrupts(&w.s, target),
            Err(Error::Invalid(Invalid::LinkState))
        );
        w.start().unwrap();
        w.c.enable_queue_interrupts(&w.s, target).unwrap();
        let m = w.s.mmio();
        assert_eq!(m.read(regs::REG_UFS_ESILBA), 0x7100_0040);
        assert_eq!(m.read(regs::REG_UFS_ESIUBA), 1);
        assert_eq!(m.read(r::REG_UFS_CFG3), vectors);
        assert_ne!(m.read(regs::REG_UFS_MEM_CFG) & regs::ESI_ENABLE, 0);

        let buf = alloc(&w.s, 4096);
        let cqis = |q: usize| 0x2_10c0 + 0x100 * q + mcq_opr::REG_CQIS.offset;
        for q in 0..2 {
            m.write32(cqis(q), 1);
        }
        assert_eq!(qcom::outstanding_queues(&m), Ok(0));
        let tag = w.qs[1].reserve().unwrap();
        w.qs[1]
            .issue(
                &w.s,
                tag,
                0,
                &scsi::Command::read10(0, 1, false, 4096),
                false,
                &[seg(&buf)],
            )
            .unwrap();
        w.s.advance(us(20));
        assert_eq!(qcom::outstanding_queues(&m), Ok(2));
        w.finish(1, tag);
    }
}

#[test]
fn samsung_devices_get_their_link_overrides() {
    for (product, equalized) in [("KLUFG8RHHF-F0G1", true), ("KLUXX", false)] {
        let mut m = Model::sm8850();
        m.host.manufacturer_id = ufs_vendor::SAMSUNG;
        m.host.product = product;
        let mut w = world(m);
        w.start().unwrap();
        let q = w.c.dev_quirks();
        assert!(q.contains(DevQuirks::PA_TX_HSG1_SYNC_LENGTH));
        assert_eq!(q.contains(DevQuirks::PA_TX_DEEMPHASIS_TUNING), equalized);
        assert_eq!(
            bounded(&w.s, w.c.dme_peer_get(&w.s, attr::PA_TX_HSG1_SYNC_LENGTH)),
            Ok(0x4a)
        );
        let emphasis = w.s.mmio().read32(PHY + p::UFS_PHY_TX_POST_EMP_G4_G5.offset);
        assert_eq!(emphasis, if equalized { p::DEEMPHASIS } else { 8 });
    }
}

#[test]
fn clocks_scale_and_analogue_collapse_restores_the_queues() {
    let mut w = world(Model::sm8850());
    w.start().unwrap();
    let full = w.c.platform().rates();
    bounded(&w.s, w.c.scale_clocks(&w.s, LOW)).unwrap();
    assert_eq!(w.s.mmio().read(r::REG_UFS_SYS1CLK_1US), 100);
    w.io(0);
    bounded(&w.s, w.c.scale_clocks(&w.s, full)).unwrap();
    w.io(1);
    bounded(&w.s, w.c.power_off(&w.s)).unwrap();
    assert!(w.s.with_device(|m, _| m.gates().is_empty()));
    McqQueues { queues: &mut w.qs }.abort_all();
    w.start().unwrap();
    w.io(1);
}

#[test]
fn power_control_failures_release_everything() {
    for gate in [Gate::Qref, Gate::Domain, Gate::QrefClock, Gate::Rx(1)] {
        let mut w = world(Model::sm8850());
        w.s.with_device(|m, _| m.inject(Inject::Resource(Action::Gate(gate, true))));
        assert_eq!(w.start().err(), Some(Error::Device(Fault::Resource)));
        assert!(w.s.with_device(|m, _| m.gates().is_empty()), "{gate:?}");
        w.start().unwrap();
    }
}

#[test]
fn phys_and_hosts_must_match() {
    let m = Model::sm8850();
    let cfg = config(&m);
    let attach = |m: Model, cfg| {
        let s = Sim::new(QcomModel::new(m), DMA_BASE);
        Controller::new_qcom(
            s.mmio(),
            hw::Window::new(s.mmio(), PHY),
            QcomModel::provider(&s),
            cfg,
        )
        .err()
    };
    let old = Model {
        revision: 4 << 28,
        ..m.clone()
    };
    let s = Sim::new(QcomModel::new(old.clone()), DMA_BASE);
    assert_eq!(
        qcom::sm8850_limits(&s.mmio(), 2),
        Err(Error::Invalid(Invalid::PhyPairing(4)))
    );
    assert_eq!(
        attach(old, cfg),
        Some(Error::Unsupported(Unsupported::Revision(4 << 28)))
    );
    let mut fast = cfg;
    fast.limits.hs_gear = 6;
    assert_eq!(attach(m, fast), Some(Error::Invalid(Invalid::LinkLimits)));
}

/// TrustZone as the key slot calls see it.
struct Secure<'a>(&'a QSim);

impl qcom_ice::hwkm::Firmware for Secure<'_> {
    type Error = hw::Kind;
    type Wrapped<'a> = &'a [u8];
    fn program<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        slot: u8,
        _: Self::Wrapped<'_>,
    ) -> impl Future<Output = Result<(), hw::Kind>> {
        let ok = self
            .0
            .with_device(|m, _| m.ice_mut().unwrap().program(slot));
        core::future::ready(ok.then_some(()).ok_or(hw::Kind::Device))
    }
    fn clear<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        slot: u8,
    ) -> impl Future<Output = Result<(), hw::Kind>> {
        let ok = self.0.with_device(|m, _| m.ice_mut().unwrap().clear(slot));
        core::future::ready(ok.then_some(()).ok_or(hw::Kind::Device))
    }
}

fn encrypted() -> Model {
    Model {
        ice: Some(qcom_ice_model::ModelConfig {
            version: 0x0400_0000,
            key_manager: Some(0x287),
            ..Default::default()
        }),
        ..Model::sm8850()
    }
}

#[test]
fn wrapped_keys_reach_every_queue() {
    let m = encrypted();
    let cfg = config(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let map = |at| hw::Window::new(s.mmio(), at);
    let engine = qcom_ice::Engine::new(map(ICE), qcom_ice::Config::WRAPPED);
    let c = Controller::new_qcom_with_ice(s.mmio(), map(PHY), engine, QcomModel::provider(&s), cfg)
        .unwrap();
    let mut w = World::new(s.clone(), c);
    w.start().unwrap();
    let mut keys =
        w.c.platform()
            .ice()
            .unwrap()
            .wrapped_slots(Secure(&s))
            .unwrap();
    let install = || Update::Install {
        slot: 3,
        data_unit: 4096,
        key: &[0; 100][..],
    };
    let ctx = Context {
        slot: 3,
        data_unit: 4096,
        dun: 77,
    };
    let data = alloc(&s, 4096);
    let cmd = scsi::Command::read10(0, 1, false, 4096);
    let mut all = McqQueues { queues: &mut w.qs };
    all.invalidate_ice().unwrap();
    // A refused key blocks encryption on every queue until it is settled.
    s.with_device(|m, _| m.ice_mut().unwrap().inject(qcom_ice_model::Fault::Refuse));
    assert!(bounded(&s, all.update_ice(&s, &mut keys, install())).is_err());
    assert_eq!(all.ice_pending(), Some(3));
    for q in all.queues.iter_mut() {
        let tag = q.reserve().unwrap();
        assert_eq!(
            q.issue_ice(&s, tag, 0, &cmd, &[seg(&data)], ctx),
            Err(IssueError::Crypto)
        );
        q.release(tag);
    }
    bounded(&s, all.update_ice(&s, &mut keys, install())).unwrap();
    assert_eq!(all.ice_pending(), None);
    let tags = [0, 1].map(|i| {
        let tag = all.queues[i].reserve().unwrap();
        let short = scsi::Command::read10(0, 1, false, 2048);
        assert_eq!(
            all.queues[i].issue_ice(&s, tag, 0, &short, &[seg(&data)], ctx),
            Err(IssueError::Crypto)
        );
        all.queues[i]
            .issue_ice(&s, tag, 0, &cmd, &[seg(&data)], ctx)
            .unwrap();
        tag
    });
    // The slot table is shared, so a busy queue holds up every change.
    assert_eq!(
        bounded(&s, all.update_ice(&s, &mut keys, Update::Evict(3))),
        Err(Error::Device(Fault::Busy))
    );
    for (i, tag) in tags.into_iter().enumerate() {
        w.finish(i, tag);
    }
    s.with_device(|m, _| {
        assert_eq!(m.encrypted(), [IceRequest { slot: 3, dun: 77 }; 2]);
    });
    let mut all = McqQueues { queues: &mut w.qs };
    bounded(&s, all.update_ice(&s, &mut keys, Update::Evict(3))).unwrap();
    bounded(&s, w.c.power_off(&s)).unwrap();
}

/// Attach, bring up, encrypted-capable I/O, a clock change, collapse
/// and resume, with the register blocks gone after `k` accesses.
fn cycle(k: u64) -> (ufs::Result<()>, u64, u64) {
    use probe::{
        audit,
        fault::{Faulty, Removal},
    };
    let s = Sim::new(QcomModel::new(encrypted()), DMA_BASE);
    let gone = Removal::after(k);
    let host = Faulty::new(s.mmio(), &gone);
    let result = s
        .run_within(ms(5_000), async {
            let mut limits = qcom::sm8850_limits(&&host, 2)?;
            limits.series = Series::B;
            let mut cfg = qcom::Config::sm8850(Model::sm8850().rates, limits);
            cfg.host.timeouts = fast();
            let engine = qcom_ice::Engine::new(host.window(ICE), qcom_ice::Config::WRAPPED);
            let mut c = Controller::new_qcom_with_ice(
                &host,
                host.window(PHY),
                engine,
                QcomModel::provider(&s),
                cfg,
            )?;
            c.set_runtime_phy(RuntimePhy::CollapseKeepPad)?;
            let mut qs = Vec::new();
            for i in 0..2 {
                let layout = c.mcq_queue_config(i, i * 8, 8, PRDT)?;
                qs.push(ufs::mcq::HwQueue::new(
                    layout,
                    &host,
                    s.alloc(layout.sq_bytes(), 1024),
                    s.alloc(layout.cq_bytes(), 1024),
                    s.alloc(layout.ucd_bytes(), 128),
                )?);
            }
            let mut dev = c.dev_cmd_slot(s.alloc(Dev::BYTES, 128))?;
            let slots = c.nutmrs();
            let buf = s.alloc(ufs::utmrl_bytes(slots), 1024);
            let mut tasks = ufs::TaskList::new(slots, c.quirks(), &host, buf)?;
            let mut all = McqQueues { queues: &mut qs };
            c.bring_up(&s, &mut all, &mut dev, &mut tasks).await?;
            c.enable_queue_interrupts(&s, sim::BusAddr(0x40))?;
            c.scale_clocks(&s, LOW).await?;
            c.hibern8_enter(&s).await?;
            c.hibern8_exit(&s).await?;
            c.power_off(&s).await
        })
        .expect("bounded");
    if k == u64::MAX {
        let records = s.records();
        assert_eq!(audit::fences(&records, regs::UFS).count(), 0);
        assert_eq!(audit::sync(&records, regs::UFS).count(), 0);
    }
    (result, gone.accesses(), gone.lost_reads())
}

#[test]
fn surprise_removal_and_audits() {
    let (result, n, _) = cycle(u64::MAX);
    result.unwrap();
    eprintln!("SM8850 removal {n} accesses");
    for k in 0..n {
        let (result, _, lost) = cycle(k);
        match result {
            Err(e) => assert_eq!(e, Error::Gone, "after {k} of {n}"),
            Ok(()) => assert_eq!(lost, 0, "after {k} of {n}"),
        }
    }
}

#[test]
fn queue_futures_are_send() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio, assert_send},
    };
    let h = NopHal::new();
    let regs = PresetMmio(&[
        (0, 0x4007_001f),
        (4, 0x0002_0107),
        (8, 0x400),
        (0xe4, 6 << 28),
    ]);
    let cfg = config(&Model::sm8850());
    let buf = |n| HostDma::new(vec![0; n], sim::BusAddr(0x10_0000));
    let mut c = Controller::new_qcom(regs, ZeroMmio, |_| Ok(()), cfg).unwrap();
    let q = c.mcq_queue_config(0, 0, 8, 8).unwrap();
    let mut qs = [ufs::mcq::HwQueue::new(
        q,
        regs,
        buf(q.sq_bytes()),
        buf(q.cq_bytes()),
        buf(q.ucd_bytes()),
    )
    .unwrap()];
    let mut dev = c.dev_cmd_slot(buf(Dev::BYTES)).unwrap();
    let slots = c.nutmrs();
    let mut tasks =
        ufs::TaskList::new(slots, c.quirks(), regs, buf(ufs::utmrl_bytes(slots))).unwrap();
    let mut all = McqQueues { queues: &mut qs };
    let start = c.bring_up(&h, &mut all, &mut dev, &mut tasks);
    assert_send(&start);
    eprintln!("SM8850 bring_up {} bytes", size_of_val(&start));
    assert!(size_of_val(&start) < 16_384);
}

proptest::proptest! {
    #[test]
    fn core_division(total in 0u32..=0xffff, percent in 0u8..=100) {
        let split = qcom::split(total, percent);
        let total = total % 256;
        let rx = split & 0xff;
        proptest::prop_assert_eq!(rx + (split >> 8), total);
        proptest::prop_assert!((i64::from(rx) * 100 - i64::from(total) * i64::from(percent)).abs() <= 50);
    }
}
