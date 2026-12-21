//! `probe` audits over the driver's own bring-up and I/O, and a surprise
//! removal at every register access of attach and bring-up.
//!
//! * Fences and syncs: the controller and device are brought up (legacy
//!   list and MCQ), a block is written and read back, LU0's unit
//!   descriptor is read, a logical unit reset goes through the UTMRL, and
//!   the controller is stopped; `probe::audit::fences` and
//!   `probe::audit::sync` must find nothing against [`ufs::regs::UFS`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a
//!   clean bring-up. Every run must end in `Error::Gone` (or `Ok` when the
//!   only accesses lost were writes the driver never needed to read back),
//!   within a bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use scsi::Command;
use sim::{DMA_BASE, DmaBuffer, Sim};
use ufs::ctrl::{Controller, McqQueues};
use ufs::regs::UFS;
use ufs::{DevCmdSlot, HwQueue, Queue, Quirks, TaskList, TransferList, utmrl_bytes};
use ufs_model::{ModelConfig, UfsModel};

const BS: u32 = 4096;

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(UFS).span(t, from.saturating_sub(4), to));
}

fn check(t: &[Stamped]) {
    let unfenced: Vec<_> = audit::fences(t, UFS).collect();
    for u in &unfenced {
        show(t, u, u.dma, u.write);
    }
    let unsynced: Vec<_> = audit::sync(t, UFS).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(t, u, from, to);
    }
    assert_eq!(
        unfenced,
        [],
        "ufs: register writes not ordered after DMA writes"
    );
    assert_eq!(unsynced, [], "ufs: DMA accesses without cache maintenance");
}

/// Legacy: bring-up, a block written and read back the way a block layer
/// does it (synced for the device after filling, for the CPU before
/// reading), a descriptor read, an LU reset, stop.
#[test]
fn legacy_bring_up_io_and_stop_are_fenced_and_synced() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 11);
    out.sync_for_device(0, 4096);
    let want = read_all(&out);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::write10(3, 1, false, BS),
        &[seg(&out)],
    );
    assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    let back = alloc(&sim, 4096);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read10(3, 1, false, BS),
        &[seg(&back)],
    );
    assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    back.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&back), want);

    sim.run(ctrl.read_unit_desc(&sim, &mut dev, &mut list, 0))
        .expect("unit descriptor");
    sim.run(ctrl.lu_reset(&sim, &mut tasks, 0))
        .expect("lu reset");
    sim.run(ctrl.stop(&sim)).expect("stop");
    check(&sim.records());
}

/// MCQ: the same over two hardware queues.
#[test]
fn mcq_bring_up_io_and_stop_are_fenced_and_synced() {
    let (sim, mut ctrl, mut qs, mut dev, _tasks, _info) = ready_mcq(ModelConfig::mcq(), 2, 8);
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 5);
    out.sync_for_device(0, 4096);
    let want = read_all(&out);
    let t = qs[1].reserve().unwrap();
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::write10(9, 1, false, BS),
            false,
            &[seg(&out)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[1], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    let back = alloc(&sim, 4096);
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(9, 1, false, BS),
            false,
            &[seg(&back)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[0], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    back.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&back), want);

    sim.run(ctrl.read_unit_desc(&sim, &mut dev, &mut qs[0], 0))
        .expect("unit descriptor");
    sim.run(ctrl.stop(&sim)).expect("stop");
    check(&sim.records());
}

async fn services<M: hw::Mmio, P, T: sim::Device>(
    s: &Sim<T>,
    c: &Controller<M, P>,
    q: &mut impl ufs::service::ScsiQueue,
    dev: &mut DevCmdSlot<sim::SimDma<T>>,
    info: &ufs::DeviceInfo,
) -> ufs::Result<()> {
    use rpmb::Frame;
    use rpmb_model::fixture_tag;
    use ufs::maintenance::BootId;
    use ufs::service::{Data, Power, Slot, Transfer};
    let mut slot = Slot::new(alloc(s, 8192));
    let mut entries = [scsi::Lun::default(); 3];
    assert_eq!(slot.report_luns(c, s, q, &mut entries).await?, 3);
    let map = c.maintenance(s, dev, q, info)?.boot_luns().await?.unwrap();
    assert_eq!(map.active().unwrap().unit_index, 0);
    let target = map.unit(BootId::A).unwrap();
    let mut path = c.maintenance(s, dev, q, info)?;
    assert!(path.probe_io(&mut slot, 2).await?.protected());
    assert_eq!(path.supply_policy().await?.protected_luns(), Some(1 << 2));
    let next = path.probe_io(&mut slot, target.unit_index).await?;
    assert_eq!(next.unit(), target);
    let payload = vec![0x5d; 12288];
    slot.transfer(
        c,
        s,
        q,
        &next,
        Transfer {
            lba: 1,
            fua: false,
            data: Data::Write(&payload),
        },
    )
    .await?;
    slot.flush(c, s, q, target.unit_index).await?;
    let mut back = vec![0xff; payload.len()];
    slot.transfer(
        c,
        s,
        q,
        &next,
        Transfer {
            lba: 1,
            fua: false,
            data: Data::Read(&mut back),
        },
    )
    .await?;
    assert_eq!(payload, back);
    let selected = c
        .maintenance(s, dev, q, info)?
        .select_boot(map.selected(), BootId::A)
        .await?;
    assert_eq!(&selected, target);
    let unit = c.read_unit_desc(s, dev, q, 0).await?;
    let disk = slot.probe_disk(c, s, q, info, &unit).await?;
    slot.unmap(c, s, q, &disk, &[scsi::unmap::Extent { lba: 0, blocks: 1 }])
        .await?;
    slot.flush(c, s, q, 0).await?;
    let regions = c.rpmb_regions(s, dev, q, info).await?;
    let geom = regions.geometry(0).expect("configured region");
    let mut request = [Frame::write(3, 1, 0, &[0x41; 256])];
    request[0].set_mac(&fixture_tag(&request));
    let mut ack = [Frame::EMPTY];
    let plan = slot.route_rpmb(c, s, q, geom, &request, &mut ack).await?;
    assert_eq!(
        plan.verify(&ack, |f, t| fixture_tag(f) == *t)
            .unwrap()
            .counter,
        Some(1)
    );
    let mut frames = vec![Frame::EMPTY; 9];
    let request = [Frame::read(geom.medium, 3, 9, [24; 16])];
    let plan = slot
        .route_rpmb(c, s, q, geom, &request, &mut frames)
        .await?;
    plan.verify(&frames, |f, t| fixture_tag(f) == *t).unwrap();
    assert_eq!(frames[0].data(), &[0x41; 256]);
    assert_eq!(frames[8].data(), &[0; 256]);
    {
        use ufs::maintenance::{
            Background, BoosterControl, Events, FLUSH_THRESHOLD, Resize, Rtc, Temperature,
        };
        let mut path = c.maintenance(s, dev, q, info)?;
        path.health().await?;
        path.set_active_icc(ufs::wire::power::Currents::default())
            .await?;
        path.set_events(
            Events::temperatures(info) | Events::device_level(info),
            Events::NONE,
        )
        .await?;
        let e = path.exceptions().await?;
        path.service_bkops(&mut Background::default(), e.active())
            .await?;
        path.temperature(Temperature::Case).await?;
        path.exception_id().await?;
        path.update_rtc(&mut Rtc::new(info), 1_700_000_000).await?;
        path.set_timestamp(1_700_000_000_000_000_000).await?;
        let buffer = path.write_booster().await?.unwrap();
        path.set_booster(
            buffer,
            BoosterControl::Enabled {
                manual: true,
                hibern8: true,
            },
        )
        .await?;
        path.booster_status(buffer).await?;
        path.service_booster(buffer, FLUSH_THRESHOLD).await?;
        path.request_resize(buffer, Resize::Decrease).await?;
    }
    slot.set_power(c, s, q, Power::Sleep).await?;
    slot.set_power(c, s, q, Power::Active).await?;
    Ok(())
}

fn service_config(m: &mut ModelConfig) {
    m.spec_version = 0x410;
    m.lu0_blocks = 8;
    m.lus = 3;
    m.features.write_protect[2] = 1;
    let mut boot = ufs_model::Boot {
        selected: 2,
        ..ufs_model::Boot::default()
    };
    boot.ids[..2].copy_from_slice(&[2, 1]);
    m.features.boot = Some(boot);
    m.rpmb_units[0] = 1;
    m.features.extended = 0x1030;
    m.features.booster = Some(ufs_model::Booster {
        lun: None,
        units: 16,
        preserve: true,
        resize: true,
    });
}

fn provision(target: &mut UfsModel) {
    assert!(target.set_device_flag(ufs::wire::desc::flag_idn::PWR_ON_WPE, true));
    target
        .rpmb(0)
        .unwrap()
        .set_provider(rpmb_model::fixture_tag);
}

/// Every bound a bring-up can wait on is far below this; a run that
/// outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Attach and bring up (legacy or MCQ) with the device gone after `k`
/// register accesses. Returns the outcome, the accesses made and the
/// reads lost.
fn removed_after(k: u64, mcq: bool) -> (Result<(), ufs::Error>, u64, u64, Vec<String>) {
    let mut model = if mcq {
        ModelConfig::mcq()
    } else {
        ModelConfig::default()
    };
    service_config(&mut model);
    let sim = Sim::new(UfsModel::new(model), DMA_BASE);
    sim.with_device(|m, _| provision(m));
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let mut cfg = if mcq { mcq_config() } else { config() };
    cfg.board.write_booster = true;
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, cfg)?;
        let n = ctrl.nutmrs();
        let mut tasks = TaskList::new(n, ctrl.quirks(), &regs, sim.alloc(utmrl_bytes(n), 1024))?;
        let mut dev = ctrl.dev_cmd_slot(sim.alloc(DevCmdSlot::<D>::BYTES, 128))?;
        if mcq {
            let mut qs = Vec::new();
            for i in 0..2u8 {
                let c = ctrl.mcq_queue_config(i, i * 8, 8, PRDT)?;
                let (sq, cq) = (sim.alloc(c.sq_bytes(), 1024), sim.alloc(c.cq_bytes(), 1024));
                qs.push(HwQueue::new(
                    c,
                    &regs,
                    sq,
                    cq,
                    sim.alloc(c.ucd_bytes(), 128),
                )?);
            }
            let info = ctrl
                .bring_up(
                    &sim,
                    &mut McqQueues { queues: &mut qs },
                    &mut dev,
                    &mut tasks,
                )
                .await?;
            services(&sim, &ctrl, &mut qs[0], &mut dev, &info).await?;
        } else {
            let lc = ctrl.list_config(PRDT)?;
            let utrl = sim.alloc(lc.utrl_bytes(), 1024);
            let ucds = sim.alloc(lc.ucd_bytes(), 128);
            let mut list = TransferList::new(lc, &regs, utrl, ucds)?;
            let info = ctrl.bring_up(&sim, &mut list, &mut dev, &mut tasks).await?;
            services(&sim, &ctrl, &mut list, &mut dev, &info).await?;
        }
        if k == u64::MAX {
            check(&sim.records());
        }
        Ok::<(), ufs::Error>(())
    });
    let r =
        r.unwrap_or_else(|| panic!("ufs: bring-up with the device gone after {k} accesses hung"));
    let logs = sim
        .logs()
        .into_iter()
        .map(|(l, m)| format!("{l:?} {m}"))
        .collect();
    (r, removal.accesses(), removal.lost_reads(), logs)
}

fn sweep(mcq: bool) {
    let (r, clean, lost, _) = removed_after(u64::MAX, mcq);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    eprintln!("host removal mcq={mcq} {clean} accesses");
    assert!(clean > 20, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost, logs) = removed_after(k, mcq);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "ufs: gone after {k} of {clean} accesses (mcq {mcq}): {e:?}\n{logs:#?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "ufs: gone after {k} of {clean} accesses (mcq {mcq}), {lost} reads of all ones, and Ok\n{logs:#?}"
            ),
        }
    }
}

#[test]
fn surprise_removal_during_legacy_bring_up_and_services() {
    sweep(false);
}

#[test]
fn surprise_removal_during_mcq_bring_up_and_services() {
    sweep(true);
}

#[test]
fn qmp_and_qunipro_start_io_scale_reset_and_stop() {
    use ufs::qcom::Rates;
    use ufs_model::qcom::{ModelConfig as Model, QcomModel};
    let m = Model::default();
    let cfg = qcom_cfg(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut c = qunipro(&s, cfg);
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    round_trip(&s, &mut list);
    s.run(c.scale_clocks(
        &s,
        Rates {
            core: 60_000_000,
            unipro: 37_500_000,
        },
    ))
    .unwrap();
    s.run(c.scale_clocks(&s, cfg.rates)).unwrap();
    c.force_reset();
    let out = s
        .run(c.err_handler(&s, &mut list, &mut dev, &mut tasks, &mut |_| {}))
        .unwrap();
    assert_eq!(out.recovered, ufs::Recovered::Reset);
    assert_eq!(s.with_device(|m, _| m.starts()), 2);
    round_trip(&s, &mut list);
    s.run(c.lu_reset(&s, &mut tasks, 0)).unwrap();
    s.run(c.power_off(&s)).unwrap();
    assert!(s.with_device(|m, _| m.gates().is_empty()));
    check(&s.records());
}

async fn power_cycles<T: sim::Device, M: hw::Mmio, P: ufs::pm::Embedded<Sim<T>>, TM: hw::Mmio>(
    s: &Sim<T>,
    host: &mut Controller<M, P>,
    list: &mut TransferList<M, sim::SimDma<T>>,
    dev: &mut ufs::DevCmdSlot<sim::SimDma<T>>,
    tasks: &mut TaskList<TM, sim::SimDma<T>>,
    info: &mut ufs::DeviceInfo,
) -> ufs::Result<()> {
    use ufs::pm::{Ports, Session, Target};
    let mut service = ufs::service::Slot::new(alloc(s, 512));
    let booster = host
        .maintenance(s, dev, list, info)?
        .write_booster()
        .await?;
    let runtime = Target::Sleep {
        background: Some(ufs::maintenance::Background::default()),
        booster,
    };
    for target in [runtime, Target::PowerDown] {
        let mut pm = Session::new(
            Ports {
                host,
                list,
                dev,
                tasks,
                service: &mut service,
                info,
            },
            target,
            &[0],
        )?;
        pm.suspend(s).await?;
        pm.resume(s).await?;
    }
    Ok(())
}

fn sweep_platform(mut bring_up: impl FnMut(u64) -> (ufs::Result<()>, u64, u64)) {
    let (r, n, lost) = bring_up(u64::MAX);
    r.unwrap();
    assert_eq!(lost, 0);
    assert!(n > 100);
    eprintln!("platform removal {n} accesses");
    for k in 0..n {
        let (r, _, lost) = bring_up(k);
        match r {
            Err(e) => assert_eq!(e, ufs::Error::Gone, "after {k}/{n} accesses"),
            Ok(()) => assert_eq!(lost, 0, "after {k}/{n} accesses"),
        }
    }
}

#[test]
fn surprise_removal_during_qunipro_and_qmp_bring_up_and_services() {
    use hw::Mmio;
    use qcom_ice as ice;
    use ufs_model::qcom::{ICE, ModelConfig as Model, PHY, QcomModel};
    sweep_platform(|k| {
        let mut m = Model {
            ice: Some(qcom_ice_model::ModelConfig::default()),
            ..Model::default()
        };
        service_config(&mut m.host);
        let cfg = qcom_cfg(&m);
        let s = Sim::new(QcomModel::new(m), DMA_BASE);
        s.with_device(|m, _| provision(m.host_mut()));
        let lost = Removal::after(k);
        let regs = Faulty::new(s.mmio(), &lost);
        let result = s
            .run_within(HANG, async {
                let engine = ice::Engine::new(regs.window(ICE), ice::Config::LINUX);
                let mut c = Controller::new_qcom_with_ice(
                    &regs,
                    regs.window(PHY),
                    engine,
                    QcomModel::provider(&s),
                    cfg,
                )?;
                c.set_runtime_phy(ufs::qcom::RuntimePhy::CollapseKeepPad)?;
                let mut dev = c.dev_cmd_slot(s.alloc(Dev::BYTES, 128))?;
                let mut tasks = TaskList::new(
                    c.nutmrs(),
                    c.quirks(),
                    &regs,
                    s.alloc(utmrl_bytes(c.nutmrs()), 1024),
                )?;
                let lc = c.list_config(2)?;
                let mut list = TransferList::new(
                    lc,
                    &regs,
                    s.alloc(lc.utrl_bytes(), 1024),
                    s.alloc(lc.ucd_bytes(), 128),
                )?;
                let mut info = c.bring_up(&s, &mut list, &mut dev, &mut tasks).await?;
                services(&s, &c, &mut list, &mut dev, &info).await?;
                power_cycles(&s, &mut c, &mut list, &mut dev, &mut tasks, &mut info).await?;
                if k == u64::MAX {
                    check(&s.records());
                }
                Ok(())
            })
            .expect("bounded QUniPro startup");
        (result, lost.accesses(), lost.lost_reads())
    });
}

#[test]
fn exynos_legacy_and_fixed_lists_across_hibern8_and_recovery() {
    use ufs::exynos::fmp::Context;
    use ufs_model::exynos::{ExynosModel, ModelConfig as Model};

    for fixed_prdt in [true, false] {
        let m = Model {
            fixed_prdt,
            kdn: true,
            ..Model::default()
        };
        let cfg = exynos_cfg(&m);
        let s = Sim::new(ExynosModel::new(m), DMA_BASE);
        let mut c = exynos(&s, cfg);
        let mut list = make_list(&s, &c);
        let mut dev = make_dev(&s, &c);
        let mut tasks = exynos_tasks(&s, &c);
        s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        round_trip(&s, &mut list);
        let left = alloc(&s, 4096);
        let right = alloc(&s, 4096);
        let tag = list.reserve().unwrap();
        let crypt = Context {
            slot: 3,
            dun: 0x1234_5678_90ab_cdef,
        };
        list.issue_kdn(
            &s,
            tag,
            0,
            &Command::read10(2, 2, false, 4096),
            &[seg(&left), seg(&right)],
            crypt,
        )
        .unwrap();
        assert!(
            wait_tag(&s, &mut list, tag, ms(1))
                .unwrap()
                .outcome(c.quirks())
                .is_good()
        );
        left.sync_for_cpu(0, left.len());
        right.sync_for_cpu(0, right.len());
        let want = s.with_device(|m, _| m.host().lu0()[8192..16384].to_vec());
        assert_eq!([read_all(&left), read_all(&right)].concat(), want);
        s.with_device(|m, _| {
            assert_eq!(
                m.crypto(),
                &[
                    crypt,
                    Context {
                        dun: crypt.dun + 1,
                        ..crypt
                    }
                ]
            );
        });
        s.run(c.hibern8_enter(&s)).unwrap();
        s.run(c.hibern8_exit(&s)).unwrap();
        s.run(c.lu_reset(&s, &mut tasks, 0)).unwrap();
        c.force_reset();
        let recovered = s
            .run(c.err_handler(&s, &mut list, &mut dev, &mut tasks, &mut |_| {}))
            .unwrap();
        assert_eq!(recovered.recovered, ufs::Recovered::Reset);
        assert_eq!(s.with_device(|m, _| m.calibrations()), 2);
        round_trip(&s, &mut list);
        s.run(c.power_off(&s)).unwrap();
        assert!(!s.with_device(|m, _| m.phy_powered()));
        check(&s.records());
    }
}

#[test]
fn surprise_removal_during_exynos_bring_up_and_services() {
    use hw::Mmio;
    use ufs_model::exynos::{ExynosModel, HCI, ModelConfig as Model, PMA, UNIPRO};
    sweep_platform(|k| {
        let mut m = Model {
            kdn: true,
            ..Model::default()
        };
        service_config(&mut m.host);
        let mut cfg = exynos_cfg(&m);
        cfg.host.board.write_booster = true;
        let s = Sim::new(ExynosModel::new(m), DMA_BASE);
        s.with_device(|m, _| provision(m.host_mut()));
        let lost = Removal::after(k);
        let regs = Faulty::new(s.mmio(), &lost);
        let result = s
            .run_within(HANG, async {
                let windows = ufs::exynos::Windows {
                    hci: regs.window(HCI),
                    unipro: regs.window(UNIPRO),
                    pma: regs.window(PMA),
                };
                let mut c = Controller::new_exynos(&regs, windows, ExynosModel::provider(&s), cfg)?;
                let mut dev = c.dev_cmd_slot(s.alloc(Dev::BYTES, 128))?;
                let mut tasks = TaskList::new_exynos(
                    c.nutmrs(),
                    c.quirks(),
                    regs.window(0),
                    regs.window(HCI),
                    s.alloc(utmrl_bytes(c.nutmrs()), 1024),
                )?;
                let lc = c.list_config(2)?;
                let mut list = TransferList::new(
                    lc,
                    &regs,
                    s.alloc(lc.utrl_bytes(), 1024),
                    s.alloc(lc.ucd_bytes(), 128),
                )?;
                let mut info = c.bring_up(&s, &mut list, &mut dev, &mut tasks).await?;
                services(&s, &c, &mut list, &mut dev, &info).await?;
                power_cycles(&s, &mut c, &mut list, &mut dev, &mut tasks, &mut info).await?;
                if k == u64::MAX {
                    check(&s.records());
                }
                Ok(())
            })
            .expect("bounded Exynos startup");
        (result, lost.accesses(), lost.lost_reads())
    });
}

#[test]
fn ice_restores_slots_for_every_reset_and_reuses_tags_without_stale_crypto() {
    use qcom_ice::{Context, State};
    use qcom_ice_model as ice;
    use ufs::qcom::Action;
    use ufs_model::qcom::{IceRequest, ModelConfig as Model, QcomModel};
    let m = Model {
        ice: Some(ice::ModelConfig::default()),
        ..Model::default()
    };
    let cfg = qcom_cfg(&m);
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let mut c = with_ice(&s, cfg).unwrap();
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    let profile = c.platform().profile().unwrap();
    assert_eq!(profile.slots(), 16);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    assert_eq!(c.platform().ice().unwrap().state(), State::Ready);
    let crypt = Context {
        slot: 7,
        data_unit: 4096,
        dun: 0x8877_6655_4433_2211,
    };
    let mut out = alloc(&s, 8192);
    fill(&mut out, 19);
    out.sync_for_device(0, out.len());
    let tag = list.reserve().unwrap();
    list.issue_ice(
        &s,
        tag,
        0,
        &Command::write10(4, 2, false, 4096),
        &[seg(&out)],
        crypt,
    )
    .unwrap();
    assert!(
        wait_tag(&s, &mut list, tag, ms(1))
            .unwrap()
            .outcome(c.quirks())
            .is_good()
    );
    c.force_reset();
    let recovery = s
        .run(c.err_handler(&s, &mut list, &mut dev, &mut tasks, &mut |_| {}))
        .unwrap();
    assert_eq!(recovery.recovered, ufs::Recovered::Reset);
    let first = alloc(&s, 4096);
    let second = alloc(&s, 4096);
    let tag = list.reserve().unwrap();
    list.issue_ice(
        &s,
        tag,
        0,
        &Command::read10(4, 2, false, 4096),
        &[seg(&first), seg(&second)],
        crypt,
    )
    .unwrap();
    assert!(
        wait_tag(&s, &mut list, tag, ms(1))
            .unwrap()
            .outcome(c.quirks())
            .is_good()
    );
    first.sync_for_cpu(0, 4096);
    second.sync_for_cpu(0, 4096);
    out.sync_for_cpu(0, out.len());
    assert_eq!(
        [read_all(&first), read_all(&second)].concat(),
        read_all(&out)
    );
    round_trip(&s, &mut list);
    s.run(c.power_off(&s)).unwrap();
    assert_eq!(c.platform().ice().unwrap().state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(
            m.encrypted(),
            &[IceRequest {
                slot: crypt.slot,
                dun: crypt.dun
            }; 2]
        );
        let events: Vec<_> = m
            .actions()
            .iter()
            .filter_map(|(_, op)| match op {
                Action::Ice(p) => Some(*p),
                _ => None,
            })
            .collect();
        assert_eq!(events, [Some(profile), Some(profile), None]);
    });
    check(&s.records());
}
