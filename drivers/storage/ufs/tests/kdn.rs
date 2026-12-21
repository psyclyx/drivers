//! Exynos FMP with secure monitor, system controller, real KDN service
//! transport and managed encrypted transfer slots.
mod common;
use common::*;
use google_gsa::{Config as MailboxConfig, Controller as Mailbox};
use google_gsa_model::{Fault as Inject, Gsa};
use gsa::kdn::{Service, Slot, Update, Wrapped};
use hw::{Kind, Window, exec::step};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smccc_model::Model as Secure;
use ufs::{
    Controller, DevCmdSlot, Error, Fault, IssueError, Queue, TaskList, TransferList, Transport,
    exynos::{
        Action, Windows,
        fmp::{Context, Provider},
    },
};
use ufs_model::exynos::{self as model, ExynosModel, Kdn};
type Keys = Kdn<Mailbox<SimMmio<Gsa>, SimDma<Gsa>>>;
type Rails = Box<dyn FnMut(Action) -> ufs::Result<()>>;
type Resources = Provider<Sim<Gsa>, Keys, Secure, syscon::Direct<Window<EM>>, Rails>;
type Host = ECtrl<Resources>;

struct Rig {
    s: ESim,
    g: Sim<Gsa>,
    c: Host,
    list: TransferList<EM, ED>,
    dev: DevCmdSlot<ED>,
    tasks: TaskList<Window<EM>, ED>,
}

impl Rig {
    fn new(status: &[u64]) -> Self {
        let cfg = model::ModelConfig {
            kdn: true,
            ..model::ModelConfig::default()
        };
        let host = exynos_cfg(&cfg);
        let s = Sim::new(ExynosModel::new(cfg), DMA_BASE);
        let map = |off| Window::new(s.mmio(), off);
        let windows = Windows {
            hci: map(model::HCI),
            unipro: map(model::UNIPRO),
            pma: map(model::PMA),
        };
        let g = Sim::new(Gsa::default(), hw::BusAddr(0x4_2000_0000));
        // Retain the real polling cadence. A synthetic stall only
        // needs a few dozen polls before the late-reply path.
        let mut cfg = MailboxConfig::LINUX;
        cfg.reply = cfg.reply.with_limit(ms(2));
        let mut client = Mailbox::new(g.mmio(), g.alloc(4096, 4096), cfg).unwrap();
        client.start(&g).unwrap();
        let keys = Kdn::new(&s, client);
        let mut smc = Secure::default();
        for &st in status {
            smc.status(st);
        }
        let sys = syscon::Direct::new(map(model::HSI2), 4096);
        let rails: Rails = Box::new(ExynosModel::provider(&s));
        let provider = Provider::new(g.clone(), keys, smc, sys, rails);
        let c = Controller::new_exynos(s.mmio(), windows, provider, host).unwrap();
        Self {
            list: make_list(&s, &c),
            dev: make_dev(&s, &c),
            tasks: exynos_tasks(&s, &c),
            s,
            g,
            c,
        }
    }
    fn up(&mut self) -> ufs::DeviceInfo {
        self.s
            .run(
                self.c
                    .bring_up(&self.s, &mut self.list, &mut self.dev, &mut self.tasks),
            )
            .unwrap()
    }
    fn down(&mut self) {
        self.s.run(self.c.power_off(&self.s)).unwrap();
        assert!(self.list.on_stop().is_empty());
        self.g.with_device(|d, _| d.keys.host_reset());
    }
    fn acquire(&mut self) {
        self.g
            .run(self.c.fmp_provider().keys().service().acquire(&self.g))
            .unwrap();
    }
    fn update(&mut self, op: Update<'_>) -> ufs::Result<()> {
        self.g.run(
            self.list
                .update_kdn(&self.g, self.c.fmp_provider().keys(), op),
        )
    }
    fn read(&mut self, slot: u8) -> Result<(), IssueError> {
        let tag = self.list.reserve().unwrap();
        let data = alloc(&self.s, 4096);
        let cmd = scsi::Command::read10(0, 1, false, 4096);
        let result = self.list.issue_kdn(
            &self.s,
            tag,
            0,
            &cmd,
            &[seg(&data)],
            Context {
                slot,
                dun: u64::MAX,
            },
        );
        if result.is_ok() {
            let done = wait_tag(&self.s, &mut self.list, tag, ms(1)).unwrap();
            assert!(done.outcome(self.c.quirks()).is_good());
        } else {
            assert_eq!(self.list.in_flight(), 0);
            self.list.release(tag);
        }
        result
    }
}

fn slot() -> Slot {
    Slot::new(14).unwrap()
}
fn install() -> Update<'static> {
    Update::Program(slot(), Wrapped::new(&[0x2a; 84]).unwrap())
}

#[test]
fn install_restore_resume_and_evict() {
    let mut w = Rig::new(&[0; 4]);
    w.up();
    w.acquire();
    w.list.invalidate_kdn().unwrap();
    assert_eq!(w.read(14), Err(IssueError::Crypto));
    w.update(install()).unwrap();
    assert_eq!(w.read(3), Err(IssueError::Crypto));
    w.read(14).unwrap();
    w.down();
    w.g.with_device(|d, _| assert_eq!(d.keys.live, 0));
    w.up();
    w.g.with_device(|d, _| assert_eq!(d.keys.live, 1 << 14));
    w.read(14).unwrap();
    w.update(Update::Evict(slot())).unwrap();
    assert_eq!(w.read(14), Err(IssueError::Crypto));
    let keys = w.c.fmp_provider().keys();
    w.g.run(keys.service().release(&w.g)).unwrap();
    w.down();
    w.s.with_device(|m, _| {
        assert_eq!(
            m.crypto(),
            &[Context {
                slot: 14,
                dun: u64::MAX
            }; 2]
        );
    });
    w.g.with_device(|d, _| {
        assert_eq!(d.keys.retained, 0);
        assert_eq!(
            d.log.iter().map(|e| e.0).collect::<Vec<_>>(),
            [75, 74, 150, 73, 74, 73, 151]
        );
    });
    let (_, _, monitor, _, _) = w.c.into_parts().1.into_parts().1.into_parts();
    assert_eq!(
        monitor.calls,
        [
            [0xc200_1810, 0, 0, 3, 0, 0, 0, 0],
            [0xc200_1850, 0, 0, 0, 0, 0, 0, 0],
            [0xc200_1810, 0, 0, 3, 0, 0, 0, 0],
            [0xc200_1860, 0, 0, 0, 0, 0, 0, 0],
        ]
    );
}

#[test]
fn power_loss_needs_acknowledged_restore_before_encrypted_io() {
    let mut w = Rig::new(&[0; 4]);
    let mut info = w.up();
    w.acquire();
    w.update(install()).unwrap();
    w.read(14).unwrap();
    let mut service = ufs::service::Slot::new(alloc(&w.s, 512));
    let ports = ufs::pm::Ports {
        host: &mut w.c,
        list: &mut w.list,
        tasks: &mut w.tasks,
        dev: &mut w.dev,
        service: &mut service,
        info: &mut info,
    };
    let mut cycle = ufs::pm::Session::new(ports, ufs::pm::Target::PowerDown, &[0]).unwrap();
    w.s.run(cycle.suspend(&w.s)).unwrap();
    w.g.with_device(|d, _| {
        d.keys.host_reset();
        d.fault = Some(Inject::Reject(1));
    });
    assert_eq!(
        w.s.run(cycle.resume(&w.s)),
        Err(Fault::KeyService(Kind::Device).into())
    );
    assert_eq!(cycle.phase(), ufs::pm::Phase::Reset);
    assert_eq!(w.g.with_device(|d, _| d.keys.live), 0);
    w.s.run(cycle.recover(&w.s)).unwrap();
    assert_eq!(w.g.with_device(|d, _| d.keys.live), 1 << 14);
    w.read(14).unwrap();
    w.update(Update::Evict(slot())).unwrap();
    w.g.run(w.c.fmp_provider().keys().service().release(&w.g))
        .unwrap();
    w.down();
}

#[test]
fn wrong_mode_or_monitor_failure_keeps_host_offline() {
    for (value, error) in [
        (0, Fault::KdnMode(0).into()),
        (7, Fault::KdnMode(7).into()),
        (u32::MAX, Error::Gone),
    ] {
        let mut w = Rig::new(&[0, 0]);
        w.s.with_device(|d, _| d.set_kdn_status(Some(value)));
        assert_eq!(w.s.run(w.c.enable(&w.s)), Err(error));
        w.s.with_device(|d, _| assert!(!d.phy_powered()));
        assert!(!w.list.is_running());
    }
    for (status, function) in [(&[7][..], 0xc200_1810), (&[0, 7][..], 0xc200_1850)] {
        let mut w = Rig::new(status);
        assert_eq!(
            w.s.run(w.c.enable(&w.s)),
            Err(Fault::Fmp {
                function,
                status: 7
            }
            .into())
        );
        w.s.with_device(|d, _| assert!(!d.phy_powered()));
        assert!(!w.list.is_running());
    }
    let mut w = Rig::new(&[0, 0]);
    w.g.with_device(|d, _| d.fault = Some(Inject::Reject(1)));
    assert_eq!(
        w.s.run(w.c.enable(&w.s)),
        Err(Fault::KeyService(Kind::Device).into())
    );
    assert!(!w.list.is_running());
    w.up();
}

#[test]
fn cancelled_key_program_and_failed_eviction_hold_dispatch() {
    let mut w = Rig::new(&[0, 0]);
    w.up();
    w.acquire();
    w.g.with_device(|d, _| d.fault = Some(Inject::Stall));
    {
        let mut f = core::pin::pin!(
            w.list
                .update_kdn(&w.g, w.c.fmp_provider().keys(), install())
        );
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(w.list.kdn_pending(), Some(slot()));
    assert_eq!(w.read(14), Err(IssueError::Crypto));
    let tag = w.list.reserve().unwrap();
    let cmd = scsi::Command::test_unit_ready();
    assert_eq!(
        w.list.issue(&w.s, tag, 0, &cmd, false, &[]),
        Err(IssueError::Crypto)
    );
    w.list.release(tag);
    assert_eq!(w.update(install()), Err(Fault::Busy.into()));
    w.g.with_device(|d, _| d.complete());
    w.g.run(w.c.fmp_provider().keys().finish_kdn(&w.g)).unwrap();
    assert_eq!(
        w.update(Update::Evict(Slot::new(1).unwrap())),
        Err(Fault::Busy.into())
    );
    assert_eq!(w.read(14), Err(IssueError::Crypto));
    w.update(install()).unwrap();
    w.read(14).unwrap();
    w.g.with_device(|d, _| d.fault = Some(Inject::Reject(3)));
    assert_eq!(
        w.update(Update::Evict(slot())),
        Err(Fault::KeyService(Kind::Device).into())
    );
    assert_eq!(w.list.kdn_pending(), Some(slot()));
    w.update(Update::Evict(slot())).unwrap();
    assert_eq!(w.list.kdn_pending(), None);
    assert_eq!(w.read(14), Err(IssueError::Crypto));
}

#[test]
fn update_must_wait_for_unencrypted_io_too() {
    let mut w = Rig::new(&[0, 0]);
    w.up();
    w.acquire();
    let tag = w.list.reserve().unwrap();
    w.list
        .issue(&w.s, tag, 0, &scsi::Command::test_unit_ready(), false, &[])
        .unwrap();
    assert_eq!(w.update(install()), Err(Fault::Busy.into()));
    assert_eq!(w.list.invalidate_kdn(), Err(Fault::Busy.into()));
    assert_eq!(w.list.kdn_pending(), None);
    assert!(
        wait_tag(&w.s, &mut w.list, tag, ms(1))
            .unwrap()
            .outcome(w.c.quirks())
            .is_good()
    );
    w.update(install()).unwrap();
    w.g.with_device(|d, _| assert_eq!(d.log.iter().filter(|x| x.0 == 73).count(), 1));
}

#[test]
fn futures() {
    use hw::{
        NopHal,
        dma::HostDma,
        testing::{PresetMmio, ZeroMmio},
    };
    use ufs::exynos::Resources as _;
    fn check(f: &(impl Future + Send), name: &str) {
        println!("{name} {} bytes", size_of_val(f));
    }
    let h = NopHal;
    let mail = Mailbox::new(
        ZeroMmio,
        HostDma::new([0; 128], DMA_BASE),
        MailboxConfig::LINUX,
    )
    .unwrap();
    let mut r = Provider::new(
        NopHal,
        mail,
        Secure::default(),
        syscon::Direct::new(ZeroMmio, 4096),
        |_| Ok(()),
    )
    .with_iocc(ufs::exynos::Iocc::new(model::IOCC, 0x30, 0x30).unwrap());
    let regs = PresetMmio(&[(0, 0x0007_001f)]);
    let windows = Windows {
        hci: ZeroMmio,
        unipro: ZeroMmio,
        pma: ZeroMmio,
    };
    let cfg = exynos_cfg(&model::ModelConfig {
        kdn: true,
        ..model::ModelConfig::default()
    });
    let host = Controller::new_exynos(regs, windows, |_| Ok(()), cfg).unwrap();
    let l = host.list_config(8).unwrap();
    let buf = |n| HostDma::new(vec![0; n], DMA_BASE);
    let mut list = TransferList::new(l, regs, buf(l.utrl_bytes()), buf(l.ucd_bytes())).unwrap();
    check(&r.apply(Action::Coherent(true)), "iocc");
    check(&r.apply(Action::ConfigureKdn), "initialize");
    check(&r.apply(Action::RestoreSlots), "restore");
    check(&list.update_kdn(&h, r.keys(), install()), "program");
}

#[test]
fn cancelled_mode_request_and_recovery_are_drained_before_power_off() {
    let mut w = Rig::new(&[0, 0]);
    w.g.with_device(|d, _| d.fault = Some(Inject::Stall));
    {
        let mut f = core::pin::pin!(w.c.enable(&w.s));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(
        w.c.platform().pending_resource(),
        Some(Action::ConfigureKdn)
    );
    {
        let mut f = core::pin::pin!(w.c.recover_resources(&w.s));
        assert!(step(f.as_mut()).is_pending());
    }
    assert!(w.s.with_device(|m, _| m.phy_powered()));
    assert_eq!(
        w.c.platform().pending_resource(),
        Some(Action::ConfigureKdn)
    );
    w.g.with_device(|d, _| d.complete());
    w.s.run(w.c.power_off(&w.s)).unwrap();
    assert_eq!(w.c.platform().pending_resource(), None);
    assert!(!w.s.with_device(|m, _| m.phy_powered()));
    assert!(!w.c.fmp_provider().keys().kdn_pending());
    assert_eq!(w.g.with_device(|m, _| m.log.len()), 1);
    w.up();
}

#[test]
fn timeout_keeps_the_exchange_and_phy_owned_until_the_late_reply() {
    let mut w = Rig::new(&[0, 0]);
    w.g.with_device(|d, _| d.fault = Some(Inject::Stall));
    // The first external setup precedes any host MMIO settling delay.
    assert_eq!(
        w.g.run(w.c.enable(&w.s)),
        Err(Fault::KeyService(Kind::Timeout).into())
    );
    assert_eq!(
        w.c.platform().pending_resource(),
        Some(Action::ConfigureKdn)
    );
    assert!(w.s.with_device(|m, _| m.phy_powered()));
    assert_eq!(
        w.g.run(w.c.recover_resources(&w.s)),
        Err(Fault::KeyService(Kind::Timeout).into())
    );
    w.g.with_device(|d, _| d.complete());
    w.up();
    assert_eq!(w.c.platform().pending_resource(), None);
    assert!(!w.c.fmp_provider().keys().kdn_pending());
}

#[test]
fn dropped_restore_is_not_reissued_during_resource_recovery() {
    let mut w = Rig::new(&[0; 6]);
    w.up();
    w.down();
    w.g.with_device(|d, _| d.fault = Some(Inject::Stall));
    assert_eq!(w.s.run_within(ms(20), w.c.enable(&w.s)), None);
    assert_eq!(
        w.c.platform().pending_resource(),
        Some(Action::RestoreSlots)
    );
    let before = w.g.with_device(|d, _| d.log.len());
    w.g.with_device(|d, _| d.complete());
    w.s.run(w.c.recover_resources(&w.s)).unwrap();
    assert_eq!(w.g.with_device(|d, _| d.log.len()), before);
    assert_eq!(w.c.platform().pending_resource(), None);
    assert!(!w.c.fmp_provider().keys().kdn_pending());
    w.up();
}
