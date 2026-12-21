//! Reset, hardware checks, exception handling and fault recovery.
mod common;
use common::{deliver, pending, stop};
use hw::{Mmio, Window};
use ipa::{Ip, Table};
use qcom_gsi::{self as gsi, Slot};
use qcom_ipa::{
    Area, Buffer, Commands, Controller, Direction, Endpoint, Error, Fault, Invalid, State, Tuple,
    Tx, Unsupported, Wait,
    endpoint::{Aggregation, Deaggregation, Framing, Nat, Rx},
    regs::{self, Causes, STRIDE},
    uc,
};
use qcom_ipa_model::{
    Fault as Inject, GSI, Model, ModelConfig, RESERVED, SRAM,
    fixture::{self as f, CMD, COAL, DOWN, LAN, REMOTE_RX, REMOTE_TX, UP},
};
#[test]
fn controller_clock_table_and_endpoint_setup() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let d = c.detected().unwrap();
    assert_eq!((d.tx, d.rx, d.base, d.bytes), (255, 0xff00, 64, 8192));
    assert_eq!(c.state(), State::Prepared);
    assert!(c.uc_ready());
    assert_eq!(s.mmio().read(regs::QSB_MAX_WRITES), 0x38);
    assert_eq!(s.mmio().read(regs::QSB_MAX_READS), 0x1264_0029);
    assert_eq!(s.mmio().read(regs::TIMERS_XO_CLK_DIV_CFG), 0x8000_00bf);
    assert_eq!(s.mmio().read(regs::QTIME_TIMESTAMP_CFG), 0x18_0e8e);
    assert_eq!(
        s.mmio().read(regs::SRC_RSRC_GRP_01_RSRC_TYPE.at(4, 32)),
        0x0202_0202
    );
    assert_eq!(
        s.mmio().read(regs::DST_RSRC_GRP_23_RSRC_TYPE.at(1, 32)),
        0x303
    );
    let at = |r: hw::Reg<u32>, id: u8| s.mmio().read(r.at(id as usize, STRIDE));
    assert_eq!(at(regs::ENDP_INIT_MODE, CMD), 3 | (u32::from(LAN) << 4));
    assert_eq!(at(regs::ENDP_INIT_HDR_EXT, LAN), 2 << 10);
    assert_eq!(at(regs::ENDP_STATUS, LAN), 1);
    assert_eq!(at(regs::ENDP_STATUS, UP), 1 | (u32::from(REMOTE_RX) << 1));
    assert_eq!(at(regs::ENDP_INIT_CFG, UP), 10);
    assert_eq!(at(regs::ENDP_INIT_CFG, DOWN), 2);
    assert_eq!(at(regs::ENDP_INIT_HDR, UP), 0x48);
    assert_eq!(at(regs::ENDP_INIT_HDR_EXT, UP), 1);
    assert_eq!(at(regs::ENDP_INIT_HDR, DOWN), 0x28_00c8);
    assert_eq!(at(regs::ENDP_INIT_HDR_EXT, DOWN), 0xb);
    assert_eq!(at(regs::ENDP_INIT_HDR_METADATA_MASK, DOWN), 0xff00_0000);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    assert_eq!(c.state(), State::Ready);
    assert_eq!(cmd.capacity(), 1024);
    let ctx = c.local(Area::ModemContexts, 0, 32).unwrap();
    assert_eq!(s.mmio().read(regs::LOCAL_PKT_PROC_CNTXT), u32::from(ctx));
    s.with_device(|m, _| {
        assert!(
            m.sram[RESERVED + 0x400..RESERVED + 0x480]
                .iter()
                .all(|&v| v == 0)
        );
        assert!(
            m.sram[RESERVED + 0x500..RESERVED + 0x580]
                .iter()
                .all(|&v| v == 0)
        );
        for t in qcom_ipa::memory::TABLES {
            for hash in [true, false] {
                let indices: &[u8] = if matches!(t, Table::Filter(_)) {
                    &[UP, REMOTE_TX]
                } else {
                    &[0, 3, 7]
                };
                for &id in indices {
                    assert_eq!(m.pointer(t, hash, id), Some(cmd.empty()));
                }
            }
        }
    });
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.mmio().read(regs::ROUTE), 0x0112_0052);
    s.run(c.drain(&s, &mut cmd, &mut lan, 55, |_| unreachable!()))
        .unwrap();
    assert_eq!(c.draining(), None);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.detected(), None);
    assert!(lan.available(0));
}
#[test]
fn rejects_geometry_before_first_mutation() {
    let pipes = f::pipes();
    for (r, word, err) in [
        (regs::FLAVOR_0, 0, Error::from(Unsupported::Flavor)),
        (regs::FLAVOR_0, 0x081f_0101, Unsupported::Flavor.into()),
        (regs::SHARED_MEM_SIZE, 4, Invalid::Geometry.into()),
        (regs::IPA_VERSION, u32::MAX, Error::Gone),
    ] {
        let s = f::system(&pipes);
        s.with_device(|m, _| m.set(r, word));
        let mut c =
            Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
        assert_eq!(c.configure(&s), Err(err));
        assert_eq!(c.state(), State::New);
        s.with_device(|m, _| assert_eq!(m.writes.len(), 0));
    }
    let s = f::system(&pipes);
    let mut cfg = f::config(&pipes);
    cfg.revision = Some(15);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), cfg).unwrap();
    assert_eq!(c.configure(&s), Err(Unsupported::Version.into()));
}
#[test]
fn guards_and_reset() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let pos = c.local(Area::Plain(Table::Filter(Ip::V4)), 0, 1).unwrap() - 4;
    s.with_device(|m, _| m.sram[pos as usize] ^= 1);
    assert_eq!(c.check_guards(), Err(Fault::Guard(pos).into()));
    assert_eq!(c.shutdown(&s), Err(Fault::Guard(pos).into()));
    c.lost(&s);
    g.lost(&s);
    assert_eq!(c.state(), State::Lost);
    c.configure(&s).unwrap();
    c.check_guards().unwrap();
    assert!(!c.uc_ready());
    c.adopt_uc().unwrap();
    assert!(c.uc_ready());
    c.shutdown(&s).unwrap();
}
#[test]
fn tuple_updates_preserve_halves_and_producer_metadata() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (c, _) = f::boot(&s, &pipes);
    c.tuple(UP, Some(Tuple::SRC_IP | Tuple::PROTOCOL), None)
        .unwrap();
    c.tuple(UP, None, Some(Tuple::DST_IP)).unwrap();
    let r = regs::ENDP_FILTER_ROUTER_HSH_CFG.at(UP as usize, STRIDE);
    assert_eq!(s.mmio().read(r), 0x4_0022);
    c.tuple(UP, Some(Tuple::METADATA), None).unwrap();
    assert_eq!(s.mmio().read(r), 0x4_0040);
    assert_eq!(
        c.tuple(CMD, Some(Tuple::NONE), None),
        Err(Invalid::Table.into())
    );
    c.metadata(UP, 0x3a00_0000).unwrap();
    assert_eq!(
        s.mmio().read32(usize::from(c.metadata_offset(UP).unwrap())),
        0x3a00_0000
    );
    assert_eq!(c.metadata_offset(LAN), Err(Invalid::Direction.into()));
    c.delay(UP, true).unwrap();
    assert_eq!(
        s.mmio().read(regs::ENDP_INIT_CTRL.at(UP as usize, STRIDE)),
        2
    );
    c.delay(UP, false).unwrap();
    assert_eq!(
        s.mmio().read(regs::ENDP_INIT_CTRL.at(UP as usize, STRIDE)),
        0
    );
}
#[test]
fn receive_drop_and_aggregation_controls() {
    let mut pipes = f::pipes();
    let mut aggregation = Aggregation::receive(8192, Some(1600), 500).unwrap();
    aggregation.eof = true;
    aggregation.packets = 16;
    pipes[3].owner = qcom_ipa::Owner::Ap(Endpoint::new(
        0,
        Direction::Receive(Rx {
            drop: Some(4000),
            aggregation: Some(aggregation),
            ..Rx::BASIC
        }),
    ));
    let s = f::system(&pipes);
    let (c, _) = f::boot(&s, &pipes);
    let id = DOWN as usize;
    let en = regs::ENDP_INIT_HOL_BLOCK_EN.at(id, STRIDE);
    assert_eq!(
        s.mmio()
            .read(regs::ENDP_INIT_HOL_BLOCK_TIMER.at(id, STRIDE)),
        0x104
    );
    s.with_device(|m, _| {
        assert_eq!(
            m.writes
                .iter()
                .filter(|&&(off, v)| off == en.offset && v == 1)
                .count(),
            2
        );
    });
    let a = s.mmio().read(regs::ENDP_INIT_AGGR.at(id, STRIDE));
    assert_eq!(
        a,
        1 | (4 << 2) | (6 << 5) | (5 << 12) | (16 << 17) | (1 << 23)
    );
    c.drop_after(DOWN, None).unwrap();
    assert_eq!(s.mmio().read(en), 0);
    s.with_device(|m, _| {
        m.inject(Inject::StallClose(true));
        m.set(regs::STATE_AGGR_ACTIVE, 1 << id);
    });
    assert!(matches!(
        s.run(c.close(&s, 1 << id)),
        Err(Error::Timeout {
            waiting_for: Wait::Aggregate,
            ..
        })
    ));
    s.with_device(|m, _| m.inject(Inject::StallClose(false)));
    s.run(c.close(&s, 1 << id)).unwrap();
    assert_eq!(c.active(), Ok(0));
}
#[test]
fn rndis_deaggregation_and_nat() {
    let mut pipes = f::pipes();
    let op = Deaggregation {
        format: Framing::Rndis,
        bytes: 44,
        errors: true,
        location: Some(8),
        ignore_minimum: true,
        maximum: 1536,
    };
    pipes[2].owner = qcom_ipa::Owner::Ap(Endpoint::new(
        0,
        Direction::Transmit(Tx {
            nat: Nat::Source,
            deaggregation: Some(op),
            ..Tx::BASIC
        }),
    ));
    let s = f::system(&pipes);
    f::boot(&s, &pipes);
    let id = UP as usize;
    assert_eq!(s.mmio().read(regs::ENDP_INIT_AGGR.at(id, STRIDE)), 14);
    assert_eq!(
        s.mmio().read(regs::ENDP_INIT_DEAGGR.at(id, STRIDE)),
        0x0600_48ec
    );
    assert_eq!(s.mmio().read(regs::ENDP_INIT_NAT.at(id, STRIDE)), 1);
}
#[test]
fn activation_requires_live_firmware_and_command_storage() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let mut g = gsi::Controller::new(Window::new(s.mmio(), GSI), gsi::Config::LINUX);
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    c.configure(&s).unwrap();
    assert_eq!(c.handoff(&s, &g), Err(Invalid::State.into()));
    s.run(g.handoff(&s)).unwrap();
    c.handoff(&s, &g).unwrap();
    let mut slots = [Slot::new(); 16];
    let mut q = f::group(&s, s.mmio(), 1, [f::ring(&s, pipes[0], &mut slots)]);
    s.run(g.setup(&s, &mut q)).unwrap();
    s.run(g.start(&s, &mut q)).unwrap();
    let mut buffers = f::buffers(&s);
    buffers.data = s.alloc(64, 8);
    let mut cmd = Commands::new(q, buffers).unwrap();
    assert_eq!(
        s.run(c.initialize(&s, &mut cmd)),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(c.state(), State::Prepared);
    s.with_device(|m, _| assert_eq!(m.commands.len(), 0));
}
#[test]
fn irq_snapshots_capture_activity_and_firmware_events_before_fault() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    assert_eq!(c.interrupts(1 << CMD, 0), Err(Invalid::Direction.into()));
    c.interrupts(1 << DOWN, 1 << COAL).unwrap();
    s.with_device(|m, _| {
        m.event(2, 0x1234);
        m.activity(u32::MAX, u32::MAX);
        m.raise(Causes::RX);
    });
    assert!(s.irq_asserted());
    let irq = c.irq_handle().unwrap().take_irq(&s).unwrap();
    assert_eq!(irq.suspended, 1 << DOWN);
    assert_eq!(irq.dropped, 1 << COAL);
    assert!(matches!(
        c.on_irq(irq),
        Err(Error::Device(Fault::Control(_)))
    ));
    assert!(!s.irq_asserted());
    let got = c.notifications();
    assert_eq!(
        got.event,
        Some(uc::Event {
            opcode: 2,
            data: 0x1234
        })
    );
    assert_eq!(got.suspended, 1 << DOWN);
    assert_eq!(got.dropped, 1 << COAL);
    assert_eq!(c.notifications(), qcom_ipa::Notifications::default());
}
#[test]
fn interrupted_memory_setup_restarts_only_after_command_retirement() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut q = f::group(&s, s.mmio(), 1, [f::ring(&s, pipes[0], &mut slots)]);
    s.run(g.setup(&s, &mut q)).unwrap();
    s.run(g.start(&s, &mut q)).unwrap();
    let mut cmd = Commands::new(q, f::buffers(&s)).unwrap();
    s.with_device(|m, _| m.gsi.defer = true);
    pending(c.initialize(&s, &mut cmd));
    assert!(cmd.pending());
    assert_eq!(c.state(), State::Initializing);
    assert_eq!(s.run(c.initialize(&s, &mut cmd)), Err(Invalid::Busy.into()));
    assert!(matches!(
        s.run(cmd.finish(&s, c.config().timeouts.transfer)),
        Err(Error::Timeout { .. })
    ));
    deliver(&s, 0);
    s.with_device(|m, _| m.gsi.defer = false);
    assert!(cmd.poll(&s).unwrap());
    s.run(c.initialize(&s, &mut cmd)).unwrap();
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn hardware_profile_and_raw_accesses() {
    let pipes = f::pipes();
    let mut cfg = ModelConfig {
        version: 0x4_0b03,
        fill: 0x62,
        ..ModelConfig::default()
    };
    cfg.gsi.channels = 21;
    let s = sim::Sim::new(Model::with_config(&pipes, cfg), sim::DMA_BASE);
    let io = s.mmio();
    assert_eq!(io.read(regs::IPA_VERSION), cfg.version);
    assert_eq!(io.read8(SRAM), cfg.fill);
    let base = regs::QSB_MAX_WRITES.offset;
    io.write64(base, 0x1122_3344_5566_7788);
    io.write16(base + 2, 0x9988);
    assert_eq!(io.read8(base + 6), 0x22);
    assert_eq!(io.read64(base), 0x1122_3344_9988_7788);
    s.with_device(|m, _| {
        assert_eq!(m.config(), cfg);
        assert_eq!(m.gsi.config(), cfg.gsi);
        m.inject(Inject::Gsi(qcom_gsi_model::Fault::Stall(true)));
        assert!(m.gsi.stalled);
        m.vanish();
    });
    for offset in [base, SRAM, GSI] {
        assert_eq!(io.read32(offset), u32::MAX);
    }
}
