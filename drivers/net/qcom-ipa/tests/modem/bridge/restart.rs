//! First endpoint-delay workaround during modem pre- and post-shutdown.
//! linux: ipa.c, ipa3_q6_{pre,post}_shutdown_cleanup and ipa_uc_wdi.c.
use super::{commands, down, enable, link, peer, pending, pipes, stop, up, wifi};
use hw::Mmio;
use qcom_gsi::{Remote, RemoteOp, Slot};
use qcom_ipa::{
    Buffer, Delay, Fault, Invalid,
    external::External,
    modem::recovery::{Phase, Recovery, Restart},
    regs::{
        ENDP_INIT_CTRL, ENDP_INIT_CTRL_SCND, ENDP_INIT_HOL_BLOCK_EN, ENDP_INIT_HOL_BLOCK_TIMER,
        ENDP_STATUS, STRIDE,
    },
};
use qcom_ipa_model::{
    Fault as Inject,
    fixture::{self as f, DOWN, EE, REMOTE_RX, REMOTE_TX, UP},
};

#[test]
fn halt_both_remote_directions_preserve_their_timer_and_restart_usb_held() {
    let pipes = pipes();
    let s = f::system(&pipes);
    let mut cfg = f::config(&pipes);
    cfg.delay = Delay::UsbFlow;
    let (mut c, mut g) = f::boot_with(&s, cfg);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut tx = External::new(&c, UP, link(pipes[2]), peer(true)).unwrap();
    let mut rx = External::new(&c, DOWN, link(pipes[3]), peer(false)).unwrap();
    for ext in [&mut tx, &mut rx] {
        s.run(ext.connect(&s, &c, &mut g)).unwrap();
        s.run(ext.start(&s, &c, &mut g)).unwrap();
    }
    // A GPI-only retention plan cannot strand active external channels.
    let mut groups = [lan.queue_mut().group(), cmd.queue_mut().group()];
    assert_eq!(
        s.run(c.suspend(&s, &mut g, &mut groups)),
        Err(Invalid::Gsi(qcom_gsi::Invalid::State).into())
    );
    let en = ENDP_INIT_HOL_BLOCK_EN.at(REMOTE_RX as usize, STRIDE);
    let timer = ENDP_INIT_HOL_BLOCK_TIMER.at(REMOTE_RX as usize, STRIDE);
    let plan = Restart {
        managed: 1 << UP,
        close: 1 << DOWN,
        ..Restart::new(EE, 873)
    };
    let ctl = ENDP_INIT_CTRL.at(REMOTE_TX as usize, STRIDE);
    s.with_device(|m, _| {
        m.set(timer, 0x113);
        m.set(ctl, 2);
        m.set(up(ENDP_STATUS), 0x45);
    });
    let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, plan).unwrap();
    pending(recovery.finish(&s, |_| {}));
    assert_eq!(recovery.phase(), Phase::Halt);
    assert_eq!(s.mmio().read(down(ENDP_INIT_HOL_BLOCK_TIMER)), 0);
    assert_eq!(s.mmio().read(timer), 0x113);
    assert_eq!(s.mmio().read(en), 1);
    s.run(recovery.finish(&s, |_| {})).unwrap();
    assert_eq!(s.mmio().read(up(ENDP_STATUS)), 0);
    s.run(tx.stop(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(ctl), 2);
    // Simulate lost HOLB enables during shutdown. The AP only owns the USB timer.
    s.with_device(|m, _| {
        m.set(en, 0);
        m.set(down(ENDP_INIT_HOL_BLOCK_EN), 0);
    });
    for (ee, mask) in [
        (0, plan.close),
        (3, 0),
        (EE, 1 << UP),
        (EE, 1 << REMOTE_RX),
        (EE, 1 << f::COAL),
    ] {
        assert_eq!(c.rearm_modem(ee, mask), Err(Invalid::Target.into()));
    }
    assert_eq!(s.mmio().read(en), 0);
    let usb_timer = down(ENDP_INIT_HOL_BLOCK_TIMER);
    s.with_device(|m, _| m.inject(Inject::Discard(usb_timer)));
    assert_eq!(
        c.rearm_modem(EE, plan.close),
        Err(Fault::Endpoint(usb_timer.offset).into())
    );
    c.rearm_modem(EE, plan.close).unwrap();
    assert_eq!(s.mmio().read(timer), 0x113);
    assert_eq!(s.mmio().read(en), 1);
    assert_eq!(s.mmio().read(usb_timer), 0x11f);
    assert_eq!(s.mmio().read(down(ENDP_INIT_HOL_BLOCK_EN)), 1);
    s.run(tx.start(&s, &c, &mut g)).unwrap();
    let held = enable().encode().unwrap();
    assert_eq!(
        commands(&s),
        [
            held,
            Remote::new(EE, pipes[5].channel, RemoteOp::Halt)
                .encode()
                .unwrap(),
            Remote::new(EE, pipes[6].channel, RemoteOp::Halt)
                .encode()
                .unwrap(),
            held,
        ]
    );
    assert!(g.flow_controlled(pipes[2].channel).unwrap());
    for ext in [&mut tx, &mut rx] {
        s.run(ext.stop(&s, &c, &mut g)).unwrap();
        s.run(ext.release(&s, &mut g)).unwrap();
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn local_wdi2_skips_endpoint_delay_releases_secondary_and_restores_drop_setting() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let mut cfg = f::config(&pipes);
    cfg.delay = Delay::UsbFlow;
    let (mut c, mut g) = f::boot_with(&s, cfg);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut tx = External::new(&c, UP, link(pipes[2]), wifi(true)).unwrap();
    let mut rx = External::new(&c, DOWN, link(pipes[3]), wifi(false)).unwrap();
    let secondary = up(ENDP_INIT_CTRL_SCND);
    let delay = up(ENDP_INIT_CTRL);
    let en = down(ENDP_INIT_HOL_BLOCK_EN);
    s.with_device(|m, _| {
        m.set(secondary, 2);
        m.set(delay, 2);
        m.writes.clear();
    });
    s.run(tx.connect(&s, &c, &mut g)).unwrap();
    s.run(rx.connect(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(down(ENDP_INIT_HOL_BLOCK_TIMER)), 0x11f);
    assert_eq!(s.mmio().read(en), 1);
    s.run(tx.start(&s, &c, &mut g)).unwrap();
    s.run(rx.start(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(en), 0);
    assert_eq!(s.mmio().read(secondary), 2);
    assert_eq!(c.delay(UP, true), Err(Invalid::Direction.into()));
    s.run(tx.offline(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(secondary), 0);
    assert_eq!(commands(&s), Vec::<u32>::new());
    s.with_device(|m, _| assert!(!m.writes.iter().any(|(r, _)| *r == delay.offset)));
    s.run(rx.stop(&s, &c, &mut g)).unwrap();
    for ext in [&mut tx, &mut rx] {
        s.run(ext.release(&s, &mut g)).unwrap();
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
