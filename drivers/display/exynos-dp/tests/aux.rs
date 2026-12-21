//! AUX chunking, defer, NACK, E-DDC and cancellation semantics.
mod common;
use common::*;
use exynos_dp::{Error, Fault, Invalid, Unsupported, Wait, regs as r};
use exynos_dp_model::{Fault as F, display};
use fb::Edid;
use hw::time::us;
use i2c::{Addr, BusError, ErrorKind, I2c, Msg, MsgFlags};

#[test]
fn chunks_include_valid_all_ones_and_dpcd_end() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut data = [0xff; 35];
    data[5] = 42;
    s.run(c.dpcd_write(&s, 0xf_ffdd, &data)).unwrap();
    let mut read = [0; 35];
    s.run(c.dpcd_read(&s, 0xf_ffdd, &mut read)).unwrap();
    assert_eq!(data, read);
    s.with_device(|m, _| {
        let q = m.sink().requests();
        assert_eq!(q.len(), 6);
        assert_eq!(q[2].address, 0xf_fffd);
        assert_eq!(q[2].data.len(), 3);
        assert_eq!(q[5].data, q[2].data);
    });
    s.clear_trace();
    assert_eq!(
        s.run(c.dpcd_write(&s, 0xf_ffde, &data)),
        Err(Invalid::Message.into())
    );
    assert_eq!(
        s.run(c.dpcd_read(&s, 0, &mut [])),
        Err(Invalid::Message.into())
    );
    assert_eq!(s.trace().len(), 0);
    clean(&s, &mut c);
}
#[test]
fn monitor_errors_observe_software_backoff() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| {
        m.inject(F::Reply(2));
        m.inject(F::Reply(4));
    });
    let start = s.now();
    let mut byte = [0];
    s.run(c.dpcd_read(&s, 0, &mut byte)).unwrap();
    assert_eq!(byte, [0x14]);
    assert!(s.now().since(start) >= us(1800));
    s.with_device(|m, _| m.inject(F::Nak(0x123)));
    let e = s.run(c.dpcd_read(&s, 0x123, &mut byte)).unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::NoAck);
    assert_eq!(s.with_device(|m, _| m.sink().requests().len()), 6);
    clean(&s, &mut c);
}
#[test]
fn stuck_aux_times_out_and_resets_before_clock_release() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(F::Stuck));
    let e = s.run(c.dpcd_write(&s, 0x400, &[1])).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::Aux,
            ..
        }
    ));
    clean(&s, &mut c);
    s.with_device(|m, _| assert_eq!(m.get(r::AUX_START), 0));
}
#[test]
fn edid_segment_pointer_and_cta_audio() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let mut data = display();
    data.push([2; 128]);
    data.push([4; 128]);
    s.with_device(|m, _| m.sink_mut().edid(data.clone()));
    let mut block = [0; 128];
    for n in [3, 2, 1, 0] {
        s.run(c.read_edid(&s, n, &mut block)).unwrap();
        assert_eq!(block, data[usize::from(n)]);
        if n == 1 {
            assert!(playback().audio.supported(&block));
        }
        s.with_device(|m, _| assert!(!m.sink().mot()));
    }
    assert_eq!(
        Edid::new(&block[..]).unwrap().preferred_mode(),
        Some(mode().mode)
    );
    data[1][10] ^= 1;
    s.with_device(|m, _| m.sink_mut().edid(data));
    assert_eq!(
        s.run(c.read_edid(&s, 1, &mut block)),
        Err(Fault::Edid(1).into())
    );
    clean(&s, &mut c);
}
#[test]
fn legacy_segment_nak_accepted_only_at_zero() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(F::NoSegment));
    let mut block = [0; 128];
    s.run(c.read_edid(&s, 0, &mut block)).unwrap();
    assert_eq!(
        s.run(c.read_edid(&s, 2, &mut block))
            .unwrap_err()
            .bus_kind(),
        ErrorKind::NoAck
    );
    clean(&s, &mut c);
}
#[test]
fn combined_i2c_transfer_aborts_nack_without_duplicate_writes() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    let a = Addr::new(0x50);
    let mut data = [0; 36];
    s.run(c.transfer(&s, &mut [Msg::write(a, &[54]), Msg::read(a, &mut data)]))
        .unwrap();
    assert_eq!(data, display()[0][54..90]);
    s.with_device(|m, _| {
        let q = m.sink().requests();
        assert_eq!(q.len(), 5);
        assert_eq!(q[0].command, 4);
        assert_eq!(q[1].command, 5);
        assert_eq!(q[4].command, 1);
        assert_eq!(q[4].data.len(), 0);
    });
    let e = s
        .run(c.transfer(&s, &mut [Msg::write(Addr::new(0x52), &[1])]))
        .unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::NoAck);
    s.with_device(|m, _| {
        assert_eq!(m.sink().requests().len(), 7);
        assert!(!m.sink().mot());
    });
    assert_eq!(
        s.run(c.transfer(&s, &mut [Msg::write(a, &[1]).with_flags(MsgFlags::STOP)])),
        Err(Unsupported::Message.into())
    );
    clean(&s, &mut c);
}
#[test]
fn cancelled_middle_transfer_drains_and_stops() {
    let (s, mut c) = world();
    bring_up(&s, &mut c);
    assert!(
        s.run_within(us(5), c.read_edid(&s, 0, &mut [0; 128]))
            .is_none()
    );
    clean(&s, &mut c);
    s.with_device(|m, _| assert!(!m.sink().mot()));
}

#[test]
fn shared_native_adapter_handles_fixed_fifo_windows() {
    let (s, mut c) = world();
    let w = dp_aux::Window::fifo(0x6802c, 15);
    let mut data = [0u8; 35];
    assert!(s.run(w.read(&mut c, &s, &mut data)).is_err());
    bring_up(&s, &mut c);
    let chunk = core::array::from_fn::<_, 15, _>(|i| i as u8);
    s.with_device(|m, _| m.sink_mut().write(0x6802c, &chunk));
    s.run(w.read(&mut c, &s, &mut data)).unwrap();
    assert_eq!(data[..15], chunk);
    assert_eq!(data[15..30], chunk);
    assert_eq!(data[30..], chunk[..5]);
    s.with_device(|m, _| {
        let q = m.sink().requests();
        assert_eq!(q.len(), 3);
        assert!(q.iter().all(|t| t.address == 0x6802c));
        m.inject(F::Nak(0x69010));
    });
    let e = s
        .run(dp_aux::Window::linear(0x69000).write(&mut c, &s, &data))
        .unwrap_err();
    assert_eq!(e.confirmed(), 16);
    assert!(matches!(
        e,
        dp_aux::Error::Transport {
            cause: Error::Device(Fault::Aux { .. }),
            ..
        }
    ));
    clean(&s, &mut c);
}

fn resetting() -> (S, C) {
    let mut cfg = config();
    cfg.timeouts.pulse = us(40);
    world_with(&cfg, exynos_dp_model::ModelConfig::default())
}

fn assertions(s: &S) -> usize {
    s.trace().iter().filter(|io| matches!(io,
        sim::Access::Write { offset, value, .. } if *offset == r::RESET.offset && *value & 1 != 0
    )).count()
}

#[test]
fn initial_reset_pulse_survives_two_cancellations() {
    let (s, mut c) = resetting();
    let start = s.now();
    assert!(
        s.run_within(us(7), c.start(&s, &mut exynos_dp_model::resources(&s)))
            .is_none()
    );
    assert!(c.reset_pending());
    assert!(
        s.run_within(us(16), c.stop(&s, &mut exynos_dp_model::resources(&s)))
            .is_none()
    );
    s.with_device(|m, _| {
        assert_eq!(m.held(), (true, None));
        assert_eq!(m.get(r::RESET) & 1, 1);
    });
    clean(&s, &mut c);
    assert!(!c.reset_pending());
    assert_eq!(s.now() - start, us(40));
    assert_eq!(assertions(&s), 1);
    bring_up(&s, &mut c);
    clean(&s, &mut c);
}

#[test]
fn interrupted_aux_reset_blocks_quiesce_until_release_latches() {
    let (s, mut c) = resetting();
    bring_up(&s, &mut c);
    s.with_device(|m, _| m.inject(F::Stuck));
    assert!(s.run(c.dpcd_write(&s, 0x400, &[1])).is_err());
    s.clear_trace();
    assert!(
        s.run_within(us(65), c.stop(&s, &mut exynos_dp_model::resources(&s)))
            .is_none()
    );
    assert!(c.reset_pending());
    assert_eq!(assertions(&s), 1);
    s.with_device(|m, _| m.inject(F::Drop(r::RESET.offset)));
    assert!(matches!(
        s.run(c.stop(&s, &mut exynos_dp_model::resources(&s))),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert!(c.reset_pending());
    s.with_device(|m, _| {
        assert_eq!(m.held(), (true, Some(dp::alt::Pin::C)));
        assert_eq!(m.get(r::RESET) & 1, 1);
    });
    clean(&s, &mut c);
    assert!(!c.reset_pending());
    assert_eq!(assertions(&s), 1);
}

#[test]
fn dropped_reset_never_reaches_phy_and_isolation_needs_no_link_access() {
    let (s, mut c) = resetting();
    s.with_device(|m, _| m.inject(F::Drop(r::RESET.offset)));
    assert!(
        matches!(s.run(c.start(&s, &mut exynos_dp_model::resources(&s))),
        Err(Error::Device(Fault::Readback { offset, .. })) if offset == r::RESET.offset)
    );
    assert!(!c.reset_pending());
    clean(&s, &mut c);
    assert!(
        s.run_within(us(1), c.start(&s, &mut exynos_dp_model::resources(&s)))
            .is_none()
    );
    assert!(c.reset_pending());
    s.with_device(|m, _| m.vanish());
    s.clear_trace();
    s.run(c.release_removed(&s, &mut exynos_dp_model::resources(&s)))
        .unwrap();
    assert!(!c.reset_pending());
    assert_eq!(s.trace().len(), 0);
    s.with_device(|m, _| assert_eq!(m.held(), (false, None)));
}
