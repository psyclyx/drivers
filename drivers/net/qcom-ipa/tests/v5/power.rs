//! Retained suspend with receive endpoints on both banks, and the votes.
use super::*;
use hw::time::ms;
use qcom_gsi::{Group, QueueState};
use qcom_ipa::{
    pm::{self, Client, Level, Manager},
    power::Wake,
};

impl<'q> Paths<'q, '_> {
    fn groups(&mut self) -> [Group<'_, 'q, Window<Map>, Dma>; 6] {
        [
            self.down.queue_mut().group(),
            self.lan.queue_mut().group(),
            self.fast_down.queue_mut().group(),
            self.cmd.queue_mut().group(),
            self.up.queue_mut().group(),
            self.fast_up.queue_mut().group(),
        ]
    }
}
fn consumers() -> u64 {
    [LAN, WAN_DOWN, WAN_COALESCED, URGENT_DOWN]
        .iter()
        .fold(0, |m, r| m | high(r.id))
}

#[test]
fn a_packet_for_endpoint_33_wakes_the_host_and_survives() {
    exercise(|s, c, g, p| {
        // Every receive pipe must be armed, including those above 31.
        let all = consumers();
        c.interrupts_wide(all & u64::from(u32::MAX), 0).unwrap();
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Err(Invalid::Wake.into())
        );
        c.interrupts_wide(all, 0).unwrap();
        assert_eq!(s.run(c.suspend(s, g, &mut p.groups())), Ok(None));
        assert_eq!(c.state(), State::Suspended);
        assert!(p.groups().iter().all(|q| q.state() == QueueState::Paused));
        assert_eq!(c.pending_wake(), Ok(None));
        s.with_device(|m, cx| assert!(!m.raw(cx, URGENT_DOWN.id, b"wake")));
        assert!(s.irq_asserted());
        assert_eq!(c.pending_wake(), Ok(Some(Wake::Endpoint(0))));
        assert_eq!(c.waking(), Ok(high(URGENT_DOWN.id)));
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
        assert_eq!(c.service(s).unwrap().suspended_high, 0b10);
        c.notifications();
        s.with_device(|m, cx| assert!(m.raw(cx, URGENT_DOWN.id, b"retained")));
        let done = p.fast_down.poll(s).unwrap().unwrap();
        assert_eq!((done.endpoint, done.length), (URGENT_DOWN.id, 8));
        p.up.send(s, 0, 0, b"active").unwrap();
        assert!(p.up.poll(s).unwrap().is_some());
        s.with_device(|m, _| m.output.clear());
    });
}

#[test]
fn open_coalesced_frames_are_closed_before_the_first_stop() {
    exercise(|s, c, g, p| {
        c.interrupts_wide(consumers(), 0).unwrap();
        // This hardware has no count of open frames, so the driver closes
        // them. Another open aggregate still refuses the suspend.
        s.with_device(|m, _| m.aggregate(high(WAN_COALESCED.id)));
        assert_eq!(s.run(c.suspend(s, g, &mut p.groups())), Ok(None));
        assert_eq!(c.active_wide(), Ok(0));
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
        s.with_device(|m, _| m.aggregate(high(URGENT_DOWN.id)));
        assert_eq!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Ok(Some(Wake::Aggregate(0)))
        );
        assert_eq!(c.active_wide(), Ok(high(URGENT_DOWN.id)));
        assert_eq!(c.state(), State::Running);
        s.run(c.close_wide(s, high(URGENT_DOWN.id))).unwrap();
        // A frame that cannot be closed leaves everything running.
        s.with_device(|m, _| {
            m.aggregate(high(WAN_COALESCED.id));
            m.stall_close = true;
        });
        assert!(matches!(
            s.run(c.suspend(s, g, &mut p.groups())),
            Err(Error::Timeout { .. })
        ));
        assert_eq!(c.state(), State::Running);
        s.with_device(|m, _| m.stall_close = false);
        assert_eq!(s.run(c.suspend(s, g, &mut p.groups())), Ok(None));
        s.run(c.resume(s, g, &mut p.groups())).unwrap();
    });
}

#[test]
fn device_tree_votes_select_four_levels() {
    let client = Client {
        group: pm::Group::Independent,
        passive: false,
        consumers: 1 << WAN_DOWN.id,
    };
    // Throughput counts traffic that has both a source and a sink.
    let modem = Client {
        consumers: 0,
        ..client
    };
    let mut pm = Manager::new(soc::POWER, [client, modem]).unwrap();
    pm.activate(0).unwrap();
    pm.activate(1).unwrap();
    for (rate, level, hz) in [
        (0, Level::Svs2, 75_000_000),
        (1999, Level::Svs2, 75_000_000),
        (2000, Level::Svs, 240_000_000),
        (4000, Level::Nominal, 500_000_000),
        (8000, Level::Turbo, 600_000_000),
    ] {
        pm.throughput(0, rate).unwrap();
        pm.throughput(1, rate).unwrap();
        assert_eq!(pm.selection().level, level);
        assert_eq!(soc::POWER.point(level).hz, hz);
    }
    let turbo = soc::POWER.point(Level::Turbo).paths;
    assert_eq!(turbo[1].average, 3_600_000_000);
    assert_eq!(turbo[1].peak, 5_500_000_000);
    assert_eq!(turbo[2].peak, 400_000_000);
    assert_eq!(pm::DEFERRED, ms(100));
}
