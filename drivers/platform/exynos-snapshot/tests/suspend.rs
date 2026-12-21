//! Parallel device callbacks, retained RAM and slot reuse.
mod common;
use common::{CONFIG, world};
use exynos_dbgc::ehld::snapshot::HEADER;
use exynos_snapshot::{
    Controller, Error, Event, Exit, Fault, Format, Invalid, Kind, Unsupported,
    suspend::{IN, OUT, Timing},
};
use hw::DmaBuffer;
use probe::audit;

fn marker(flag: i32) -> Event<'static> {
    Event::Suspend {
        action: 0x1120,
        device: 0x2000,
        flag,
        event: -2,
        delta: 0,
    }
}

#[test]
fn parallel_work_survives_reset() {
    let (s, mut memory) = world();
    let mut c = Controller::new(&mut memory, CONFIG).unwrap();
    c.start(&s).unwrap();
    let start = c.record(&s, 0, 50, marker(IN)).unwrap();
    let a = c.begin_callback(&s, 1, 52, 0x3320, 0x4450, 2).unwrap();
    let b = c.begin_callback(&s, 6, 54, 0x3320, 0x4460, -1).unwrap();
    assert_eq!((a.index(), b.index()), (1, 2));
    assert_eq!(c.end_callback(&s, b, 100), Ok(46));
    let time = (1 << 44) + 6;
    assert_eq!(c.end_callback(&s, a, 52 + time), Ok(time));
    let end = c.record(&s, 7, 55 + time, marker(OUT)).unwrap();
    let format = CONFIG.events.unwrap();
    assert_eq!(format.suspend_index(start), Some(0));
    assert_eq!(format.suspend_index(end), Some(3));
    assert_eq!(format.suspend_index(end + 1), None);
    assert_eq!(format.suspend_index(start - 1), None);
    assert_eq!(format.suspend_index(usize::MAX), None);
    let b = c.suspend_entry(&s, 2).unwrap();
    assert_eq!(
        (b.time, b.device, b.cpu, b.event, b.delta),
        (54, 0x4460, 6, -1, 46)
    );
    let work = Timing {
        callbacks: 2,
        nanos: time + 46,
    };
    assert_eq!(c.suspend_timing(&s, 0, 3), Ok(work));
    c.finish(
        &s,
        Exit::Panic {
            online: 0xff,
            message: "suspend",
        },
    )
    .unwrap();
    let boot = Controller::new(c.into_buffers().ok().unwrap(), CONFIG).unwrap();
    assert_eq!(boot.suspend_entry(&s, 1).unwrap().delta, time);
    assert_eq!(boot.suspend_timing(&s, 0, 3), Ok(work));
    assert_eq!(audit::fences(&s.records(), HEADER).count(), 0);
    assert_eq!(audit::sync(&s.records(), HEADER).collect::<Vec<_>>(), []);
}

#[test]
fn overwritten_identical_callback_cannot_be_completed_twice() {
    let (s, mut memory) = world();
    let format = Format::new(257, 4, Kind::Suspend.bit()).unwrap();
    let depth = format.array(Kind::Suspend).depth;
    let mut cfg = CONFIG;
    cfg.events = Some(format);
    let mut c = Controller::new(&mut memory, cfg).unwrap();
    c.start(&s).unwrap();
    let late = c.begin_callback(&s, 4, 81, 10, 77, 3).unwrap();
    for time in 1..depth - 1 {
        c.record(&s, 0, u64::from(time), marker(OUT)).unwrap();
    }
    c.record(&s, 1, 80, marker(IN)).unwrap();
    let next = c.begin_callback(&s, 4, 81, 10, 77, 3).unwrap();
    assert_eq!((late.index(), next.index()), (0, 0));
    assert_eq!(
        c.end_callback(&s, late, 91),
        Err(Error::Device(Fault::Changed))
    );
    assert_eq!(c.suspend_entry(&s, 0).unwrap().delta, 0);
    assert_eq!(c.end_callback(&s, next, 100), Ok(19));
    c.record(&s, 1, 140, marker(OUT)).unwrap();
    assert_eq!(
        c.suspend_timing(&s, depth - 1, 1),
        Ok(Timing {
            callbacks: 1,
            nanos: 19
        })
    );
    assert_eq!(
        c.suspend_timing(&s, 1, 1),
        Err(Error::Invalid(Invalid::Record))
    );
    assert_eq!(
        c.suspend_timing(&s, depth, 1),
        Err(Error::Invalid(Invalid::Record))
    );
}

#[test]
fn adjacent_markers_use_wall_time_and_require_a_valid_end() {
    let (s, mut memory) = world();
    let mut c = Controller::new(&mut memory, CONFIG).unwrap();
    c.start(&s).unwrap();
    c.record(&s, 0, 70, marker(IN)).unwrap();
    c.record(&s, 0, 120, marker(OUT)).unwrap();
    c.record(&s, 0, 110, marker(OUT)).unwrap();
    c.record(&s, 1, 115, marker(IN)).unwrap();
    assert_eq!(
        c.suspend_timing(&s, 0, 1),
        Ok(Timing {
            callbacks: 0,
            nanos: 50
        })
    );
    for (first, last) in [(0, 2), (1, 2), (2, 3), (0, 4), (0, 2048)] {
        assert_eq!(
            c.suspend_timing(&s, first, last),
            Err(Error::Invalid(Invalid::Record))
        );
    }
}

#[test]
fn invalid_times_do_not_publish_partial_deltas() {
    let (s, mut memory) = world();
    let mut c = Controller::new(&mut memory, CONFIG).unwrap();
    c.start(&s).unwrap();
    for end in [89, 90 + (1 << 48)] {
        let call = c.begin_callback(&s, 5, 90, 2, 22, 1).unwrap();
        let index = call.index();
        assert_eq!(
            c.end_callback(&s, call, end),
            Err(Error::Invalid(Invalid::Record))
        );
        assert_eq!(c.suspend_entry(&s, index).unwrap().delta, 0);
    }
    let call = c.begin_callback(&s, 4, 110, 2, 53, 1).unwrap();
    let max = (1 << 48) - 1;
    assert_eq!(c.end_callback(&s, call, 110 + max), Ok(max));
    assert_eq!(c.suspend_entry(&s, 2).unwrap().delta, max);
}

#[test]
fn retained_corruption_and_disabled_policy() {
    let (s, mut memory) = world();
    let format = Format::ZUMA;
    let at = format.array(Kind::Suspend).offset;
    let d = &mut memory[3].memory;
    d.write_u32_le(at + 24, 1);
    d.write_u16_le(at + 32, 0x100);
    d.sync_for_device(at + 24, 10);
    let mut c = Controller::new(&mut memory, CONFIG).unwrap();
    assert_eq!(c.suspend_entry(&s, 0), Err(Error::Invalid(Invalid::Cpu)));
    assert!(matches!(
        c.begin_callback(&s, 0, 0, 0, 1, 1),
        Err(Error::Invalid(Invalid::State))
    ));
    let mut cfg = CONFIG;
    cfg.events = Some(Format::new(256, 4, Kind::Irq.bit()).unwrap());
    let mut c = Controller::new(&mut memory, cfg).unwrap();
    c.start(&s).unwrap();
    assert!(matches!(
        c.begin_callback(&s, 0, 0, 0, 1, 1),
        Err(Error::Unsupported(Unsupported::Disabled))
    ));
    assert_eq!(
        c.suspend_entry(&s, 0),
        Err(Error::Unsupported(Unsupported::Disabled))
    );
}
