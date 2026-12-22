//! GPU SMMU aperture: argument words and the single busy retry.
use core::{pin::pin, time::Duration};
use hw::{BusAddr, Kind, exec::step};
use scm::{Error, Fault, Mode, aperture, available, service::CP_SMMU_APERTURE};
use scm_model::{aperture::Monitor, endpoint::Failure};
use sim::{FlatRegs, Sim};

fn host() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(16), BusAddr(0x4000_0000))
}

#[test]
fn words_match_the_vendor_call() {
    let r = aperture::request(0);
    assert_eq!(r.command.id(), 0x0200_0c1b);
    assert_eq!(r.command, CP_SMMU_APERTURE);
    assert_eq!(r.mode, Mode::Standard);
    assert_eq!(r.arginfo(), 4);
    assert_eq!(
        r.words(),
        &[
            0xffff_0000,
            0xffff_ffff,
            0xffff_ffff,
            0xffff_ffff,
            0,
            0,
            0,
            0,
            0,
            0
        ]
    );
    assert_eq!(aperture::request(7).words()[0], 0xffff_0007);
    let s = host();
    let mut m = scm_model::Model::default();
    m.status(1);
    assert_eq!(s.run(available(&mut m, &s, CP_SMMU_APERTURE)), Ok(true));
    assert_eq!(m.calls[0].words()[0], 0x0200_0c1b);
}

#[test]
fn one_retry_and_only_for_busy() {
    let busy = Failure::Busy;
    let paced = Failure::Before(Kind::Timeout);
    for (failures, calls, expected) in [
        (vec![], 1, Ok(())),
        (vec![busy], 2, Ok(())),
        (vec![paced], 2, Ok(())),
        // The last reply was lost after the monitor had acted on it.
        (vec![Failure::Lost(Kind::Timeout)], 2, Ok(())),
        (
            vec![busy, busy],
            2,
            Err(Error::Device(Fault::Transport(Kind::Device))),
        ),
        (
            vec![paced, paced],
            2,
            Err(Error::Device(Fault::Transport(Kind::Timeout))),
        ),
        (
            vec![Failure::Before(Kind::Unsupported)],
            1,
            Err(Error::Device(Fault::Transport(Kind::Unsupported))),
        ),
        (vec![Failure::Before(Kind::Gone)], 1, Err(Error::Gone)),
        (vec![busy, Failure::Before(Kind::Gone)], 2, Err(Error::Gone)),
    ] {
        let s = host();
        let mut mon = Monitor::endpoint(&s);
        mon.firmware.junk = 123;
        mon.failures = failures.clone().into();
        assert_eq!(
            s.run(aperture::set(&mut mon, &s, 0)),
            expected,
            "{failures:?}"
        );
        assert_eq!(mon.calls.len(), calls, "{failures:?}");
        assert_eq!(mon.firmware.switches(0), expected.is_ok());
        // Safe before every start.
        s.run(aperture::set(&mut mon, &s, 0)).unwrap();
        assert!(mon.firmware.switches(0));
    }
}

#[test]
fn cancelled_call_can_be_repeated() {
    let s = host();
    let mut mon = Monitor::endpoint(&s);
    mon.delay = Duration::from_millis(30);
    assert!(step(pin!(aperture::set(&mut mon, &s, 0))).is_pending());
    assert_eq!(mon.firmware.routed, None);
    let f = aperture::set(&mut mon, &s, 0);
    println!("aperture {}", size_of_val(&f));
    s.run(f).unwrap();
    assert!(mon.firmware.switches(0));
    let mut m = scm_model::Model::default();
    hw::testing::assert_send(&aperture::set(&mut m, &hw::NopHal, 0));
}
