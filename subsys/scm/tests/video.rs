//! QCOM_SCM_MP_MEM_PROTECT_VIDEO uses transport status and four values.
use hw::{BusAddr, Kind, NopHal, Segment, hal::block_on};
use scm::{Error, Fault, Invalid, Mode, memory::Video};
use scm_model::Model;

const fn area(addr: u64, len: u32) -> Segment {
    Segment::new(BusAddr(addr), len)
}

#[test]
fn video_aperture() {
    let plan = Video::new(area(0, 0x400_0000), Some(area(0x10_0000, 0x100_0000))).unwrap();
    let request = plan.request();
    assert_eq!(request.command.id(), 0x0200_0c08);
    assert_eq!(request.mode, Mode::Standard);
    assert_eq!(request.arginfo(), 4);
    assert_eq!(
        request.words(),
        &[0, 0x400_0000, 0x10_0000, 0x100_0000, 0, 0, 0, 0, 0, 0]
    );
    let mut monitor = Model::default();
    monitor.status(123);
    block_on(plan.protect(&mut monitor, &NopHal), || {}).unwrap();
    assert_eq!(monitor.calls, [request]);
    monitor.replies.push_back(Err(Kind::Device));
    assert_eq!(
        block_on(plan.protect(&mut monitor, &NopHal), || {}),
        Err(Fault::Transport(Kind::Device).into())
    );
    monitor.vanish();
    assert_eq!(
        block_on(plan.protect(&mut monitor, &NopHal), || {}),
        Err(Error::Gone)
    );
}

#[test]
fn no_truncation_at_the_end_of_the_address_space() {
    let last = area(0xffff_f000, 4096);
    let bare = Video::new(last, None).unwrap().request();
    assert_eq!(&bare.words()[..4], &[0xffff_f000, 4096, 0, 0]);
    assert!(Video::new(last, Some(last)).is_ok());
    for bad in [
        area(0, 0),
        area(0x1_0000_0000, 1),
        area(u64::MAX, 4096),
        area(0xffff_f000, 4097),
    ] {
        assert_eq!(Video::new(bad, None), Err(Invalid::Region.into()));
        assert_eq!(Video::new(last, Some(bad)), Err(Invalid::Region.into()));
    }
    assert_eq!(
        Video::new(last, Some(area(0, 1))),
        Err(Invalid::Region.into())
    );
    assert_eq!(
        Video::new(area(0, 8192), Some(area(4096, 4097))),
        Err(Invalid::Region.into())
    );
}
