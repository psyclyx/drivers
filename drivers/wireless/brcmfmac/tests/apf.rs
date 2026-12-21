//! APF firmware framing, ownership, cancellation and teardown. All
//! program bytes here are synthetic opaque payloads.
mod common;
use brcmfmac::{
    Control, Error, Fault, Flow, Invalid, Slot, Wake,
    device::station::apf::{Filter, Phase},
    wire::wl::{
        Blob,
        apf::{Limits, MAX, Memory, Program},
    },
};
use brcmfmac_model::{Fault as Inject, PacketFilter, Station};
use common::*;
use hw::{ByteSource, time::us};
use proptest::prelude::*;

fn station(s: &S) -> Control<D> {
    let mut station = Station::new(KEY.source.0, vec![]);
    station
        .values
        .insert((0, "cap".into()), b"rco apf bank\0".to_vec());
    station.packet_filter = Some(PacketFilter::new(0, 6, 4096));
    s.with_device(|m, _| m.station = Some(station));
    Control::new(s.alloc(2048, 128), s.alloc(8192, 128))
}
fn filter(s: &S, radio: &mut Radio<'_>, control: &mut Control<D>) -> Filter {
    s.run(
        control
            .session(radio, s, 0, |_| panic!())
            .packet_filter(&mut [0; 64]),
    )
    .unwrap()
    .unwrap()
}
fn rejected(e: Error) {
    assert!(matches!(
        e,
        Error::Device(Fault::Command { status: -16, .. })
    ));
}
fn pause(s: &S) {
    s.with_device(|m, _| m.inject(Inject::Pause));
}
fn release(s: &S) {
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
}
#[test]
fn negotiated_boundaries_and_failed_preflight() {
    assert!(Limits::new(0, 1).is_err());
    assert!(Limits::new(1, 0).is_err());
    assert!(Limits::new(6, 4097).is_err());
    let limits = Limits::new(6, 4096).unwrap();
    assert!(Program::new(limits, &[]).is_err());
    assert!(Program::new(limits, &[1; 4097]).is_err());
    let mut out = [0xc3; Blob::SCRATCH];
    let p = Program::new(limits, &[7; MAX]).unwrap();
    assert_eq!(p.chunks(), 3);
    assert!(p.chunk(0, &mut out[..24]).is_err());
    assert!(p.chunk(3, &mut out).is_err());
    assert!(p.chunk(usize::MAX, &mut out).is_err());
    assert_eq!(out, [0xc3; Blob::SCRATCH]);
    let short = Limits::new(4, 8).unwrap();
    for n in [0, 9, u16::MAX] {
        let mut bytes = [0; 16];
        bytes[0] = 1;
        bytes[2..4].copy_from_slice(&n.to_le_bytes());
        assert!(Memory::parse(short, &bytes).is_err());
    }
    for n in 0..=17 {
        let mut bytes = [0; 17];
        bytes[0] = 1;
        bytes[2] = 8;
        assert_eq!(Memory::parse(short, &bytes[..n]).is_ok(), n == 16);
    }
}
fn reassemble(bytes: &[u8]) {
    let limits = Limits::new(6, 4096).unwrap();
    let image = Program::new(limits, bytes).unwrap();
    let mut out = [0x93; Blob::SCRATCH];
    let mut payload = Vec::new();
    for i in 0..image.chunks() {
        let n = image.chunk(i, &mut out).unwrap();
        let size = out.u32_at(4) as usize;
        assert_eq!(n, (12 + size).next_multiple_of(8));
        assert_eq!(
            out.u16_at(0),
            0x1000 | (u16::from(i == 0) * 2) | (u16::from(i + 1 == image.chunks()) * 4)
        );
        assert_eq!(out.u16_at(2), 3);
        assert_eq!(out.u32_at(8), 0);
        payload.extend_from_slice(&out[12..12 + size]);
        assert!(out[12 + size..n].iter().all(|b| *b == 0));
    }
    assert_eq!(payload[..14], [200, 0, 0, 0, 4, 0, 0, 0, 0, 0, 0, 0, 1, 0]);
    assert_eq!(payload.u16_at(14) as usize, bytes.len());
    assert_eq!(payload.u32_at(16), 0);
    assert_eq!(&payload[20..], bytes);
}
#[test]
fn split_boundaries() {
    for n in [1usize, 1387, 1388, 1389, 2795, 2796, 2797, 4096] {
        reassemble(&(0..n).map(|x| x as u8).collect::<Vec<_>>());
    }
}
proptest! {
    #[test]
    fn framing_preserves_host_data(bytes in prop::collection::vec(any::<u8>(),1..=MAX)) {
        reassemble(&bytes);
    }
}
#[test]
fn capability_word_and_invalid_limits() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.with_device(|m, _| m.replies.push_back((0, b"apf2 no_apf\0".to_vec())));
    assert!(s.run(c.packet_filter(&mut [0; 32])).unwrap().is_none());
    assert!(s.run(c.packet_filter(&mut [0; 7])).is_err());
    s.with_device(|m, _| {
        m.station.as_mut().unwrap().packet_filter = Some(PacketFilter::new(0, 6, 8192));
    });
    assert!(s.run(c.packet_filter(&mut [0; 32])).is_err());
}
#[test]
fn multi_chunk_install_mode_retry_and_stable_read() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let mut f = filter(&s, &mut radio, &mut control);
    assert_eq!(f.limits().version(), 6);
    assert_eq!(f.limits().size(), MAX);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    let mut out = [0; MAX + 8];
    assert!(s.run(c.filtering(&mut f, true)).is_err());
    s.with_device(|m, _| m.station.as_mut().unwrap().reject = Some((1, -16)));
    rejected(
        s.run(c.load_filter(&mut f, &[0; MAX], &mut out))
            .unwrap_err(),
    );
    assert_eq!(f.phase(), Phase::Partial);
    assert!(s.run(c.filtering(&mut f, true)).is_err());
    let data = [0x51; MAX - 9];
    s.run(c.load_filter(&mut f, &data, &mut out)).unwrap();
    assert_eq!(f.phase(), Phase::Installed);
    s.with_device(|m, _| m.station.as_mut().unwrap().reject = Some((1, -16)));
    rejected(s.run(c.filtering(&mut f, true)).unwrap_err());
    assert_eq!(f.phase(), Phase::Mode(true));
    s.run(c.filtering(&mut f, true)).unwrap();
    assert_eq!(f.phase(), Phase::Enabled);
    assert!(s.run(c.load_filter(&mut f, &[0], &mut out)).is_err());
    assert!(s.run(c.filter_memory(&mut f, &mut out)).is_err());
    assert!(s.run(c.delete_filter(&mut f)).is_err());
    s.with_device(|m, _| {
        let peer = m.station.as_mut().unwrap().packet_filter.as_mut().unwrap();
        assert!(peer.enabled && peer.forward);
        assert_eq!(peer.program(), data);
        peer.data()[4..].copy_from_slice(&[8, 7, 6, 5, 4]);
    });
    s.run(c.filtering(&mut f, false)).unwrap();
    assert!(s.run(c.filter_memory(&mut f, &mut out[..MAX])).is_err());
    let view = s.run(c.filter_memory(&mut f, &mut out)).unwrap();
    assert_eq!(view.program, data);
    assert_eq!(view.timestamp, 1);
    assert_eq!(view.data, [0, 0, 0, 0, 8, 7, 6, 5, 4]);
    s.run(c.delete_filter(&mut f)).unwrap();
    assert_eq!(f.phase(), Phase::Empty);
}

#[test]
fn cancellation_reserves_input_and_output_commands() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, _) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let mut f = filter(&s, &mut radio, &mut control);
    let mut scratch = [0; MAX + 8];
    pause(&s);
    {
        let mut c = control.session(&mut radio, &s, 0, |_| panic!());
        assert!(
            s.run_within(us(1), c.load_filter(&mut f, &[1; MAX], &mut scratch))
                .is_none()
        );
    }
    assert!(f.pending());
    release(&s);
    assert_eq!(
        s.run(
            control
                .session(&mut radio, &s, 1, |_| panic!())
                .finish_filter(&mut f, &mut [])
        ),
        Err(Invalid::State.into())
    );
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    assert_eq!(s.run(c.delete_filter(&mut f)), Err(Invalid::Busy.into()));
    assert_eq!(s.run(c.finish_filter(&mut f, &mut [])), Ok(None));
    assert_eq!(f.phase(), Phase::Partial);
    s.run(c.load_filter(&mut f, &[2; 16], &mut scratch))
        .unwrap();
    pause(&s);
    assert!(s.run_within(us(1), c.filtering(&mut f, true)).is_none());
    release(&s);
    assert_eq!(s.run(c.finish_filter(&mut f, &mut [])), Ok(None));
    assert_eq!(f.phase(), Phase::Mode(true));
    s.run(c.filtering(&mut f, true)).unwrap();
    s.run(c.filtering(&mut f, false)).unwrap();
    pause(&s);
    assert!(
        s.run_within(us(1), c.filter_memory(&mut f, &mut scratch))
            .is_none()
    );
    release(&s);
    assert_eq!(
        s.run(c.finish_filter(&mut f, &mut [])),
        Err(Invalid::Command.into())
    );
    assert!(f.pending());
    let memory = s
        .run(c.finish_filter(&mut f, &mut scratch))
        .unwrap()
        .unwrap();
    assert_eq!(memory.program, &[2; 16]);
    pause(&s);
    assert!(s.run_within(us(1), c.delete_filter(&mut f)).is_none());
    release(&s);
    assert_eq!(s.run(c.finish_filter(&mut f, &mut [])), Ok(None));
    assert_eq!(f.phase(), Phase::Empty);
}

#[test]
fn command_pending_at_reset_never_reaches_new_slot() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let mut stale = filter(&s, &mut radio, &mut control);
    let mut scratch = [0; Blob::SCRATCH];
    {
        let mut c = control.session(&mut radio, &s, 0, |_| panic!());
        s.run(c.load_filter(&mut stale, &[1; 4], &mut scratch))
            .unwrap();
        pause(&s);
        assert!(s.run_within(us(1), c.filtering(&mut stale, true)).is_none());
    }
    assert!(stale.pending());
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(radio.stop(&s, &pci)).unwrap();
    control.reset_stopped(&radio).unwrap();
    let expected = radio.outstanding().collect::<Vec<_>>();
    assert_eq!(expected.len(), 1);
    let mut released = Vec::new();
    let retired = radio
        .drain_stopped(|id, p| released.push((id, p)))
        .unwrap()
        .unwrap();
    assert_eq!(expected, released);
    assert_eq!(retired.code, brcmfmac::wire::wl::code::SET_VAR);
    s.run(radio.reload(&s, &pci, &image())).unwrap();
    radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    let mut next = filter(&s, &mut radio, &mut control);
    let mut c = control.session(&mut radio, &s, 0, |_| panic!());
    s.run(c.load_filter(&mut next, &[2; 4], &mut scratch))
        .unwrap();
    assert_eq!(
        s.run(c.finish_filter(&mut stale, &mut [])),
        Err(Invalid::State.into())
    );
    assert_eq!(
        s.run(c.filtering(&mut stale, false)),
        Err(Invalid::State.into())
    );
    s.with_device(|m, _| {
        let p = m.station.as_ref().unwrap().packet_filter.as_ref().unwrap();
        assert!(!p.enabled);
        assert_eq!(p.program(), [2; 4]);
    });
}
#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(station, &async |s, radio, control| {
        let mut c = control.session(radio, s, 0, |_| panic!());
        let mut out = [0; MAX + 8];
        let mut f = c.packet_filter(&mut out[..64]).await?.unwrap();
        c.load_filter(&mut f, &[0; MAX], &mut out).await?;
        c.filtering(&mut f, true).await?;
        c.filtering(&mut f, false).await?;
        let read = c.filter_memory(&mut f, &mut out).await?;
        assert_eq!(read.program, &[0; MAX]);
        c.delete_filter(&mut f).await
    });
    assert!(n > 0);
    println!("APF {n} accesses");
}
