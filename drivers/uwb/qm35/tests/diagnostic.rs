//! Log service, test pattern and bounded crash report receiver.
mod common;
use common::*;
use hw::time::ms;
use proptest::prelude::*;
use qm35::{
    Block, Invalid, Layer,
    diagnostic::{Dump, Event, Log, Progress, Request},
};

#[test]
fn sources_and_levels() {
    let (s, mut l, mut c) = up();
    for request in [
        Request::Sources,
        Request::Set { id: 1, level: 7 },
        Request::Get(1),
    ] {
        let mut cmd = [0; 6];
        let n = request.encode(&mut cmd).unwrap();
        s.run(c.send(&mut l, &s, Layer::Log, &cmd[..n])).unwrap();
        let mut dst = [0; 32];
        let block = s.run(c.poll(&mut l, &s, &mut dst)).unwrap().unwrap();
        let Event::Log(packet) = block.decode().unwrap() else {
            panic!()
        };
        match (request, packet) {
            (Request::Sources, Log::Sources(mut items)) => {
                assert_eq!(items.len(), 2);
                assert_eq!(items.next().unwrap().name, b"app");
                assert_eq!(items.next().unwrap().id, 1);
            }
            (Request::Set { .. }, Log::Applied(&[]))
            | (Request::Get(1), Log::Level { id: 1, level: 7 }) => {}
            _ => panic!(),
        }
    }
    assert!(Log::parse(&[3, 0, 4, 0, 1, 0, 4, 2]).is_err());
    assert!(Log::parse(&[3, 0, 5, 0, 1, 0, 4, 2, 0]).is_ok());
    let bytes: [u8; 270] = core::array::from_fn(|i| i as u8);
    assert!(
        Block {
            id: 5,
            bytes: &bytes
        }
        .decode()
        .is_ok()
    );
    assert!(
        Block {
            id: 5,
            bytes: &[0, 2]
        }
        .decode()
        .is_err()
    );
}

#[test]
fn verified_report_and_negative_status() {
    let (s, mut l, mut c) = up();
    let mut bytes = [0; 16];
    let mut dump = Dump::new(&mut bytes, ms(8));
    assert_eq!(
        dump.push(s.now(), &[0, 5, 0, 0, 0, 15, 0]),
        Ok(Progress::Header(5))
    );
    assert_eq!(dump.push(s.now(), &[1, 1, 2]), Ok(Progress::Received(2)));
    assert!(dump.report().is_none());
    assert_eq!(dump.push(s.now(), &[1, 3, 4, 5]), Ok(Progress::Complete));
    assert_eq!(dump.report(), Some(&[1, 2, 3, 4, 5][..]));
    assert_eq!(dump.push(s.now(), &[0]), Err(Invalid::Pending.into()));
    s.run(dump.acknowledge(&mut c, &mut l, &s)).unwrap();
    assert_eq!(l.writes[0], (3, vec![2, 1]));
    dump.push(s.now(), &[0, 1, 0, 0, 0, 5, 0]).unwrap();
    assert_eq!(dump.push(s.now(), &[1, 3]), Ok(Progress::Rejected));
    assert!(dump.report().is_none());
    s.run(dump.acknowledge(&mut c, &mut l, &s)).unwrap();
    assert_eq!(l.writes[1], (3, vec![2, 0]));
}
#[test]
fn stalled_and_overlong_reports() {
    let s = world();
    let mut bytes = [0; 8];
    let mut d = Dump::new(&mut bytes, ms(1));
    assert_eq!(
        d.push(s.now(), &[0, 9, 0, 0, 0, 0, 0]),
        Ok(Progress::Rejected)
    );
    d.sent();
    d.push(s.now(), &[0, 3, 0, 0, 0, 0, 0]).unwrap();
    assert_eq!(d.push(s.now(), &[1, 0, 0, 0, 0]), Ok(Progress::Rejected));
    d.sent();
    d.push(s.now(), &[0, 2, 0, 0, 0, 0, 0]).unwrap();
    let deadline = d.deadline().unwrap();
    assert!(!d.expire(s.now()));
    assert!(d.expire(deadline));
    assert_eq!(d.status(), Some([2, 0]));
    assert!(!d.expire(deadline));
}
proptest! {
    #[test]
    fn additive_checksum(payload in prop::collection::vec(any::<u8>(),1..700),width in 1usize..65){
        let now=world().now();
        let mut bytes=[0;700];let mut d=Dump::new(&mut bytes,ms(10));
        let n=(payload.len() as u32).to_le_bytes();
        let [a,b]=payload.iter().fold(0u16,|s,v|s.wrapping_add(u16::from(*v))).to_le_bytes();
        d.push(now,&[0,n[0],n[1],n[2],n[3],a,b]).unwrap();
        for chunk in payload.chunks(width){
            let mut packet=[1;65];packet[1..=chunk.len()].copy_from_slice(chunk);
            d.push(now,&packet[..=chunk.len()]).unwrap();
        }
        prop_assert_eq!(d.report(),Some(&payload[..]));
    }
}
