//! Byte fixtures independent of the command and event encoders.
use super::*;
use brcmfmac::wire::wl::nan::{Attribute, Attributes};
use proptest::prelude::*;

fn tlv(id: u16, body: &[u8]) -> Vec<u8> {
    let mut bytes = id.to_le_bytes().to_vec();
    bytes.extend((body.len() as u16).to_le_bytes());
    bytes.extend(body);
    bytes
}

pub(super) fn message(follow: bool) -> Vec<u8> {
    let mut desc = SUB.hash.to_vec();
    desc.extend([8, 3, 0x54 | (u8::from(follow) * 2), 1, 0, 2, 1, 0xab, 4]);
    desc.extend(b"data");
    let mut attrs = vec![3, desc.len() as u8, 0];
    attrs.extend(desc);
    attrs.extend([14, 1, 0, 0xaa]);
    let mut msg = if follow {
        let mut m = PEER.0.to_vec();
        m.extend([3, 8]);
        m
    } else {
        let mut m = vec![8, 3];
        m.extend(PEER.0);
        m
    };
    msg.extend([204, 2, attrs.len() as u8, 0]);
    msg.extend(attrs);
    tlv(if follow { 0x0309 } else { 0x030a }, &msg)
}

pub(super) fn path(key: u8, initiator: MacAddr, responder: MacAddr) -> Vec<u8> {
    let mut header = vec![0, key, 8, 0];
    header.extend(initiator.0);
    header.extend(responder.0);
    header.extend(PEER.0);
    header.resize(34, 0);
    header.extend([8, 0, 1, 3, 3, 0, b'a', b'b', b'c', 0]);
    tlv(0x0502, &header)
}

fn envelope(reason: u32, data: &[u8]) -> Event<'_> {
    Event {
        reason,
        data,
        kind: Kind::NAN_CRITICAL,
        flags: 0,
        status: 0,
        auth: 0,
        peer: PEER,
        name: b"",
        interface: 0,
        bss: 0,
    }
}

#[test]
fn nested_lengths_checked_at_every_cut() {
    for (reason, bytes) in [
        (5, message(false)),
        (8, message(true)),
        (21, path(1, DATA, PEER)),
    ] {
        assert!(envelope(reason, &bytes).nan().is_ok());
        for n in 0..bytes.len() {
            assert!(envelope(reason, &bytes[..n]).nan().is_err());
            if n >= 4 {
                let mut truncated = bytes[..n].to_vec();
                truncated[2..4].copy_from_slice(&((n - 4) as u16).to_le_bytes());
                assert!(envelope(reason, &truncated).nan().is_err());
            }
        }
    }
    let mut list = message(false);
    list[13] = 1;
    assert!(envelope(5, &list).nan().is_err());
    let desc = Attribute {
        id: 3,
        data: &[0, 0, 0, 0, 0, 0, 1, 0, 0x10, 4, b'a'],
    };
    assert!(desc.descriptor().is_err());
    let mut data = vec![2, 0, 0, 0, 3, 8];
    data.extend(PEER.0);
    data.extend([4, 10]);
    data.extend(DATA.0);
    let expired = tlv(0x0312, &data);
    let Notice::Expired(peers) = envelope(46, &expired).nan().unwrap() else {
        panic!()
    };
    assert_eq!(peers.collect::<Vec<_>>(), [(3, 8, PEER), (4, 10, DATA)]);
    data[0] = 9;
    assert!(envelope(46, &tlv(0x0312, &data)).nan().is_err());
    let mut end = vec![8, 1, 0, 0];
    end.extend(PEER.0);
    end.extend(DATA.0);
    assert_eq!(
        envelope(23, &tlv(0x0501, &end)).nan().unwrap(),
        Notice::Ended(8, 1, PEER, DATA)
    );
}

#[test]
fn checked_batches_match_both_directions_and_reject_stale_replies() {
    let mut bytes = [0xca; 128];
    let cmd = [Command::Init(true), Command::Address(ADDRESS)];
    let batch = Batch::new(&cmd).unwrap();
    assert_eq!(batch.bytes(), 32);
    assert!(batch.request(&mut bytes[..31]).is_err());
    assert_eq!(bytes, [0xca; 128]);
    batch.request(&mut bytes).unwrap();
    assert_eq!(
        &bytes[..16],
        &[0, 128, 2, 1, 1, 1, 5, 0, 1, 0, 0, 0, 1, 0, 0, 0]
    );
    assert_eq!(&bytes[16..24], &[13, 1, 10, 0, 1, 0, 0, 0]);
    assert_eq!(&bytes[24..30], &ADDRESS.0);
    assert_eq!(&bytes[30..33], &[0, 0, 0xca]);
    let reply = b"nan\0\0\x80\x02\0\x01\x01\x04\0\0\0\0\0\x0d\x01\x04\0\0\0\0\0";
    assert_eq!(batch.replies(reply).unwrap().len(), 2);
    for n in 0..reply.len() {
        assert!(batch.replies(&reply[..n]).is_err());
    }
    for at in [0, 5, 6, 8, 9, 10, 11, 16, 17, 18, 19] {
        let mut wrong = *reply;
        wrong[at] ^= 4;
        assert!(batch.replies(&wrong).is_err());
    }
    let get = Batch::new(&[Command::Version]).unwrap();
    let reply = [0, 128, 1, 0, 0, 0, 6, 0, 0, 0, 0, 0, 4, 2];
    assert_eq!(
        get.replies(&reply).unwrap().next(),
        Some(Reply::Version(0x204))
    );
    let mut surplus = reply.to_vec();
    surplus.extend([0, 0, 0, 7]);
    assert!(get.replies(&surplus).is_err());
    assert!(Batch::new(&[]).is_err());
    assert!(Batch::new(&[Command::Version, Command::Init(true)]).is_err());
    assert!(Batch::new(&vec![Command::Version; 256]).is_err());
    let oversized = vec![0; 65536];
    for cmd in [
        Command::Close(0),
        Command::Service(Service { period: 6, ..SUB }),
        Command::Service(Service {
            sent: &[2, 1],
            ..SUB
        }),
        Command::Service(Service {
            info: &oversized,
            ..SUB
        }),
        Command::Election(Election {
            preference: 255,
            random: 0,
        }),
    ] {
        assert!(Batch::new(&[cmd]).is_err());
    }
}

proptest! {
    #[test]
    fn one_based_masks_do_not_alias(reason in 0u32..=260){
        let mut mask=Events::default();
        let set=mask.set(reason,true);
        prop_assert_eq!(set.is_ok(),(1..=128).contains(&reason));
        prop_assert_eq!(mask.contains(reason),set.is_ok());
        if set.is_ok() {
            prop_assert_eq!(mask.0.iter().map(|v|v.count_ones()).sum::<u32>(),1);
            mask.set(reason,false).unwrap();
        }
        prop_assert_eq!(mask,Events::default());
    }

    #[test]
    fn arbitrary_lengths_are_bounded(bytes in prop::collection::vec(any::<u8>(),0..=180),n in any::<u8>()){
        if let Ok(attrs)=Attributes::parse(&bytes,n) {
            prop_assert_eq!(attrs.count(),usize::from(n));
        }
        for reason in [1,3,5,7,8,20,21,23,31,46,56] {
            if let Ok(notice)=envelope(reason,&bytes).nan(){
                prop_assert!(!matches!(notice,Notice::Other(_)));
            }
        }
        if let Ok(replies)=Batch::new(&[Command::Capabilities]).unwrap().replies(&bytes) {
            prop_assert_eq!(replies.count(),1);
        }
    }
}
