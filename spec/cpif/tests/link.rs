//! SIT and SIPC5 interoperability vectors and input checks.
use cpif::{
    Alignment, Assembler, Command, Control, Error, Flags, Frame, Header, Interrupt, Kind, Layout,
    Mode, Plan, Protocol, Sequence,
};
use proptest::prelude::*;

#[test]
fn sit_linux_header_and_padding() {
    let plan = Plan::ipc(Layout::SIT, 245, Sequence::default(), 3).unwrap();
    assert_eq!(plan.count(), 1);
    assert_eq!(plan.wire_len(), 16);
    let mut bytes = [0x77; 17];
    assert_eq!(plan.write(&[1, 2, 3], &mut bytes), Ok(16));
    assert_eq!(
        bytes,
        [
            0xcd, 0xab, 1, 0, 0, 0xc0, 15, 0, 245, 1, 0, 0, 1, 2, 3, 0, 0x77
        ]
    );
    assert_eq!(Frame::parse(Layout::SIT, &bytes), Err(Error::Length));
    let (frame, tail) = Frame::prefix(Layout::SIT, &bytes).unwrap();
    assert_eq!(tail, &[0x77]);
    assert_eq!(frame.body(), [1, 2, 3]);
    assert_eq!(frame.header().control().id(), None);
    assert_eq!(frame.header().channel(), 245);
    assert_eq!(
        plan.after(),
        Sequence {
            frame: 1,
            local: 1,
            group: 0
        }
    );
    let mut reserved = bytes;
    reserved[10] = 0xe7;
    assert_eq!(Frame::parse(Layout::SIT, &reserved[..16]), Ok(frame));
}
#[test]
fn linux_multi_frame_countdown() {
    let before = Sequence {
        frame: 65534,
        local: 255,
        group: 63,
    };
    let payload = [12; 4073];
    let plan = Plan::ipc(Layout::SIT, 129, before, payload.len()).unwrap();
    assert_eq!(plan.count(), 3);
    assert_eq!(plan.wire_len(), 2048 + 2048 + 16);
    assert_eq!(
        plan.after(),
        Sequence {
            frame: 1,
            local: 2,
            group: 0
        }
    );
    let mut store = [0; 4073];
    let mut assembler = Assembler::new(&mut store);
    for (index, config) in [0x8002, 0x8001, 0x4000].into_iter().enumerate() {
        let frame = plan.frame(index as u16, &payload).unwrap();
        assert_eq!(
            frame.header().control(),
            Control::Sit {
                sequence: 65535u16.wrapping_add(index as u16),
                local: index as u8,
                config
            }
        );
        let done = assembler.push(frame).unwrap();
        if index == 2 {
            assert_eq!(done, Some(payload.as_slice()));
            assert_eq!(assembler.pending(), None);
        } else {
            assert_eq!(done, None);
            assert_eq!(assembler.pending(), Some((Protocol::Sit, 129, 0)));
        }
    }
    assert_eq!(plan.header(3), Err(Error::Fragment));
    let full = Plan::ipc(Layout::SIT, 1, before, 2036 * 256).unwrap();
    assert_eq!(full.count(), 256);
    assert_eq!(full.header(0).unwrap().control().remaining(), Some(255));
    assert_eq!(full.header(255).unwrap().control().remaining(), Some(0));
    assert_eq!(full.after().local, 255);
    assert_eq!(
        Plan::ipc(Layout::SIT, 1, before, 2036 * 256 + 1),
        Err(Error::Length)
    );
}
#[test]
fn preserve_partial_on_bad_sequence_or_space() {
    let plan = Plan::new(Layout::SIT, 81, Sequence::default(), 9, 16).unwrap();
    let mut storage = [0; 8];
    let mut join = Assembler::new(&mut storage);
    let frames = |n| plan.frame(n, b"abcdefghi").unwrap();
    assert_eq!(join.push(frames(2)), Err(Error::Fragment));
    assert_eq!(join.push(frames(0)), Ok(None));
    assert_eq!(join.push(frames(0)), Err(Error::Fragment));
    assert_eq!(join.push(frames(2)), Err(Error::Fragment));
    assert_eq!(join.received(), 4);
    let middle = Header::new(
        81,
        Control::Sit {
            sequence: 2,
            local: 2,
            config: 0x101,
        },
        Alignment::Dword,
        4,
    )
    .unwrap();
    assert_eq!(join.push(middle.frame(b"efgh").unwrap()), Ok(None));
    assert_eq!(join.push(frames(2)), Err(Error::Short));
    assert_eq!(join.received(), 8);
    join.reset();
    assert_eq!(join.received(), 0);
    assert_eq!(join.pending(), None);
}
#[test]
fn sipc_short_extended_and_fragments() {
    let short = Plan::ipc(Layout::SIPC5, 235, Sequence::default(), 3).unwrap();
    let mut bytes = [0xff; 8];
    assert_eq!(short.write(b"abc", &mut bytes), Ok(8));
    assert_eq!(bytes, [0xfc, 235, 7, 0, 97, 98, 99, 0]);
    let packed = Frame::parse(Layout::SIPC5, &[0xf8, 17, 5, 0, 0x63]).unwrap();
    assert_eq!(packed.header().layout().alignment, Alignment::None);
    assert_eq!(packed.body(), b"c");
    let ext = Plan::new(Layout::SIPC5, 235, Sequence::default(), 65536, 0).unwrap();
    assert_eq!(ext.header(0).unwrap().write(&mut bytes), Ok(6));
    assert_eq!(bytes[..6], [0xfe, 235, 6, 0, 1, 0]);
    assert_eq!(
        Header::parse(Layout::SIPC5, &bytes).unwrap().wire_len(),
        65544
    );
    let plan = Plan::new(Layout::SIPC5, 235, Sequence::default(), 6, 8).unwrap();
    assert_eq!(plan.count(), 2);
    let mut packet = [0; 16];
    assert_eq!(plan.write(b"abcdef", &mut packet), Ok(16));
    assert_eq!(
        packet,
        [
            0xff, 235, 8, 0, 0x81, 97, 98, 99, 0xff, 235, 8, 0, 1, 100, 101, 102
        ]
    );
    let mut dst = [0; 6];
    let mut join = Assembler::new(&mut dst);
    let (first, tail) = Frame::prefix(Layout::SIPC5, &packet).unwrap();
    assert_eq!(join.push(first), Ok(None));
    assert_eq!(
        join.push(Frame::parse(Layout::SIPC5, tail).unwrap()),
        Ok(Some(b"abcdef".as_slice()))
    );
}
#[test]
fn completed_slot_retention() {
    let mut storage = [0; 6];
    let mut join = Assembler::new(&mut storage);
    assert_eq!(join.capacity(), 6);
    let short = Frame::parse(Layout::SIPC5, &[0xf8, 42, 5, 0, 7]).unwrap();
    let plan = Plan::new(Layout::SIPC5, 42, Sequence::default(), 6, 8).unwrap();
    let frame = |n| plan.frame(n, b"abcdef").unwrap();
    assert_eq!(join.push(short), Ok(Some([7].as_slice())));
    assert_eq!(join.completed(), Some([7].as_slice()));
    let long = Frame::parse(Layout::SIPC5, &[0xf8, 42, 11, 0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    assert_eq!(join.push(long), Err(Error::Short));
    assert_eq!(join.completed(), Some([7].as_slice()));
    assert_eq!(join.push(frame(0)), Ok(None));
    assert_eq!(join.completed(), None);
    assert_eq!(join.push(frame(1)), Ok(Some(b"abcdef".as_slice())));
    assert_eq!(join.completed(), Some(b"abcdef".as_slice()));
    join.reset();
    assert_eq!(join.completed(), None);
}
#[test]
fn malformed_and_oversize() {
    let bad = [0xcd, 0xab, 1, 0, 0, 0xc0, 11, 0, 1, 0, 0, 0];
    assert_eq!(Header::parse(Layout::SIT, &bad), Err(Error::Length));
    assert_eq!(Header::parse(Layout::SIT, &bad[..11]), Err(Error::Short));
    assert_eq!(Header::parse(Layout::SIT, &[0xff; 12]), Err(Error::Sync));
    assert_eq!(
        Header::parse(Layout::SIPC5, &[0xf8, 0, 4, 0]),
        Err(Error::Channel)
    );
    assert_eq!(Header::parse(Layout::SIPC5, &[0xff; 4]), Err(Error::Short));
    assert_eq!(Header::parse(Layout::SIPC5, &[0xfe; 5]), Err(Error::Short));
    assert_eq!(Header::parse(Layout::SIPC5, &[0xf9; 6]), Err(Error::Field));
    assert_eq!(
        Header::parse(Layout::SIPC5, &[0xf8, 9, 2, 0]),
        Err(Error::Length)
    );
    assert_eq!(
        Frame::parse(Layout::SIPC5, &[0xfc, 9, 5, 0, 1]),
        Err(Error::Short)
    );
    assert_eq!(
        Plan::new(Layout::SIT, 1, Sequence::default(), usize::MAX, 0),
        Err(Error::Length)
    );
    assert_eq!(
        Plan::new(Layout::SIPC5, 1, Sequence::default(), 65536, 6),
        Err(Error::Length)
    );
    assert_eq!(
        Plan::new(Layout::SIT, 1, Sequence::default(), 1, 12),
        Err(Error::Length)
    );
    assert_eq!(
        Plan::new(Layout::SIPC5, 1, Sequence::default(), 1, 4),
        Err(Error::Length)
    );
}
#[test]
fn routes_and_magic() {
    assert_eq!(Protocol::Sit.classify(0, true), None);
    assert_eq!(Protocol::Sit.classify(255, true), None);
    assert_eq!(Protocol::Sit.classify(129, true), Some(Kind::Oem));
    assert_eq!(Protocol::Sit.classify(181, true), Some(Kind::Packet));
    assert_eq!(Protocol::Sit.classify(181, false), Some(Kind::Raw));
    assert_eq!(Protocol::Sit.classify(241, true), Some(Kind::Boot));
    assert_eq!(Protocol::Sit.classify(240, true), Some(Kind::GnssBoot));
    assert_eq!(Protocol::Sipc5.classify(241, true), Some(Kind::Formatted));
    assert_eq!(Protocol::Sipc5.classify(245, true), Some(Kind::File));
    assert_eq!(Protocol::Sipc5.classify(10, false), Some(Kind::Packet));
    assert_eq!(Protocol::Sipc5.magic(Mode::Dump), 0x4455_4d50);
    assert_eq!(Protocol::Sit.magic(Mode::Boot), 0xbdbd);
    assert_eq!(Protocol::Sit.magic(Mode::Ipc), 0xaa);
}
#[test]
fn mailbox() {
    assert_eq!(
        Interrupt::decode(0xc8),
        Ok(Interrupt::Command(Command::PhoneStart))
    );
    assert_eq!(Interrupt::Command(Command::InitDone).encode(), 0xcd);
    assert_eq!(
        Interrupt::decode(0x90a2),
        Ok(Interrupt::Data(Flags::SEND_FMT | Flags::REQ_ACK_FMT))
    );
    assert_eq!(Interrupt::decode(0xff), Err(Error::Field));
    assert_eq!(Interrupt::decode(64), Err(Error::Field));
    for word in 0x80..=0xcf {
        if word == 0xc0 {
            continue;
        }
        assert_eq!(Interrupt::decode(word).unwrap().encode(), word);
    }
}
proptest! {
    #[test]
    fn plan_and_join(body in proptest::collection::vec(any::<u8>(),1..=190),sip in any::<bool>(),align in 0u8..3,limit in 13u16..=140,channel in 1u8..=254){
        let layout=Layout{protocol:if sip{Protocol::Sipc5}else{Protocol::Sit},alignment:match align{0=>Alignment::None,1=>Alignment::Word,_=>Alignment::Dword}};
        let plan=Plan::new(layout,channel,Sequence::default(),body.len(),limit).unwrap();
        let mut packet=vec![0x33;plan.wire_len()];
        prop_assert_eq!(plan.write(&body,&mut packet),Ok(plan.wire_len()));
        let mut storage=vec![0;body.len()];
        let mut join=Assembler::new(&mut storage);
        let mut cursor=packet.as_slice();
        for i in 0..plan.count(){
            let (frame,rest)=Frame::prefix(layout,cursor).unwrap();
            prop_assert_eq!(frame,plan.frame(i,&body).unwrap());
            if i+1==plan.count(){prop_assert_eq!(join.push(frame),Ok(Some(body.as_slice())));}
            else{prop_assert_eq!(join.push(frame),Ok(None));}
            cursor=rest;
        }
        prop_assert_eq!(cursor.len(),0);
    }
    #[test]
    fn any_header_prefix(bytes in proptest::collection::vec(any::<u8>(),0..=50)){
        for layout in [Layout::SIT,Layout::SIPC5]{
            if let Ok(h)=Header::parse(layout,bytes.as_slice()){
                let mut dst=[0;12];
                prop_assert_eq!(h.write(&mut dst),Ok(h.size()));
                prop_assert_eq!(Header::parse(layout,&dst),Ok(h));
            }
            if let Ok((frame,tail))=Frame::prefix(layout,&bytes){
                prop_assert_eq!(frame.header().wire_len()+tail.len(),bytes.len());
            }
        }
    }
}
