//! Packet processor packed layout and upper address bits.
use cpif::{
    Error,
    pktproc::{Address, CP_PADDING, End, Lro, Queue, Rx, RxFormat, RxInfo, Status, Tx, TxInfo},
};
use proptest::prelude::*;

#[test]
fn queue_info_and_addresses() {
    let rx = RxInfo::new(4, RxFormat::Socket, true, 1584).unwrap();
    assert_eq!(rx.0, 0x63054);
    assert_eq!(
        RxInfo::new(5, RxFormat::Ring, false, 1024),
        Err(Error::Field)
    );
    assert_eq!(TxInfo(0xffff_fff0).queues(2).unwrap().0, 0xffff_fff2);
    let info = Queue {
        descriptors: 0xc_1234_5600,
        count: 33,
        buffers: 0xd_aabb_cc00,
        fore: 32,
        rear: 0,
    };
    let wire = info.encode(Address::Bits36).unwrap();
    assert_eq!(
        wire,
        [
            0x60, 0x45, 0x23, 0xc1, 33, 0, 0, 0, 0xc0, 0xbc, 0xab, 0xda, 32, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(Queue::parse(Address::Bits36, &wire), Ok(info));
    assert_eq!(
        Queue::parse(Address::Bits36, &wire[..19]),
        Err(Error::Short)
    );
    assert_eq!(info.encode(Address::Bits32), Err(Error::Field));
    assert_eq!(Address::Bits36.encode(1), Err(Error::Field));
    assert_eq!(Address::Bits36.encode(1 << 36), Err(Error::Field));
    assert_eq!(Queue { rear: 33, ..info }.validate(), Err(Error::Field));
}
#[test]
fn quota_marks_and_cp_termination() {
    let e = TxInfo(0).end(0x1234_0003).unwrap();
    let marked = (0..8).filter(|&i| e.mark(i, 8)).collect::<Vec<_>>();
    assert_eq!(marked, [2, 5, 7]);
    assert!(!e.mark(8, 8));
    assert!(!e.mark(0, 0));
    assert_eq!(TxInfo(1 << 24).end(0), Ok(End::Peer));
    assert!(!End::Peer.mark(7, 8));
    assert_eq!(TxInfo(0).end(0), Err(Error::Field));
}
#[test]
fn socket_offer_and_completion() {
    let address = 0xb_1234_5678;
    let offer = Rx::offer(address, 0, 5).unwrap();
    assert_eq!(
        offer,
        [
            0x78, 0x56, 0x34, 0x12, 11, 128, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(Rx::offer(address, 3, 5).unwrap()[5], 0);
    assert_eq!(Rx::offer(address, 4, 5).unwrap()[5], 8);
    assert_eq!(Rx::offer(address, 5, 5), Err(Error::Field));
    let mut wire = offer;
    let rx = Rx {
        address,
        control: 128,
        channel: 181,
        length: 500,
        filter: 0x1234,
        information: 0xe501,
        itg: 2,
        status: Status::DONE | Status::TCPC | Status::IPCS,
        clat: 3,
        lro: Lro::ON | Lro::FIRST,
    };
    assert_eq!(rx.write(RxFormat::Socket, &mut wire), Ok(16));
    assert_eq!(
        wire,
        [
            0x78, 0x56, 0x34, 0x12, 11, 128, 97, 0x74, 244, 1, 0x34, 0x12, 1, 229, 181, 0x20
        ]
    );
    assert_eq!(Rx::parse(RxFormat::Socket, &wire), Ok(rx));
    wire[4] |= 0x10;
    assert_eq!(Rx::parse(RxFormat::Socket, &wire), Err(Error::Field));
    assert_eq!(Rx::parse(RxFormat::Ring, &wire), Err(Error::Short));
    assert_eq!(rx.write(RxFormat::Ring, &mut [0; 24]), Err(Error::Field));
}
#[test]
fn ring_layout_and_checksum() {
    let rx = Rx {
        address: 0xffab_1234,
        channel: 12,
        length: 100,
        filter: 0x3050,
        information: 0x2345_9876,
        status: Status::DONE | Status::TCPC | Status::IPCS,
        ..Rx::default()
    };
    let mut bytes = [0xff; 24];
    assert_eq!(rx.write(RxFormat::Ring, &mut bytes), Ok(24));
    assert_eq!(
        bytes,
        [
            0x34, 0x12, 0xab, 0xff, 0x76, 0x98, 0x45, 0x23, 0, 0, 0, 0, 0, 0, 0x50, 0x30, 100, 0,
            12, 0, 97, 0, 0, 0
        ]
    );
    assert_eq!(Rx::parse(RxFormat::Ring, &bytes), Ok(rx));
    assert!(rx.status.checksum_ok());
    for bad in [Status::IGNR, Status::TCPCF, Status::IPCSF] {
        assert!(!(rx.status | bad).checksum_ok());
    }
    assert!(!rx.status.without(Status::IPCS).checksum_ok());
    assert!(!rx.status.without(Status::TCPC).checksum_ok());
}
#[test]
fn uplink_fields() {
    let mut tx = Tx::single(0xd_1122_3344, 182, 133, true).unwrap();
    tx.last = true;
    tx.pbp = 0x4a01;
    let bytes = tx.encode().unwrap();
    assert_eq!(
        bytes,
        [
            209, 0, 0, 0, 209, 0, 0, 0, 0x44, 0x33, 0x22, 0x11, 13, 0, 1, 0x4a, 1, 0, 0, 0, 0, 182,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(Tx::parse(&bytes), Ok(tx));
    assert_eq!(Tx::parse(&bytes[..31]), Err(Error::Short));
    assert_eq!(Tx::single(1 << 36, 1, 1, false), Err(Error::Field));
    assert_eq!(Tx::single(0, 1, 0xf_ffff, true), Err(Error::Length));
    assert_eq!(Tx::single(0, 255, 100, true), Err(Error::Channel));
}
proptest! {
    #[test]
    fn socket_roundtrip(address in 0u64..1<<36,length in any::<u16>(),status in any::<u8>(),control in any::<u8>(),channel in any::<u8>(),lro in 0u8..32,clat in 0u8..=3,itg in 0u8..=3){
        let rx=Rx{address,length,status:Status(status),control,channel,lro:Lro(lro),clat,itg,..Rx::default()};
        let mut wire=[0;16];
        rx.write(RxFormat::Socket,&mut wire).unwrap();
        prop_assert_eq!(Rx::parse(RxFormat::Socket,&wire),Ok(rx));
    }
    #[test]
    fn uplink_roundtrip(address in 0u64..1<<36,channel in 1u8..=254,n in 1usize..=65535,pad in any::<bool>()){
        let tx=Tx::single(address,channel,n,pad).unwrap();
        let wire=tx.encode().unwrap();
        prop_assert_eq!(tx.length,n as u32+if pad{CP_PADDING}else{0});
        prop_assert_eq!(Tx::parse(&wire),Ok(tx));
        prop_assert_eq!(tx.channel(),channel);
    }
}
