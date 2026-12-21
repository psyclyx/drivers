//! BAM extended addresses, command elements, segmentation and ownership.
use dma::{
    Error, Invalid,
    bam::{self, Command, Descriptor, Engine, Flags, LIMIT, Pipe},
};
use dma_model::bam::Model;
use hw::{BusAddr, Kind, Segment};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn data(addr: u64, len: u32, flags: Flags) -> Descriptor {
    Descriptor::new(Segment::new(BusAddr(addr), len), flags)
}
#[test]
fn command_elements() {
    let write = Command::write(0x1234_5600, 0x8877_6655, 0x1122_3344);
    assert_eq!(
        write.encode(),
        [
            0, 0x56, 0x34, 0, 0x55, 0x66, 0x77, 0x88, 0x44, 0x33, 0x22, 0x11, 0, 0, 0, 0
        ]
    );
    assert_eq!(write.destination(), None);
    assert_eq!(write.address(), 0x34_5600);
    let read = Command::read(0xfedc_ba98, BusAddr(0x8_7654_3210)).unwrap();
    assert_eq!(
        read.encode(),
        [
            0x98, 0xba, 0xdc, 1, 0x10, 0x32, 0x54, 0x76, 8, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(read.destination(), Some(BusAddr(0x8_7654_3210)));
    assert_eq!(read.value(), None);
    assert_eq!(Command::read(0, BusAddr(3)), None);
    assert_eq!(Command::read(0, BusAddr(LIMIT)), None);
    for i in [3, 8, 12] {
        let mut bytes = read.encode();
        bytes[i] = 0xff;
        assert!(Command::decode(bytes).is_none());
    }
}
#[test]
fn lock_group_and_flags() {
    let cmd = Flags::CMD | Flags::UNLOCK;
    for len in [0, 16, 32] {
        let d = data(0x7_0000_0040, len, cmd);
        let raw = d.encode(Pipe::Consumer).unwrap();
        assert_eq!(raw, [0x40, 0, 0, 0, len as u8, 0, 7, 0xa]);
        assert_eq!(Descriptor::decode(raw), d);
        assert!(d.encode(Pipe::Producer).is_err());
    }
    for flags in [
        Flags::NWD,
        Flags::UNLOCK,
        Flags::LOCK,
        Flags(1),
        Flags(0x100),
        Flags::CMD | Flags::LOCK | Flags::UNLOCK,
        Flags::EOT | Flags::CMD,
    ] {
        assert_eq!(
            data(4, 16, flags).validate(Pipe::Consumer),
            Err(Error::Invalid(Invalid::Descriptor))
        );
    }
    for d in [
        data(4, 15, cmd),
        data(1, 16, cmd),
        data(4, 0, Flags::CMD),
        data(0, 65536, Flags::NONE),
        data(u64::MAX, 2, Flags::NONE),
        data(LIMIT - 3, 4, Flags::NONE),
    ] {
        assert!(d.encode(Pipe::Consumer).is_err());
    }
}
#[test]
fn split_and_preflight() {
    let segments = [
        Segment::new(BusAddr(0x1000), 65_537),
        Segment::new(BusAddr(0x3000), 4),
    ];
    let mut batch = [Descriptor::EMPTY; 4];
    let eot = Flags::EOT | Flags::NWD;
    assert_eq!(bam::scatter_len(&segments, 32704), Ok(4));
    assert_eq!(
        bam::scatter(&segments, 32704, eot, &mut batch[..3]),
        Err(Error::Invalid(Invalid::Capacity))
    );
    assert!(bam::scatter(&segments, 0, eot, &mut batch).is_err());
    assert!(bam::scatter(&segments, 16384, Flags::CMD, &mut batch).is_err());
    let invalid = [segments[0], Segment::new(BusAddr(LIMIT), 1)];
    assert!(bam::scatter(&invalid, 32704, eot, &mut batch).is_err());
    assert_eq!(batch, [Descriptor::EMPTY; 4]);
    assert_eq!(bam::scatter(&segments, 32704, eot, &mut batch), Ok(4));
    assert_eq!(
        batch,
        [
            data(0x1000, 32704, Flags::NONE),
            data(0x8fc0, 32704, Flags::NONE),
            data(0x10f80, 129, Flags::NONE),
            data(0x3000, 4, eot)
        ]
    );
}
#[test]
fn directions_reclaim_independently() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::new(2);
    let rx = Pipe::Producer;
    let tx = Pipe::Consumer;
    let d = data(8, 16, Flags::INT);
    let command = data(16, 16, Flags::CMD);
    s.run(model.start(&s)).unwrap();
    model.submit(&s, tx, &[command, d]).unwrap();
    model.submit(&s, rx, &[d]).unwrap();
    assert_eq!(model.free(tx), 0);
    assert_eq!(model.free(rx), 1);
    assert_eq!(model.submit(&s, tx, &[d]), Err(Kind::Invalid));
    assert_eq!(model.pending(tx).collect::<Vec<_>>(), [command, d]);
    assert_eq!(model.retire(tx, 1, false), Err(Kind::Invalid));
    model.retire(tx, 16, false).unwrap();
    model.retire(rx, 4, true).unwrap();
    assert_eq!(model.free(tx), 0);
    let event = model.poll(&s, rx).unwrap().unwrap();
    assert_eq!(event.bytes, 4);
    assert!(event.flags.contains(Flags::EOT));
    assert_eq!(model.poll(&s, tx).unwrap().unwrap().descriptor, command);
    assert_eq!(model.poll(&s, tx), Ok(None));
    model.inject(Kind::Timeout);
    assert_eq!(s.run(model.stop(&s)), Err(Kind::Timeout));
    assert_eq!(model.free(tx), 1);
    s.run(model.stop(&s)).unwrap();
    assert_eq!(model.free(tx), 0);
    model.vanish();
    assert_eq!(s.run(model.start(&s)), Err(Kind::Gone));
}
proptest! {
    #[test]
    fn command_roundtrip(addr:u32,value:u32,mask:u32,dest in 0..LIMIT/4){
        let write=Command::write(addr,value,mask);
        let read=Command::read(addr,BusAddr(dest*4)).unwrap();
        prop_assert_eq!(write.value(),Some((value,mask)));
        for cmd in [read,write]{
            prop_assert_eq!(Command::decode(cmd.encode()),Some(cmd));
            prop_assert_eq!(cmd.address(),addr&0x00ff_ffff);
        }
    }
    #[test]
    fn scatter_is_contiguous(base in 0..LIMIT-65536,n in 1u32..=65536,max in 256u16..=65535){
        let mut dst=[Descriptor::EMPTY;256];
        let count=bam::scatter(&[Segment::new(BusAddr(base),n)],max,Flags::INT,&mut dst).unwrap();
        let mut addr=base;
        for (i,d) in dst[..count].iter().enumerate(){
            prop_assert_eq!(d.segment.addr,BusAddr(addr));
            prop_assert!((1..=u32::from(max)).contains(&d.segment.len));
            prop_assert_eq!(d.flags.contains(Flags::INT),i+1==count);
            let wire=d.encode(Pipe::Producer).unwrap();
            prop_assert_eq!(Descriptor::decode(wire),*d);
            addr=d.segment.end();
        }
        prop_assert_eq!(addr,base+u64::from(n));
    }
}
