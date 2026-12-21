//! Ring and protocol properties independent of the device model.
use hw::{BusAddr, Segment, dma::HostDma};
use proptest::prelude::*;
use qcom_gsi::{
    Buffers, Channel, ChannelKind, Code, Detected, EventRing, Invalid, Part, Remote, RemoteOp,
    RingBuffers, Slot,
    offload::{Wdi2, WifiRx, Xdci},
    wire::{self, Event},
};
#[test]
fn buffer_geometry_and_metadata_are_preflighted() {
    let dma = |at| HostDma::new([0; 64], BusAddr(at));
    let mut slots = [Slot::new(); 4];
    let mut b = Buffers {
        events: dma(128),
        update: None,
        channels: [RingBuffers {
            channel: Channel::new(1, ChannelKind::Receive, 2),
            ring: dma(64),
            slots: &mut slots,
        }],
    };
    assert_eq!(b.validate(EventRing::new(1)), Ok(()));
    b.update = Some(dma(128));
    assert_eq!(b.validate(EventRing::new(1)), Err(Invalid::Overlap.into()));
    b.update = Some(dma(256));
    b.channels[0].ring = dma(65);
    assert_eq!(b.validate(EventRing::new(1)), Err(Invalid::Ring.into()));
    b.channels[0].ring = dma(128);
    assert_eq!(b.validate(EventRing::new(1)), Err(Invalid::Overlap.into()));
    b.channels[0].ring = dma(320);
    b.channels[0].slots = &mut [];
    assert_eq!(b.validate(EventRing::new(1)), Err(Invalid::Slots.into()));
}
#[test]
fn completion_layout_is_little_endian_and_bounded() {
    let input = [1u8, 2, 3, 4, 5, 6, 7, 8, 9, 10, 3, 4, 0, 0, 0x28, 9];
    let event = Event::decode(&input, 0).unwrap();
    assert_eq!(event.reference, 0x0005_0403_0201);
    assert_eq!(event.length, 0x0a09);
    assert_eq!(event.vector, Some(3));
    assert_eq!(event.code, Code::Buffer);
    for n in 0..16 {
        assert!(Event::decode(&input[..n], 0).is_err());
    }
    assert!(Event::decode(&input, usize::MAX).is_err());
}
proptest! {
#[test]
fn transfer_words(addr in any::<u64>(),length in 0u32..=65540,last in any::<bool>(),irq in any::<bool>()){
let s=Segment::new(BusAddr(addr),length);
let encoded=Part::Data(s).gpi(last,false,irq);
prop_assert_eq!(encoded.is_ok(),(1..=65535).contains(&length)&&addr<=u64::MAX-u64::from(length));
if let Ok(tre)=encoded{
let bytes=tre.bytes();
prop_assert_eq!(&bytes[..8],&addr.to_le_bytes());
prop_assert_eq!(&bytes[8..12],&length.to_le_bytes());
prop_assert_eq!(bytes[12],u8::from(!last));
prop_assert_eq!(bytes[13],if last{if irq{2}else{6}}else{0});
prop_assert_eq!(&bytes[14..],&[2,0]);
}
}
#[test]
fn coalescing_encoding(addr in 0..1u64<<42,cookie in 0..1u64<<41,length in any::<u16>()){
let item=Part::Data(Segment::new(BusAddr(addr),u32::from(length))).gci(cookie);
prop_assert_eq!(item.is_ok(),length!=0&&addr+u64::from(length)<=wire::GCI_LIMIT&&cookie<=wire::COOKIE);
if let Ok(item)=item{
prop_assert_eq!(item.0[0],addr|(u64::from(length)<<48));
prop_assert_eq!(item.0[1],cookie|(8<<48));
}
}
#[test]
fn geometry_reference(addr in any::<u64>(),size in 0u32..=21,offset in 0u32..1<<19){
let len=1<<size;
let range=Segment::new(BusAddr(addr),len);
prop_assert_eq!(wire::ring(range),(5..20).contains(&size)&&addr%u64::from(len)==0&&addr<=u64::MAX-u64::from(len));
let index=wire::index((addr as u32).wrapping_add(offset),addr as u32,len/16);
let valid=(addr as u32).checked_add(offset).is_some()&&offset%16==0&&offset<len;
prop_assert_eq!(index,valid.then_some(offset/16));
}
#[test]
fn firmware_limits_and_routing(params in any::<u32>(),ee in 0u8..32,ch in 0u8..64,secondary in any::<bool>()){
let request=Remote{ee,channel:ch,op:RemoteOp::EnableFlow,secondary};
let word=request.encode();
prop_assert_eq!(word.is_some(),ee<16&&ch<32);
if let Some(raw)=word{prop_assert_eq!(raw,3|(u32::from(ee)<<10)|(u32::from(ch)<<5)|(u32::from(secondary)<<24));}
let d=Detected::decode(params,0);
prop_assert_eq!(d.is_some(),params&0xf8!=0&&params&0x1f00!=0);
}
#[test]
fn peer_scratch_roundtrips(kib in 0u8..64,rid in any::<u8>(),mux in any::<u8>(),metadata in any::<u16>()){
let trbs=Segment::new(BusAddr(0x400),160);
let usb=Xdci{trbs,producer:true,command:BusAddr(0x0a_0000_1210),count:BusAddr(0x0b_0000_0210),resource:rid,kilobytes:kib};
prop_assert_eq!(usb.scratch().is_some(),rid<128&&(1..32).contains(&kib));
if let Some(words)=usb.scratch(){prop_assert_eq!(words[0],0x490|(u32::from(kib)<<27)|(u32::from(rid)<<20));}
let w=Wdi2{transfers:trbs,events:Segment::new(BusAddr(0x1000),256),write_index:BusAddr(0x2400),rx:Some(WifiRx{read_index:BusAddr(0x2600),mux,metadata}),moderation:8};
prop_assert_eq!(w.scratch().unwrap()[2],(u32::from(metadata)<<16)|(u32::from(mux)<<5)|8);
}
}
