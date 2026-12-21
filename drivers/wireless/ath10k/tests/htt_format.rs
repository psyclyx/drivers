//! HTT wire properties.
use ath10k::htt::{
    Aggregation, Encapsulation, Event, Info, Layout, Options, Packet, Reorder, wire,
};
use hw::{BusAddr, ByteSource, Segment};
use proptest::prelude::*;

proptest! {
    #[test]
    fn decode_arbitrary_bytes(bytes in proptest::collection::vec(any::<u8>(),0..512), offset:usize){
        match Event::parse(&bytes){
            Ok(Event::Tx(batch))=>{
                let mut n=0u8;
                for completion in batch.records(){
                    let base=4+usize::from(n)*2;
                    prop_assert_eq!(completion.id,bytes.u16_at(base));
                    prop_assert_eq!(completion.ack_rssi.is_some(),bytes[3]&8!=0);
                    n+=1;
                }
                prop_assert_eq!(n,bytes[2]);
            }
            Ok(Event::Ordered(batch))=>{
                for (i,record) in batch.records().enumerate(){
                    prop_assert_eq!(record.addr.0,bytes.u64_at(8+i*12));
                }
                prop_assert_eq!(batch.records().len(),usize::from(bytes.u16_at(6)));
            }
            _=>{}
        }
        for off in [0,offset]{
            if let Ok(info)=Info::decode(bytes.as_slice(),off){
                prop_assert!(info.len<16384);
                prop_assert!(off+wire::offset::PAYLOAD<=bytes.len());
                if let Ok(n)=info.ethernet(&bytes,&mut [0u8;512]){
                    prop_assert!((14..=512).contains(&n));
                }
            }
            if let Ok(info)=Info::offload(bytes.as_slice(),off){
                prop_assert!(info.offloaded);
                prop_assert_eq!(info.len,bytes.u16_at(off));
            }
        }
    }

    #[test]
    fn packet_extent(len in 14u16..=65535, vdev in 0u8..64, addr in 0..0x7_fffe_0000u64,checksum:bool){
        let seg=[Segment::new(BusAddr(addr),u32::from(len).next_multiple_of(4))];
        let item=Packet{len,fragments:&seg,vdev,tid:16,mode:Encapsulation::Ethernet,options:Options::NO_AGGR,checksum,frequency:None};
        let out=item.encode(99,BusAddr(0x2000)).unwrap();
        prop_assert_eq!(out.command.u16_at(2)&63,u16::from(vdev));
        prop_assert_eq!(out.command.u16_at(6),99);
        prop_assert_eq!(out.command.u64_at(8),0x2000);
        prop_assert_eq!(out.prefetch.len,u32::from(len.min(50)).next_multiple_of(4));
        prop_assert_eq!(out.extension.u16_at(30),len);
        prop_assert_eq!(out.extension.u64_at(24)&0xffff_ffff_ffff,addr);
        prop_assert_eq!(out.extension.u32_at(12)!=0,checksum);
    }

    #[test]
    fn ring_layout(shift in 1u32..=15,fill:u16,ampdu:u8,amsdu:u8){
        let entries=1u16<<shift;
        let l=Layout{entries,fill,reorder:Reorder::Firmware};
        prop_assert_eq!(l.valid(),(7..=11).contains(&shift)&&fill>0&&fill<entries);
        prop_assert_eq!(l.bytes(),usize::from(entries)*8+usize::from(fill)*2048);
        let b=wire::ring(BusAddr(0x80),BusAddr(0x1000),entries,fill);
        prop_assert_eq!(b.is_ok(),(7..=11).contains(&shift)&&fill<entries);
        if let Ok(bytes)=b{
            prop_assert_eq!([bytes.u16_at(20),bytes.u16_at(22),bytes.u16_at(24),bytes.u16_at(26)],[entries,2048,0xffff,fill]);
        }
        let limit=Aggregation{ampdu,amsdu}.command();
        prop_assert_eq!(limit.is_ok(),(1..=64).contains(&ampdu)&&(1..=31).contains(&amsdu));
    }
}
