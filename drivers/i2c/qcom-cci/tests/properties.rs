//! Independent packet layouts, capacities and clock conversion.
use proptest::prelude::*;
use qcom_cci::{Operation, Queue, Revision, Speed, Timing, wire};

/// Short queues, the common sizes, and the long queue of CCI 1.10.0.
const REVISIONS: [u32; 3] = [0x1002_0009, 0x2000_0000, 0x100a_0000];

proptest! {
    #[test]
    fn packets_pack_exact_bytes(data in prop::collection::vec(any::<u8>(),0..16),more:bool){
        let p=wire::packet(&data,more);
        let valid=if more{data.len()==11}else{(1..=11).contains(&data.len())};
        prop_assert_eq!(p.is_ok(),valid);
        if let Ok((words,used))=p{
            let mut model=vec![9|if more{0xf0}else{(data.len() as u8)<<4}];
            model.extend(&data);
            prop_assert_eq!(used,model.len().div_ceil(4));
            model.resize(12,0);
            let got:Vec<u8>=words.into_iter().flat_map(u32::to_le_bytes).collect();
            prop_assert_eq!(got,model);
        }
    }

    #[test]
    fn wait_clips_only_if_unrepresentable(hz in prop_oneof![Just(19_200_000u32),Just(37_500_000u32),any::<u32>()],delay in prop_oneof![0u32..20_000_000,any::<u32>()]){
        let cycles=(u128::from(hz)*u128::from(delay)).div_ceil(1_000_000);
        let expected=(1..1<<28).contains(&cycles).then_some((cycles as u32)<<4|2);
        prop_assert_eq!(wire::wait_word(hz,delay).ok(),expected);
    }

    #[test]
    fn read_plan_keeps_tag_and_capacity(len:u16,prefix in 0..=5usize,kind in 0..3usize){
        let rev=Revision::decode(REVISIONS[kind]).unwrap();
        let max=[14,20480,35840][kind];
        let plan=Operation::Read{prefix:&[0;5][..prefix],len:usize::from(len)}.plan(rev,19_200_000);
        prop_assert_eq!(plan.is_ok(),(1..=max).contains(&len)&&prefix<=3);
        if let Ok(p)=plan{
            prop_assert_eq!(p.receive,len);
            prop_assert_eq!(p.queue,Queue::Sync);
            prop_assert_eq!(p.words,4+u32::from(prefix!=0));
            prop_assert_eq!(wire::read_words(len),(u32::from(len)+1).div_ceil(4));
        }
    }

    #[test]
    fn write_plan_matches_sequencer(len in 0..=4096usize,kind in 0..3usize){
        let rev=Revision::decode(REVISIONS[kind]).unwrap();
        let bytes=&[1;4096][..len];
        let capacity=[64,128,1024][kind];
        let mut count=2;
        let mut valid=len>0;
        let mut chunks=bytes.chunks(11).peekable();
        while let Some(packet)=chunks.next(){
            if chunks.peek().is_some()&&capacity<=count+8{valid=false;}
            count+=(packet.len()+1).div_ceil(4);
        }
        count+=2;
        let plan=Operation::Write(bytes).plan(rev,37_500_000);
        prop_assert_eq!(plan.is_ok(),valid&&count<=capacity);
        if let Ok(p)=plan{prop_assert_eq!(p.words,count as u32);}
    }

    #[test]
    fn timing_fields_are_disjoint(high:u16,low:u16,spike:u8,hold:u8,stretch:bool){
        let base=Timing::linux(37_500_000,Speed::Fast).unwrap();
        let t=Timing{high,low,spike,read_hold:hold,stretch,..base};
        let words=t.words();
        prop_assert_eq!(words.is_ok(),high>0&&low>0&&spike<16&&hold<16);
        if let Ok(w)=words{
            prop_assert_eq!(w[0],u32::from(high)*65536+u32::from(low));
            prop_assert_eq!(w[4],u32::from(stretch)*256+u32::from(hold)*16+u32::from(spike));
        }
    }
}
