//! Generated register stream and encoding checks.
mod common;
use common::*;
use hw::BusAddr;
use pablo_cmdq::{Controller, Frame, Paths, Write, wire::*};
use proptest::prelude::*;

proptest! {
    #[test]
    fn mapping_bounds_match_full_width_math(base in any::<u64>(),span in any::<usize>(),register_base in any::<u32>(),wide in any::<bool>()){
        let mode=if wide{Addressing::Bits36}else{Addressing::Bits32};
        let bytes=(span/80).min(4095)*80;
        let valid=base!=0&&base.is_multiple_of(16)&&bytes>0&&register_base.is_multiple_of(4)
            &&u32::try_from(u64::from(register_base)+65532).is_ok()
            &&u128::from(base)+bytes as u128<=1u128<<if wide{36}else{32};
        prop_assert_eq!(Layout::new(mode,register_base,BusAddr(base),span).is_ok(),valid);
        let small=base&if wide{0xf_ffff_fff0}else{0xffff_fff0};
        if let Ok(l)=Layout::new(mode,register_base&0xffff_0000,BusAddr(small),span){
            prop_assert_eq!(l.bytes(),bytes);
            prop_assert_eq!(l.payload(),l.capacity()*16);
            prop_assert_eq!(mode.decode(mode.encode(BusAddr(small)).unwrap()),BusAddr(small));
        }
    }
    #[test]
    fn hardware_image(ops in prop::collection::vec((0u8..3,0usize..120,prop::collection::vec(any::<u32>(),1..40)),1..24),
        id in any::<u16>()){
        let s=world();
        let mut expected=Vec::new();
        let mut program=Vec::new();
        for (op,off,data) in &ops{
            let reg=LOCAL.at(*off,4);
            match *op{
                0=>{program.push(Write::One(reg,data[0]));expected.push((reg,data[0]));}
                1=>{
                    program.push(Write::Consecutive(reg,data));
                    expected.extend(data.iter().enumerate().map(|(i,&v)|(reg.at(i,4),v)));
                }
                _=>{program.push(Write::Repeat(reg,data));expected.extend(data.iter().map(|&v|(reg,v)));}
            }
        }
        let bytes=pablo_cmdq::loader_bytes(&program[..]).unwrap();
        let mut c=Controller::with_loader(s.mmio(),arena(&s,bytes),0,cfg()).unwrap();
        s.run(c.start(&s)).unwrap();
        let f=Frame::single(id);
        c.submit(&s,f,&program[..]).unwrap();
        prop_assert_eq!(s.run(c.wait(&s)).unwrap().frame,f);
        prop_assert_eq!(s.with_device(|m,_|m.engine().writes.clone()),expected);
        prop_assert_eq!(s.with_device(|m,_|usize::from(m.done()[0].headers))*80,bytes);
    }
    #[test]
    fn header_byte_order_and_type_map(words in 1u8..17, id in any::<u16>(), repeat in any::<bool>(),paired in any::<bool>()){
        let h=Header{words,frame:id,payload:0x1000,register:0,mode:if paired{Mode::Pairs}else if repeat{Mode::Repeat}else{Mode::Increment}};
        let got=h.encode();
        if paired && !words.is_multiple_of(2){prop_assert!(got.is_err());}
        else{
            let raw=got.unwrap();
            let expected=(0..words).fold(0u32,|map,i|map|(1<<(2*i)));
            prop_assert_eq!(raw,[u32::from(id)|((h.mode as u32)<<16),0x1000,0,expected]);
            prop_assert_eq!(Header::decode(raw).unwrap(),h);
            let mut bad=raw;
            bad[3]|=2;
            prop_assert!(Header::decode(bad).is_err());
        }
    }
    #[test]
    fn command_fields(id in any::<u16>(), count in 1u8..=16,groups in any::<u8>(),headers in 0u16..4096){
        let addr=if headers>0{0x1000}else{0};
        let mut events=Vec::new();
        for i in 0..count{
            let mask=pablo_cmdq::wire::groups(groups,i,count).unwrap();
            let c=Command{frame:id,address:addr,headers,groups:mask,index:i};
            let raw=c.encode().unwrap();
            let mode=if headers==0{3}else{1};
            prop_assert_eq!(raw,[addr,u32::from(id)*65536+mode*4096+u32::from(headers),u32::from(i)*256+u32::from(mask)]);
            prop_assert_eq!(Command::decode(raw).unwrap(),c);
            events.push(mask);
        }
        if count>1{
            prop_assert_eq!(events.iter().copied().filter(|&v|v!=0).collect::<Vec<_>>(),vec![1,2]);
        }else{prop_assert_eq!(events,vec![groups]);}
    }
    #[test]
    fn offsets_and_streams(off in 0usize..0x11000,n in 0usize..64,io in any::<[bool;4]>()){
        let valid=off.is_multiple_of(4)&&n>0&&(0..n).all(|i|matches!(off+i*4,0x200..=0x2fc|0x1000..=0xfffc));
        prop_assert_eq!(region(off,n).is_ok(),valid);
        let paths=Paths{input:[io[0],io[1]],output:[io[2],io[3]],synchronize:io[0]};
        prop_assert_eq!(paths.encode().to_le_bytes(),io.map(u8::from));
    }
}
