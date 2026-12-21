//! Arbitrary field and malformed byte properties.
use proptest::prelude::*;
use q6::{
    Command, Id, Layout, Parameter, Parameters, Service,
    asm::{Block, Boundary, Event, Stream, Timestamp, Transfer},
    avcs::Firmware,
    memory::{Handle, Region},
    pcm::{Channels, Format, Mode, Version},
};
proptest! {
    #[test]
    fn parameter_records_roundtrip(module:u32,instance:u16,id:u32,extended:bool,value in proptest::collection::vec(any::<u8>(),0..64)){
        let layout=if extended{Layout::Instances}else{Layout::Legacy};
        let param=Parameter{id:Id{module,instance:if extended{instance}else{0},parameter:id},data:&value};
        let mut bytes=[0;80];
        let n=param.encode(layout,&mut bytes).unwrap();
        let (parsed,rest)=Parameter::parse(layout,&bytes).unwrap();
        prop_assert_eq!(parsed,param);
        prop_assert_eq!(rest.len(),bytes.len()-n);
    }
    #[test]
    fn hostile_payloads_are_bounded(data in proptest::collection::vec(any::<u8>(),0..96)){
        for layout in [Layout::Legacy,Layout::Instances]{
            let mut records=Parameters::new(layout,&data);
            let mut total=0;
            for item in records.by_ref(){
                let Ok(p)=item else{break};
                total+=layout.bytes()+p.data.len();
            }
            prop_assert!(total<=data.len());
            prop_assert_eq!(records.next(),None);
        }
        if let Ok(view)=Firmware::parse(&data){prop_assert!(20+12*view.services().len()<=data.len());}
        for op in [0x10d99,0x10d9a,0x10c65,0x10bde,0x10ddb]{
            let _=Event::parse(op,&data);
        }
        for version in [Version::V2,Version::V3,Version::V4,Version::V5]{let _=Format::parse(version,&data);}
    }
    #[test]
    fn descriptors_roundtrip(stream in 1u8..=8,session in 1u8..=15,address in 0u64..(1u64<<50),bytes in 1u32..=u32::MAX,sequence:u32,handle in 1u32..=u32::MAX,stamp:u64,frame:bool,last:bool){
        let stream=Stream::new(session,stream).unwrap();
        let block=Block{stream,handle:Handle::new(Service::Asm,handle).unwrap(),region:Region{address:address<<5,bytes},sequence};
        for transfer in [Transfer::Read(block),Transfer::Write(block,Boundary{timestamp:Timestamp::Time(stamp),frame,last})]{
            let mut wire=[0;32];
            let cmd=transfer.encode(&mut wire).unwrap();
            prop_assert_eq!(Transfer::parse(stream,cmd.opcode,&wire[..cmd.len]),Ok(transfer));
        }
    }
    #[test]
    fn pcm_version_roundtrip(n in 1u8..=32,rate in 2000u32..=384_000,big:bool,bits in prop::sample::select(vec![16u16,24,32])){
        let map:Vec<_>=(1..=n).collect();
        let channels=Channels::new(&map).unwrap();
        for (version,word,mode) in [(Version::V2,if bits==24{32}else{bits},Mode::Default),
            (Version::V3,bits,Mode::Default),(Version::V4,bits,Mode::Default),
            (Version::V5,if bits==16{16}else{32},if bits==16{Mode::Q15}else{Mode::Q31})]{
            let fmt=Format{channels,rate,bits,word,big_endian:big&&matches!(version,Version::V4|Version::V5),mode};
            let mut b=[0;48];
            match fmt.encode(version,&mut b){
                Ok(len)=>{
                    prop_assert_eq!(len,version.bytes());
                    prop_assert_eq!(Format::parse(version,&b[..len]),Ok(fmt));
                }
                Err(_)=>prop_assert!((version!=Version::V5&&n>8)||(version==Version::V2&&bits==32)),
            }
        }
    }
}
