//! Independent field, memory sizing and schedule checks.
use csi2::{Bayer, Raw};
use proptest::prelude::*;
use qcom_tfe::{
    Block, Camif, Config, Events, Format, Layout, Path, Paths, Pattern, Port, Sampling, Stream,
    Sync,
};
proptest! {
    #[test]
    fn rdi_sizing(width in any::<u16>(),height in any::<u16>(),stride in 1u32..200_000){
        let line=Stream::new(Port::Rdi2,Format::Mipi(Raw::Bits10),width,height,stride);
        let active=u32::from(width)*10/8;
        let bytes=u64::from(stride)*u64::from(height);
        let valid=width>0&&width%4==0&&height>0&&stride%8==0&&stride>=active&&bytes<1<<32;
        let result=line.geometry();
        prop_assert_eq!(result.is_ok(),valid);
        if let Ok(g)=result{
            prop_assert_eq!(u64::from(g.bytes),bytes);
            prop_assert_eq!(g.size>>16,u32::from(height));
            prop_assert_eq!(g.size&65535,active.div_ceil(8));
        }
    }
    #[test]
    fn frame_slots_are_disjoint(width in 1u16..2048,height in 1u16..1024,slots in 2u8..=8){
        let stride=u32::from(width).next_multiple_of(8);
        let line=Stream::new(Port::Rdi1,Format::Bytes,width,height,stride);
        let mut config=Config::new(slots).output(line).unwrap().output(Stream::statistics(Port::Focus,72)).unwrap();
        config.camif=Some(Camif::new(Pattern::Bayer(Bayer::Rggb),height,0));
        let l=config.layout().unwrap();
        let stats=l.plane(Port::Focus).unwrap();
        let raw=l.plane(Port::Rdi1).unwrap();
        prop_assert_eq!(l.bytes,l.slot_bytes*usize::from(slots));
        prop_assert_eq!(raw.offset%64,0);
        prop_assert!(stats.offset+stats.geometry.bytes as usize<=raw.offset);
        prop_assert!(raw.offset+raw.geometry.bytes as usize<=l.slot_bytes);
        prop_assert_eq!(l.selection(Paths::RDI1).unwrap().1,4);
    }
    #[test]
    fn protected_slots_are_dense_and_disjoint(width in 1u16..2048,height in 1u16..1024,slots in 2u8..=8, stats in 1u32..1024,second in any::<bool>()){
        let stride=u32::from(width).next_multiple_of(8);
        let mut cfg=Config::new(slots).output(Stream::new(Port::Rdi1,Format::Bytes,width,height,stride)).unwrap()
            .output(Stream::statistics(Port::Focus,stats*8)).unwrap()
            .output(Stream::statistics(Port::Exposure,32)).unwrap();
        if second {
            cfg=cfg.output(Stream::new(Port::Rdi2,Format::Bytes,width,height,stride)).unwrap();
        }
        cfg.camif=Some(Camif::new(Pattern::Bayer(Bayer::Rggb),height,0));
        let layout=cfg.secure_layout().unwrap();
        let image=(stride*height as u32).next_multiple_of(64) as usize;
        let metadata=(stats*8).next_multiple_of(64) as usize+64;
        let strides=[metadata,image*(1+usize::from(second))].map(|n|n.next_multiple_of(Layout::GRAIN));
        prop_assert_eq!(layout.protected_bytes(),strides[1]*slots as usize);
        prop_assert_eq!(layout.mapped_bytes(),strides[0]*slots as usize);
        prop_assert!(layout.bytes>=cfg.layout().unwrap().bytes);
        for slot in 0..slots{
            let mut ends=strides.map(|n|n*slot as usize);
            for p in layout.planes(){
                let index=usize::from(layout.protected(p.port));
                let address=slot as usize*layout.stride(p.port)+p.offset;
                prop_assert_eq!(address,ends[index]);
                prop_assert_eq!(layout.stride(p.port),strides[index]);
                ends[index]+=p.geometry.bytes.next_multiple_of(64) as usize;
            }
        }
    }
    #[test]
    fn cyclic_capture_and_notify(n in 1u8..=32,f in any::<u32>(),i in any::<u32>()){
        let mask=u32::MAX>>(32-n);
        let frames=f&mask;
        let interrupts=i&frames;
        let captured=(0..n).filter(|j|frames&(1<<j)!=0).map(|j|interrupts&(1<<j)!=0).collect::<Vec<_>>();
        let valid=!captured.is_empty()&&captured.iter().zip(captured.iter().cycle().skip(1)).all(|(a,b)|*a||*b);
        let result=Sampling{period:n,frames,interrupts}.words();
        prop_assert_eq!(result.is_ok(),valid);
        if let Ok(w)=result{prop_assert_eq!(w,[u32::from(n-1),frames,u32::from(n-1),interrupts]);}
    }
    #[test]
    fn groups_and_events(status in any::<u32>(),bus in any::<u32>(),active in 0u8..16,n in 0usize..11){
        let port=Port::ALL[n];
        prop_assert_eq!(port.group(),[0,1,2,2,3,3,4,5,6,7,7][n]);
        prop_assert_eq!(port.rup(),n.saturating_sub(6).min(3)as u8);
        let e=Events::decode(status,bus,Paths(active));
        for path in Path::ALL{
            let bits=if active&(1<<path as u8)!=0{(status>>(4*path as u8))&15}else{0};
            prop_assert_eq!(e.sof.contains(path.flag()),bits&1!=0);
            prop_assert_eq!(e.epoch[1].contains(path.flag()),bits&8!=0);
        }
        prop_assert_eq!(u32::from(e.updates),bus&15);
    }
    #[test]
    fn epochs_and_sync(lines in 1u16..=u16::MAX,blank in any::<u16>(),source in 0u8..5,groups in any::<u8>()){
        let c=Camif{sync:Sync::Slave(source),..Camif::new(Pattern::Bayer(Bayer::Bggr),lines,blank)};
        let end=u32::from(lines)-1;
        prop_assert_eq!(c.epoch().unwrap()>>16,u32::midpoint(end,u32::from(blank)).min(end));
        prop_assert_eq!(c.core().is_ok(),source<3);
        let [first,second]=c.sync.composite(groups);
        prop_assert_eq!(first,second|(second<<16));
        prop_assert_eq!(second,u32::from(groups));
    }
    #[test]
    fn tuning_isolation(off in 0u32..0x5000){
        let banks=Block::ALL.iter().filter(|b|b.contains(off)).count();
        prop_assert!(banks<=1);
        if banks!=0{
            prop_assert!(off%4==0);
            prop_assert!((0x2660..0x3900).contains(&off));
        }
    }
}
