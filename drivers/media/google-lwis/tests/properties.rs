//! Register placement, response spans and the Zuma event namespaces.
use google_lwis::{
    Entry, Invalid, Mapping, Need, Read, Register, Registers, Span, Width,
    regs::Field,
    zuma::{self, isp_fe},
};
use hw::BusAddr;
use proptest::prelude::*;

#[test]
fn all_named_events_have_unique_device_local_codes() {
    let mut instances = 0;
    let mut events = 0;
    for groups in [
        zuma::be_core::GROUPS,
        zuma::gdc::GROUPS,
        zuma::gse::GROUPS,
        zuma::gtnr_align::GROUPS,
        zuma::gtnr_merge::GROUPS,
        isp_fe::GROUPS,
        zuma::lme::GROUPS,
        zuma::mcsc::GROUPS,
        zuma::tof::GROUPS,
    ] {
        let mut base = 0;
        for &g in groups {
            assert!(g.mapping(g.count()).is_none());
            assert!(g.select(0, 0, 0).is_none());
            for i in 0..g.count() {
                assert_eq!(g.base(i), Some(base));
                let mapping = g.mapping(i).unwrap();
                assert_eq!(mapping.bits(), u64::from(g.bits()));
                for bit in 0..32 {
                    let event = g.event(9, i, bit);
                    if g.bits() & (1 << bit) == 0 {
                        assert!(event.is_none());
                        continue;
                    }
                    let code = base + u32::from(bit);
                    assert_eq!(
                        event.unwrap().raw(),
                        0x2000_0009_0000_0000 | u64::from(code)
                    );
                    assert_eq!(mapping.bit(code), Some(bit));
                    assert_eq!(mapping.route(bit).unwrap().code, code);
                    events += 1;
                }
                instances += 1;
                base += 32;
            }
        }
    }
    assert_eq!((instances, events), (232, 2586));
}

#[test]
fn receiver_offsets_and_reserved_holes() {
    assert_eq!(zuma::csis(12, 1, 0).err(), Some(Invalid::Bank(12).into()));
    for offset in [1, usize::MAX - 7] {
        assert_eq!(
            zuma::csis(0, 1, offset).err(),
            Some(Invalid::Offset(offset).into())
        );
    }
    let banks = zuma::csis(11, 2, 0x500).unwrap();
    let fe = banks[3];
    assert_eq!(
        fe.registers,
        Some(Registers::w1c(Register::dword(2, 0x52c), 0x528))
    );
    assert_eq!(fe.mapping.route(31).unwrap().code, 6463);
    assert_eq!(banks[0].mapping.bits(), 0x01ff_f1ff);
    assert!(isp_fe::CSIS_INT0.select(0, 1 << 10, 0).is_none());
    assert!(isp_fe::CSIS_INT1.select(0, 7, 8).is_none());
    let selected = isp_fe::CSIS_INT1.select(0, 0x7f, 0x78).unwrap();
    assert!(!selected.route(2).unwrap().critical);
    assert!(selected.route(3).unwrap().critical);
}

#[test]
fn size_accounting_detects_wrap() {
    let start = Register::dword(0, 0);
    let inputs = [
        Entry::ReadBatch {
            start,
            bytes: usize::MAX,
        },
        Entry::Read(start),
    ];
    assert_eq!(Need::for_entries(&inputs), Err(Invalid::Results.into()));
    let bad = Read {
        start: usize::MAX,
        bytes: 4,
        ..Read::EMPTY
    };
    assert!(bad.scalar(&[1; 4]).is_none());
}

fn width(i: u8) -> Width {
    match i & 3 {
        0 => Width::W8,
        1 => Width::W16,
        2 => Width::W32,
        _ => Width::W64,
    }
}
proptest! {
    #[test]
    fn byte_placement(native in any::<u8>(), field in any::<u8>(), off in 0usize..40, old in any::<u64>(), selected in any::<u64>(), value in any::<u64>()){
        let (n,f)=(width(native),width(field));
        let result=Field::new(32,n,off,f);
        let within=off%n.bytes()+f.bytes()<=n.bytes() && off<32;
        prop_assert_eq!(result.is_ok(),within);
        if let Ok(r)=result{
            let shift=(off%n.bytes())*8;
            let mask=selected&google_lwis::regs::mask(f);
            let word=r.replace(old,selected,value);
            prop_assert_eq!(r.offset,off-off%n.bytes());
            prop_assert_eq!(word&!(mask<<shift),old&!(mask<<shift));
            prop_assert_eq!(r.get(word)&mask,value&mask);
        }
    }

    #[test]
    fn mask_and_unmask(bits in any::<u64>(), enabled in any::<u64>(), inverted in any::<bool>()){
        let r=Registers{inverted,..Registers::w1c(Register::dword(0,8),4)};
        let phys=r.physical(enabled,bits);
        prop_assert_eq!(phys&!bits,0);
        prop_assert_eq!(r.physical(phys,bits),enabled&bits);
    }

    #[test]
    fn linear_event_inverse(base in any::<u32>(),bits in any::<u64>(),index in 0u8..80){
        let m=Mapping::linear(base,bits);
        if let Some(r)=m.route(index){
            prop_assert_eq!(r.code,base+u32::from(index));
            prop_assert_eq!(m.bit(r.code),Some(index));
        }else if let Some(code)=base.checked_add(u32::from(index)){
            prop_assert!(m.bit(code).is_none());
        }
    }

    #[test]
    fn address_span(base in any::<u64>(),capacity in any::<usize>(),offset in any::<usize>(),len in any::<usize>()){
        let end=offset as u128+len as u128;
        let expected=len!=0&&end<=capacity as u128 && u128::from(base)+end<=1u128<<64;
        prop_assert_eq!(Span::new(BusAddr(base),capacity,offset,len).is_ok(),expected);
    }
}

proptest! {
    #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
    #[test]
    fn mapping_eligibility_and_physical_buffer_return(
        rights in 0u32..64,direction in 0u8..3,offset in 0u64..0x2400,
    ){
        use google_lwis::{Buffer,Direction};
        use hw::{DmaBuffer,NopHal,dma::HostDma};
        use iommu::{Prot,lease::{Lease, Mapping}};
        use iommu_model::{Channel,Space};
        use sim::{Sim,FlatRegs,DMA_BASE};
        let (dir,bits)=match direction {
            0=>(Direction::FromDevice,2),
            1=>(Direction::ToDevice,1),
            _=>(Direction::Bidirectional,3),
        };
        let rights=if Prot(rights).grants_access(){rights}else{rights|1};
        let rights=if rights&16!=0{rights&!4}else{rights};
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let h=NopHal::new();
        let mut domain=Space::default();
        let mut channel=Channel::default();
        let plan=[Mapping{iova:0x8000,pa:0x21000,len:8192,prot:Prot(rights)}];
        let mut lease=Lease::new(&domain,&plan).unwrap();
        let initial=BusAddr(plan[0].pa+offset);
        let dma=HostDma::new(vec![0;256],initial);
        let dma=Buffer::from_lease(dma,dir,&lease,&domain,0).err().unwrap();
        s.run(lease.activate(&h,&mut domain,&mut channel)).unwrap();
        let mapped=Buffer::from_lease(dma,dir,&lease,&domain,0);
        let expected=rights&bits==bits && rights&0x30==0 && offset+256<=8192;
        prop_assert_eq!(mapped.is_ok(),expected);
        let dma=match mapped {
            Ok(buffer)=>{
                prop_assert_eq!(buffer.direction(),dir);
                prop_assert_eq!(buffer.span(0,256).unwrap().address(),BusAddr(0x8000+offset));
                buffer.into_buffers().into_inner()
            }
            Err(dma)=>dma,
        };
        s.run(lease.release(&h,&mut domain,&mut channel)).unwrap();
        let dma=Buffer::from_lease(dma,dir,&lease,&domain,0).err().unwrap();
        prop_assert_eq!(dma.bus_addr(),initial);
    }

    #[test]
    fn sysmmu_fault_wire_fields(iova in any::<u64>(),pasid in prop::option::of(any::<u32>())){
        use google_lwis::platform::dpm::PageFault;
        let event=PageFault::from_sysmmu(iommu::Fault{
            device:7,iova,access:iommu::Access::Read,reason:iommu::Reason::Permission,pasid,code:2,
        });
        let payload=event.payload();
        prop_assert_eq!(&payload[..8],&iova.to_le_bytes());
        prop_assert_eq!(&payload[8..],&u64::from(pasid.unwrap_or(0)!=0).to_le_bytes());
    }
}
