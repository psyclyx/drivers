//! Device aperture, packing and scheduler invariants.
use hw::{BusAddr, Segment, dma::memory::Protected, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_ope::{Layout, Location, Pack, Plane, Pp, Read, Unpack, Work, Write, regs};

proptest! {
    #[test]
    fn aperture_disjoint(a in any::<u32>(),b in any::<u32>(),alen in any::<u32>(),blen in any::<u32>()){
        let a=u64::from(a&!63);
        let b=u64::from(b&!63);
        let ae=a+u64::from(alen);
        let be=b+u64::from(blen);
        let ok=Layout::new(a,alen as usize,b,blen as usize).is_ok();
        let ctrl=qcom_ope::Controller::secure(
            ZeroMmio,
            Protected::new(a,Segment::new(BusAddr(a),alen)),
            Protected::new(b,Segment::new(BusAddr(b),blen)),
            qcom_ope::Config::default());
        prop_assert_eq!(ok,ctrl.is_ok());
        match ctrl {
            Ok(c) => prop_assert!(c.layout().is_protected()),
            Err((_,input,output)) => prop_assert_eq!((input.into_inner(),output.into_inner()),(a,b)),
        }
        prop_assert_eq!(ok,alen>0&&blen>0&&ae<=1<<32&&be<=1<<32&&(ae<=b||be<=a));
    }
    #[test]
    fn read_span_checked(at in any::<u32>(),w in any::<u16>(),h in any::<u16>(),stride in any::<u32>()){
        let plane=Plane::new(at,w,h,stride);
        let end=Read::new(plane,Unpack::Plain16).end();
        let n=u64::from(at)+u64::from(h.saturating_sub(1))*u64::from(stride)+2*u64::from(w);
        prop_assert_eq!(end.is_ok(),h!=0&&w!=0&&stride>=2*u32::from(w)&&n<1<<32);
        if let Ok(v)=end{prop_assert_eq!(u64::from(v),n);}
        prop_assert_eq!(plane.write_size().rotate_left(16),plane.read_size());
    }
    #[test]
    fn output_offset_must_align(w in any::<u16>(),x in any::<u16>()){
        let mut output=Write::new(Plane::new(0,w,1,200_000),Pack::Mipi12);
        output.x_init=x;
        prop_assert_eq!(output.end().is_ok(),w!=0&&w%2==0&&x%2==0);
    }
    #[test]
    fn pp_offsets_bounded(block in 0u8..=64,byte in 0u16..=1200){
        if let Ok(p)=Pp::new(block,byte){
            prop_assert_eq!(p.offset()%4,0);
            prop_assert!(p.offset()<regs::RD_VERSION.offset as u32);
            prop_assert!(p.offset()>regs::PP_BANK.offset as u32+Pp::status(block).unwrap());
        }
    }
    #[test]
    fn stripe_groups(count in 0usize..=49,idx in 0usize..=49){
        let loc=Location::at(idx,count);
        prop_assert_eq!(loc.is_ok(),idx<count&&count<=48);
        if let Ok((period,pattern))=Work::sampling(count){
            prop_assert_eq!(pattern.count_ones(),1);
            prop_assert_eq!(pattern.trailing_zeros()+1,period);
        }else{prop_assert!(count==0||count>32);}
    }
}
