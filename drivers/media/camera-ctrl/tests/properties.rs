//! Camera word widths, focus bounds and request identifiers.
use camera_ctrl::{Addressing, Frame, FrameQueue, Identity, Motor, Register, Width};
use proptest::prelude::*;
fn width(n: u8) -> Width {
    match n & 3 {
        0 => Width::U8,
        1 => Width::U16,
        2 => Width::U24,
        _ => Width::U32,
    }
}
proptest! {
    #[test]
    fn all_big_endian_widths(n in any::<u8>(),raw in any::<u32>(),mask in any::<u32>()){
        let w=width(n);
        let word=raw&w.mask();
        let p=w.pack(word).unwrap();
        prop_assert_eq!(p.bytes().len(),w.bytes());
        prop_assert_eq!(w.unpack(p.bytes()),Ok(word));
        prop_assert_eq!(w.pack(raw).is_ok(),word==raw);
        let id=Identity{reg:Register::new(0,w),mask:mask&w.mask(),expected:0};
        prop_assert_eq!(id.extract(raw)<<id.effective().trailing_zeros(),raw&id.effective());
    }

    #[test]
    fn full_window_or_precise_error(offset in any::<u32>(),len in any::<u32>(),last in any::<u32>()){
        let m=Addressing::Linear;
        let valid=len!=0&&u64::from(offset)+u64::from(len)<=u64::from(last)+1;
        prop_assert_eq!(m.check(offset,len as usize,last,16).is_ok(),valid);
        if valid{prop_assert!(m.next(offset,len as usize-1).unwrap()<=last);}
    }

    #[test]
    fn steps_converge(a in any::<u16>(),b in any::<u16>(),step in 1u16..=u16::MAX){
        let motor=Motor{step,..Motor::DW9807};
        let p=motor.next(a,b);
        prop_assert_eq!(p.abs_diff(b),a.abs_diff(b).saturating_sub(step));
    }

    #[test]
    fn modulo_never_confuses_two_requests(id in 1u64..=u64::MAX,other in any::<u64>()){
        let mut q=FrameQueue::<5>::new();
        q.enqueue(Frame{id,hold:None,commands:&[]}).unwrap();
        prop_assert_eq!(q.take(other).is_some(),id==other);
        prop_assert_eq!(q.take(id).is_some(),id!=other);
    }
}
