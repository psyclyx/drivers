//! Round trips and field partition properties.
use cdm::{Command, Interrupt, Span, decode};
use proptest::prelude::*;
proptest! {
    #[test]
    fn dma_range(addr in 0u64..=0x1_0000_0004,len in 0usize..70000){
        let r=Span::new(addr,len);
        prop_assert_eq!(r.is_ok(),addr%4==0&&len%4==0&&len>0&&len<=65536&&addr+len as u64<=1<<32);
        if let Ok(src)=r{
            prop_assert_eq!(src.bytes(),len);
            prop_assert_eq!(u64::from(src.addr()),addr);
        }
    }
    #[test]
    fn irq_selects_one_byte(index in 0u8..8,tag in any::<u8>()){
        let irq=Interrupt::Fifo{index,tag};
        let r=irq.words();
        prop_assert_eq!(r.is_ok(),index<4);
        if let Ok(words)=r{
            prop_assert_eq!(words[1],u32::from(tag)<<(index*8));
            prop_assert_eq!(decode(&words),Ok((Command::Irq(irq),&[][..])));
        }
    }
    #[test]
    fn aligned_random_roundtrip(pairs in prop::collection::vec(any::<[u32;2]>(),1..32)){
        let pairs=pairs.into_iter().map(|[off,val]|[off&0xff_fffc,val]).collect::<Vec<_>>();
        let mut dst=vec![0;1+2*pairs.len()];
        let command=Command::Random(&pairs);
        prop_assert_eq!(command.encode(&mut dst),Ok(dst.len()));
        prop_assert_eq!(decode(&dst),Ok((command,&[][..])));
    }
    #[test]
    fn canonical_prefix(any_words in prop::collection::vec(any::<u32>(),0..20)){
        if let Ok((c,rest))=decode(&any_words){
            let mut dst=[0;20];
            let n=c.encode(&mut dst).unwrap();
            prop_assert_eq!(rest,&any_words[n..]);
            prop_assert_eq!(&dst[..n],&any_words[..n]);
        }
    }
}
