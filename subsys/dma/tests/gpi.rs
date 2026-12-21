//! GPI immediate transfer data.
use dma::gpi::{Inline, Tx};
use proptest::prelude::*;
proptest! {
    #[test]
    fn inline_payload(data in prop::collection::vec(any::<u8>(),0..17)){
        let immediate=Inline::new(&data);
        prop_assert_eq!(immediate.is_some(),(1..=8).contains(&data.len()));
        if let Some(v)=immediate{
            let (word,len)=v.parts();
            prop_assert_eq!(len as usize,data.len());
            let bytes=word.to_le_bytes();
            prop_assert_eq!(&bytes[..data.len()],&data);
            prop_assert!(bytes[data.len()..].iter().all(|&x|x==0));
            prop_assert_eq!(Tx::Immediate(v).bytes()as usize,data.len());
        }
    }
}
