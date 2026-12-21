//! Fragment geometry, cursor and signal reference models.
use proptest::prelude::*;
use qcom_glink::{
    Signals, fifo,
    wire::{self, Header},
};
proptest! {
#[test]
fn fifo_reference(depth in 7usize..=16384,producer in any::<u16>(),consumer in any::<u16>()){
let head=usize::from(producer)%depth;
let tail=usize::from(consumer)%depth;
prop_assert_eq!(fifo::available(depth*8,head*8,tail*8),Some((head+depth-tail)%depth*8));
prop_assert_eq!(fifo::available(depth*8,head*8+4,tail*8),None);
}
#[test]
fn arbitrary_command(raw in any::<[u8;8]>()){
if let Ok(command)=Header::decode(raw){
prop_assert_eq!(command.bytes(),raw);
prop_assert_eq!(command.id,u16::from_le_bytes([raw[2],raw[3]]));
}
let (a,b)=wire::split(raw);
prop_assert_eq!(wire::pair(a,b),raw);
}
#[test]
fn frame_size_reference(length in any::<usize>(),prefix in 0usize..32){
let wide=(length as u128+prefix as u128).div_ceil(8)*8;
prop_assert_eq!(wire::frame_size(prefix,length),usize::try_from(wide).ok());
}
#[test]
fn modem_bits(bits in any::<u16>()){
let tx=Signals::transmit(bits);let rx=tx.received();
let mut expected=bits&0xfff;
if bits&2!=0{expected|=0x100;}
if bits&4!=0{expected|=0x20;}
prop_assert_eq!(rx,expected);
}
}
