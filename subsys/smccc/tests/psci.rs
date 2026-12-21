//! PSCI suspend ABI compared with Linux fields.
use proptest::prelude::*;
use smccc::psci::{Entry, Format, Kind, PowerState};
proptest! {
 #[test]
 fn word(extended:bool,raw:u32,pc:u64,ctx:u64){
 let (format,mask,down)=if extended{(Format::Extended,0xb000_0000,30)}else{(Format::Original,0xfcfe_0000,16)};
 let state=PowerState::decode(format,raw);
 prop_assert_eq!(state.is_none(),raw & mask !=0);
 if let Some(state)=state{
 prop_assert_eq!(state.encode(format),Some(raw));
 prop_assert_eq!(state.kind==Kind::PowerDown,raw & (1<<down)!=0);
 prop_assert_eq!(state.id,raw % (1<<if extended{28}else{16}));
 prop_assert_eq!(u32::from(state.level),if extended{0}else{raw/0x0100_0000});
 }
 let e=Entry::new(pc,ctx);
 prop_assert_eq!(e.map(|e|(e.address(),e.context())),(pc.is_multiple_of(4)).then_some((pc,ctx)));
 }
}
