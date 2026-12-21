//! Pure role, wake, register layout and transfer constraints.
mod common;
use common::{GADGET, HOST, LAYOUT};
use dwc3_msm::{
    Inputs, Link, Notice, Role, Suspend, Wake,
    dbm::{Flags, Pipe},
    gsi::{Channel, Layout},
};
use hw::{BusAddr, Segment};
use proptest::prelude::*;

proptest! {
    #[test]
    fn role_and_wake(id_grounded:bool,vbus:bool,data_capable:bool,high:bool){
        let choice=Inputs{id_grounded,vbus,data_capable,route:HOST.route}.session();
        prop_assert_eq!(choice.is_some(),id_grounded||vbus&&data_capable);
        if let Some(s)=choice{prop_assert_eq!(s.role==Role::Host,id_grounded);}
        let sleep=Suspend{link:if high{Link::High}else{Link::Super},usb2:Wake::Power,usb3:Wake::Power};
        prop_assert_eq!(sleep.power_mask(HOST),if high{32}else{0x1028});
        prop_assert_eq!(sleep.power_mask(GADGET),32);
    }
    #[test]
    fn coalesced_edges(mask:u32,u3:bool){
        let n=Notice::decode(mask,u3);
        prop_assert_eq!(n.p3,match mask&0xc{12=>Some(u3),8=>Some(false),4=>Some(true),_=>None});
        prop_assert_eq!(n.activity,mask&0x1028!=0);
    }
    #[test]
    fn layout_has_no_aliases(control in 0u16..0x900, slots in 0usize..34){
        let layout=Layout{control,..LAYOUT};
        let blocked=[LAYOUT.ring_lo,LAYOUT.ring_hi,LAYOUT.doorbell_lo,LAYOUT.doorbell_hi].into_iter().any(|start|control>=start&&usize::from(control-start)<slots*4);
        prop_assert_eq!(layout.valid(slots),(1..32).contains(&slots)&&!blocked&&(0x60..0x800).contains(&control)&&control.is_multiple_of(4)&&control!=0x1dc&&control!=LAYOUT.status);
    }
    #[test]
    fn gsi_transfer_preserves_address_and_slot(buffers in 0u16..5000,endpoint in 0u8..35,interrupt in 0u8..35,kib in 0u8..36,hi:u16){
        let c=Channel{interrupt,endpoint,buffers,kib,payload:Segment::new(BusAddr(0),u32::MAX)};
        let base=BusAddr(u64::from(hi)<<32);
        let info=c.info(BusAddr(0),base);
        let trbs=u32::from(buffers)*(1+u32::from(endpoint&1))+2;
        let valid=(1..32).contains(&interrupt)&&(2..32).contains(&endpoint)&&(1..32).contains(&kib)&&buffers>0&&trbs<4096;
        prop_assert_eq!(info.is_ok(),valid);
        if let Ok(info)=info{
            prop_assert_eq!(info.last.0+16,base.0+u64::from(trbs)*16);
            prop_assert_eq!(info.start>>48,0xa0|u64::from(interrupt));
            prop_assert_eq!(info.start&0xffff_ffff_ffff,base.0);
        }
    }
    #[test]
    fn dbm_restrictions(channel in 0u8..10,endpoint in 0u8..35,flags in 0u32..8,ioc:bool){
        let pipe=Pipe{channel,endpoint,fifo:Segment::new(BusAddr(0x8000),4096),flags:Flags(flags<<8),ioc};
        let valid=channel<8&&(2..32).contains(&endpoint)&&!(channel==7&&flags&1!=0)&&!(ioc&&channel>=4);
        prop_assert_eq!(pipe.encode().is_ok(),valid);
        if let Ok(v)=pipe.encode(){
            prop_assert_eq!(v,(flags<<8)|(u32::from(endpoint)<<1)|1);
        }
    }
}
