//! Register field and hardware event encodings.
use arm_cmn::{Direction, Event, Kind, Selector, Watchpoint, wire};
use proptest::prelude::*;
proptest! {
    #[test]
    fn pair(lane in 0..8u8,source:u8,global in 0..16u8){
        if let Some(value)=wire::pairing(lane,source,global){
            let b=value.to_le_bytes();
            prop_assert_eq!(b[0],16<<lane);
            prop_assert_eq!(b[1],0);
            prop_assert_eq!(b[4+lane as usize],source);
            prop_assert_eq!(u16::from_le_bytes([b[2],b[3]]),u16::from(global)<<(lane*4));
        }else{prop_assert!(lane>=4||global>=8);}
    }
    #[test]
    fn channel(i in 0..=8u8,c in 0..=8u8,n in 0..=4u8){
        if let Some(s)=Selector::crosspoint(i,c,n){
            prop_assert_eq!(s.event,i*4+c*32+n);
            prop_assert_eq!(s.kind,Kind::Xp);
            prop_assert!(s.valid());
        }else{
            prop_assert!(i>7||c>7||n==0||n>3);
        }
    }
    #[test]
    fn wp(value:u64,mask:u64,port in 0..6u8,channel in 0..8u8,second:bool,combine in 0..16u8,exclusive:bool,down:bool,id:u16){
        let cfg=0x7770|(u64::from(down)<<17)|(u64::from(combine)<<27)|(1<<31)|
            (u64::from(id)<<32)|(u64::from(port)<<48)|(u64::from(channel)<<51)|
            (u64::from(second)<<56)|(u64::from(exclusive)<<57);
        let watch=Watchpoint{direction:if down{Direction::Down}else{Direction::Up},value,mask,port,channel,second,combine,exclusive};
        prop_assert_eq!(Event::parse([cfg,value,mask]).unwrap(),Event::Watch{node:Some(id),watch});
        let v=watch.config().unwrap();
        prop_assert_eq!(v&1,u32::from(port%2));
        prop_assert_eq!(v>>17,u32::from(port/2));
        prop_assert_eq!(v>>1&7,u32::from(channel));
        prop_assert_eq!(v>>4&1,u32::from(second));
        prop_assert_eq!(v>>8&1,u32::from(exclusive));
        prop_assert_eq!(v>>9&1,u32::from(combine>0&&!second));
    }
    #[test]
    fn local_and_global(raw:u32,previous:u16,local:u16,cycles:u64){
        let high=(i128::from(raw)-(1<<31)).rem_euclid(1<<32);
        let expected=(high<<16)+i128::from(local)-i128::from(previous);
        let observed=wire::carries(raw).wrapping_add(u64::from(local)).wrapping_sub(u64::from(previous));
        prop_assert_eq!(observed,expected.rem_euclid(1<<64) as u64);
        prop_assert_eq!(wire::cycles(cycles),(i128::from(cycles)-(1<<39)).rem_euclid(1<<40) as u64);
    }
    #[test]
    fn device(id:u16,ports in 0..64u8,single:bool,multi:bool){
        let (port,dev)=wire::endpoint(id,ports,single);
        let stride=if single||ports<4{4}else{2};
        prop_assert_eq!(port*stride+dev,id as u8 % if single{32}else{8});
        if let Some(mux)=wire::input(port,dev,multi){
            prop_assert_eq!(mux,16*(1+if multi{port%2}else{port})+dev*4);
        }else{prop_assert!(port>=6);}
    }
    #[test]
    fn node(kind in 0u16..=0x106,event:u8,occupancy in 0u8..16,node:u16){
        let selector=Selector{kind:Kind::parse(kind),event,occupancy};
        let cfg=u64::from(kind)|(u64::from(event)<<16)|(u64::from(occupancy)<<27)|(1<<31)|(u64::from(node)<<32);
        prop_assert_eq!(Event::parse([cfg,0,0]).ok(),selector.valid().then_some(Event::Node{selector,node:Some(node)}));
    }
}
#[test]
fn invalid_raw_fields() {
    assert_eq!(Event::parse([3, 0, 0]).unwrap(), Event::Cycles(None));
    assert_eq!(
        Event::parse([0x10_0005, 0, 0]).unwrap(),
        Event::all(Kind::Hnf, 16)
    );
    for cfg in [
        0,
        0x0001_7770,
        0x0004_7770,
        0x0001_0003,
        0x100_0006,
        0x0023_0005,
        0x0400_7770,
        0x7770 | (6 << 48),
        0x7770 | (1 << 58),
        0x7770 | (8 << 51),
        0x0001_0005 | (1 << 32),
    ] {
        assert!(Event::parse([cfg, 0, 0]).is_err(), "{cfg:x}");
    }
    assert!(Event::parse([0x0001_0005, 0, 1]).is_err());
}
