//! Independent limits, timing and register packing checks.

use proptest::prelude::*;
use ufs::{
    platform::{IdleTimer, Limits, Series, activation},
    qcom::{Rates, Revision, Timers},
    wire::uic::{PaLayerAttr, pwr_mode},
};

proptest! {
    #[test]
    fn iocc_encoding(offset in any::<usize>(),mask in any::<u32>(),value in any::<u32>()){
        let f=ufs::exynos::Iocc::new(hw::Reg::new(offset),mask,value);
        prop_assert_eq!(f.is_some(),offset.is_multiple_of(4)&&offset!=0x400&&value!=0&&value&mask==value);
    }

    #[test]
    fn bandwidth_key(g in any::<[u32;2]>(),n in any::<[u32;2]>(),p in proptest::array::uniform2(0u8..8),hz in 0u32..4) {
        use ufs::qcom::Speed;
        let mode=PaLayerAttr{gear_rx:g[0],gear_tx:g[1],lane_rx:n[0],lane_tx:n[1],pwr_rx:p[0],pwr_tx:p[1],hs_rate:hz};
        let reverse=PaLayerAttr{gear_rx:g[1],gear_tx:g[0],lane_rx:n[1],lane_tx:n[0],pwr_rx:p[1],pwr_tx:p[0],hs_rate:hz};
        let gear=g[0].max(g[1]).max(1);
        let lanes=n[0].max(n[1]).max(1);
        let expected = if p==[0,0] {Speed::Min}
            else if p.contains(&pwr_mode::FAST_MODE) || p.contains(&pwr_mode::FASTAUTO_MODE){
                Speed::Hs{series:if hz==2{Series::B}else{Series::A},gear,lanes}
            } else {Speed::Pwm{gear,lanes}};
        prop_assert_eq!(Speed::from_mode(mode),expected);
        prop_assert_eq!(Speed::from_mode(reverse),expected);
    }

    #[test]
    fn kdn_mode(raw in any::<u32>()){
        prop_assert_eq!(ufs::exynos::fmp::configured(raw),raw&1!=0 && raw&2==0);
    }

    #[test]
    fn idle_timer(count in 0u16..=1200, scale in 0u8..=10) {
        let t = IdleTimer::new(count, scale);
        prop_assert_eq!(t.is_some(), (1..1024).contains(&count) && scale < 8);
        if let Some(t) = t {
            prop_assert_eq!(t.raw() % 1024, u32::from(count));
            prop_assert_eq!(t.raw() / 1024, u32::from(scale));
        }
    }

    #[test]
    fn peer_time(host in 0u32..=255, peer in 0u32..=255, local in 0u32..8, remote in 0u32..8) {
        let result = activation(host, local, peer, remote);
        let units = [0, 1, 4, 8, 16, 32, 100];
        if (1..=6).contains(&local) && (1..=6).contains(&remote) {
            let a = host * units[local as usize];
            let b = units[remote as usize];
            if peer * b > a {
                prop_assert_eq!(result, Ok(None));
            } else if let Some(first) = (peer..=255).find(|n| n*b > a) {
                prop_assert_eq!(result, Ok(Some(first)));
            } else {
                prop_assert!(result.is_err());
            }
        } else {
            prop_assert!(result.is_err());
        }
    }

    #[test]
    fn common_power_mode(
        rx in 0u32..4, tx in 0u32..4, gear_rx in 0u32..6, gear_tx in 0u32..6,
        lanes in 0u8..4, cap in 0u8..6, series in any::<bool>(),
        rx_hs in any::<bool>(), tx_hs in any::<bool>(),
    ) {
        let series = if series { Series::B } else { Series::A };
        let mode = |hs| if hs { pwr_mode::FAST_MODE } else { pwr_mode::SLOWAUTO_MODE };
        let request = PaLayerAttr {
            lane_rx: rx, lane_tx: tx, gear_rx, gear_tx, hs_rate: 0,
            pwr_rx: mode(rx_hs), pwr_tx: mode(tx_hs),
        };
        let result = Limits { lanes, hs_gear: cap, series }.negotiate(request);
        let valid = matches!(lanes, 1 | 2) && (1..=5).contains(&cap)
            && rx == tx && matches!(rx, 1 | 2) && gear_rx != 0 && gear_tx != 0 && rx_hs == tx_hs;
        prop_assert_eq!(result.is_ok(), valid);
        if let Ok(p) = result {
            let gear = gear_rx.min(gear_tx).min(if rx_hs { u32::from(cap) } else { 4 });
            let lane = rx.min(u32::from(lanes));
            prop_assert_eq!((p.gear_rx, p.gear_tx, p.lane_rx, p.lane_tx), (gear, gear, lane, lane));
            prop_assert_eq!(p.hs_rate, if rx_hs { series as u32 } else { 0 });
        }
    }

    #[test]
    fn silicon_revision(raw in any::<u32>()) {
        let version = Revision::decode(raw);
        prop_assert_eq!(version.is_ok(), raw >= 0x2000_0000);
        if let Ok(v) = version {
            prop_assert_eq!((u32::from(v.major)<<28) | (u32::from(v.minor)<<16) | u32::from(v.step), raw);
        }
    }

    #[test]
    fn timers(major in 2u8..=7, minor in 0u16..=3, step in 0u16..=1, core in any::<u32>(),
        unipro in prop_oneof![prop::sample::select(vec![37_500_000,75_000_000,100_000_000,150_000_000,201_500_000,300_000_000,403_000_000]), any::<u32>()],
        old in any::<u32>()) {
        let rev = Revision {major,minor,step};
        let result = Timers::for_rates(rev, Rates{core,unipro});
        let valid = core > 0 && (matches!(unipro, 37_500_000 | 75_000_000 | 100_000_000 | 150_000_000 | 201_500_000)
            || (major >= 4 && matches!(unipro, 300_000_000 | 403_000_000)));
        prop_assert_eq!(result.is_ok(), valid);
        if let Ok(t) = result {
            let v = t.core_clock(old);
            let count = if major >= 4 { (v >> 16) & 4095 } else { v & 255 };
            prop_assert!(count * 1_000_000 >= unipro && count * 1_000_000 < unipro + 1_000_000);
            prop_assert_eq!(v & (1<<8), 0);
            let gated = major == 3 || major > 4 || (major == 4 && (minor | step) != 0);
            prop_assert_eq!(v & 512 != 0, gated || old & 512 != 0);
            let preserved = if major >= 4 { 0xf000_fcff } else { 0xffff_fc00 };
            prop_assert_eq!(v & preserved, old & preserved);
            prop_assert_eq!(t.sys1clk, (core/1_000_000).max(1));
            prop_assert_eq!(t.cycles_40ns, (major >= 4).then_some((unipro+12_500_000)/25_000_000));
        }
    }
}

proptest! {
    #[test]
    fn gs_mclk(hz in prop_oneof![any::<u32>(), 1u32..=1_100_000_000, 3_913_880u32..3_913_920, 1_023_999_990u32..1_024_000_005]) {
        let mclk=u64::from(hz);
        let result=ufs::exynos::phy::Timings::for_mclk(hz);
        let expected=(1_000_000..1_024_000_000).contains(&hz)
            && (1_000_000_000/mclk + u64::from(1_000_000_000%mclk > mclk/2)) <= 255;
        prop_assert_eq!(result.is_ok(),expected);
        if let Ok(t)=result {
            prop_assert_eq!(t.cycles_us,hz/1_000_000);
            prop_assert_eq!(u64::from(t.unipro_period),16_000_000_000/mclk);
            prop_assert_eq!(u64::from(t.pcs_period),1_000_000_000/mclk + u64::from(1_000_000_000%mclk > mclk/2));
            let ticks=|bytes:[u8;3]| bytes.into_iter().fold(0u64,|v,b|v*256+u64::from(b));
            prop_assert_eq!(ticks(t.tx_reset),mclk*32/10_000);
            prop_assert_eq!(ticks(t.rx_reset),mclk/1000);
        }
    }

    #[test]
    fn gs_adaptation_and_nexus(n in any::<u8>(),slot in 0u8..10, old in any::<u32>(),
        f in prop_oneof![any::<u8>(),prop::sample::select(vec![1u8,2,4,8,128,129])]) {
        let length=ufs::exynos::phy::adapt_length(n);
        if n < 128 {
            prop_assert_eq!(length+1,(n+1).next_multiple_of(4));
        } else {
            prop_assert_eq!(length,n.max(130));
        }
        let new=ufs::exynos::task_nexus(old,slot,f);
        let mut expected=old;
        if slot<8 {
            match f {
                1|128 => expected |= 1<<slot,
                2|4|8|129 => expected &= !(1<<slot),
                _=>{}
            }
        }
        prop_assert_eq!(new,expected);
    }

    #[test]
    fn prdt_strides(entries in any::<u16>(), kdn in any::<bool>()) {
        let mut q=ufs::Quirks::EXYNOS;
        if kdn {q=q.with(ufs::Quirks::FMP_PRDT);}
        let size=ufs::ucd::size_for(entries,q);
        let raw=1024+usize::from(entries)*if kdn {128}else{16};
        prop_assert!(size>=raw && size-raw<128 && size.is_multiple_of(128));
    }

    #[test]
    fn fmp_descriptor(
        slot in 0u8..18, dun in prop_oneof![any::<u64>(), (u64::MAX-100)..=u64::MAX],
        offset in 0u16..200, addr in any::<u32>(), crypto in any::<bool>(),
        len in prop::sample::select(vec![0u32,512,4096,4096,8192])
    ) {
        use ufs::exynos::fmp::{Context,entry};
        let seg=hw::Segment::new(hw::BusAddr(u64::from(addr & !3)),len);
        let encoded=entry(seg,true,crypto.then_some(Context{slot,dun}),offset);
        let valid=if crypto {slot<15 && len==4096 && dun.checked_add(u64::from(offset)).is_some()}
            else {len>0 && len<=4096};
        prop_assert_eq!(encoded.is_ok(),valid);
        if let Ok(e)=encoded {
            let (bus,count)=ufs::wire::utrd::read_prdt_entry(&e[..],0);
            prop_assert_eq!((bus,count),(seg.addr,len));
            let bits=u32::from_le_bytes(e[12..16].try_into().unwrap());
            let iv=u128::from_be_bytes(e[16..32].try_into().unwrap());
            prop_assert_eq!(bits>>18,if crypto {0x2000+u32::from(slot)}else{0});
            prop_assert_eq!(iv,if crypto {u128::from(dun)+u128::from(offset)}else{0});
            prop_assert_eq!(&e[32..],&[0;96]);
        }
    }
}

proptest! {
    #[test]
    fn grouped_write_preserves_every_other_field(lba in any::<u32>(),n in any::<u16>(),version in any::<u16>(),chosen in any::<bool>(),zoned in any::<bool>(),fua in any::<bool>()){
        use ufs::exynos::maintenance::WriteGroup;
        let mut cmd=scsi::Command::write10(lba,n,fua,512);
        let orig=cmd;
        let marked=WriteGroup::Selective.mark(&mut cmd,version,chosen,zoned);
        prop_assert_eq!(marked,version>=0x310 && chosen && !zoned);
        prop_assert_eq!(cmd.cdb.bytes[6],if marked{17}else{0});
        cmd.cdb.bytes[6]=0;
        prop_assert_eq!(cmd,orig);
        let mut read=scsi::Command::read10(lba,n,fua,512);
        prop_assert!(!WriteGroup::All.mark(&mut read,version,chosen,zoned));
        prop_assert_eq!(read,scsi::Command::read10(lba,n,fua,512));
    }

    #[test]
    fn current_choice_is_maximal_and_never_rounds_down(table in prop::array::uniform16((any::<u16>(),any::<u16>(),any::<u16>())),a in any::<u32>(),b in any::<u32>(),c in any::<u32>()){
        use ufs::wire::power::{Currents,PowerDesc};
        let mut data=[0u8;98];
        data[..2].copy_from_slice(&[98,ufs::wire::desc::desc_idn::POWER]);
        let mut expected=None;
        for (i,&(x,y,z)) in table.iter().enumerate(){
            let mut fits=true;
            for (base,word,limit) in [(2,x,a),(34,y,b),(66,z,c)]{
                let offset=base+2*i;
                data[offset..offset+2].copy_from_slice(&word.to_be_bytes());
                let nano=u64::from(word&1023)*1000u64.pow(u32::from(word>>14));
                fits&=nano<=1000*u64::from(limit);
            }
            if fits{expected=Some(i as u8);}
        }
        let d=PowerDesc::parse(&data).unwrap();
        prop_assert_eq!(d.select(Currents{vcc:a,vccq:b,vccq2:c}).map(|n|n.level),expected);
    }

    #[test]
    fn extended_descriptor_fields_round_trip(update in any::<u16>(),extra in any::<u16>(),shared in any::<u32>(),dedicated in any::<u32>()){
        use ufs::wire::desc::{DeviceDesc,UnitDesc,encode_device,encode_unit};
        let device=DeviceDesc{length:0x59,periodic_rtc_update:update,ext_wb_support:extra,wb_type:1,wb_preserve_user_space:1,wb_shared_units:shared,..DeviceDesc::default()};
        prop_assert_eq!(DeviceDesc::parse(&encode_device(&device,0x59)),Ok(device));
        let unit=UnitDesc{wb_alloc_units:dedicated,..UnitDesc::default()};
        prop_assert_eq!(UnitDesc::parse(&encode_unit(&unit)),Ok(unit));
    }
}
