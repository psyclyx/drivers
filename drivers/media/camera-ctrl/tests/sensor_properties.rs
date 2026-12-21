//! Controller requests through the native register and timing interfaces.
mod common;
use camera_ctrl::{
    Chip, Sensor,
    sensor::{Controls, Defect, Exposure, Gain, Isocell},
};
use common::{ADDRESS, CHIPS, bring_up, imx_setup, imx_table, mode, paired, target, world};
use core::time::Duration;
use proptest::prelude::*;

proptest! {
    #[test]
    fn legal_frames_reach_the_sensor(
        chip in prop::sample::select(CHIPS.as_slice()),
        len in any::<u16>(),coarse in any::<u16>(),analog in any::<u32>(),digital in any::<u16>()
    ){
        let timing=mode(chip);
        let l=chip.limits();
        let frame=timing.minimum_frame + len%(l.frame-timing.minimum_frame+1);
        let exposure=l.minimum+coarse%(frame-l.margin-l.minimum+1);
        let gain=Gain{
            analog:l.analog_min+analog%(l.analog_max-l.analog_min+1),
            digital:1024+digital%(l.digital_max-1024+1),
        };
        let settings=Controls{frame,exposure,gain};
        let expected=gain.encode(chip).unwrap();
        let (s,mut b,mut c)=bring_up(chip);
        s.run(c.stream_on(&mut b,&s)).unwrap();
        s.run(c.update(&mut b,&s,10,settings)).unwrap();
        let f=target(&mut b).frame().unwrap();
        prop_assert_eq!((f.lines,f.coarse),(frame,exposure));
        prop_assert_eq!((f.analog,f.digital),(expected.analog,expected.digital));
        prop_assert_eq!(target(&mut b).violation(),None);
    }

    #[test]
    fn requested_time_rounds_up_and_respects_the_margin(
        chip in prop::sample::select(CHIPS.as_slice()),
        exposure in 0..2_000_000_u64, period in 0..2_000_000_u64,
    ){
        let timing=mode(chip);
        let l=chip.limits();
        let period=Duration::from_micros(period);
        let integration=Duration::from_micros(exposure);
        let result=Controls::timed(chip,timing,period,integration,Gain::minimum(chip));
        let fits=period<=Duration::from_nanos(u64::from(l.frame)*2200*1000/84)
            && integration<=Duration::from_nanos(u64::from(l.frame-l.margin)*2200*1000/84);
        prop_assert_eq!(result.is_ok(),fits);
        if let Ok(c)=result{
            prop_assert!(timing.duration(c.exposure).unwrap()>=integration);
            prop_assert!(timing.duration(c.frame).unwrap()>=period);
            prop_assert!(c.frame>=c.exposure+l.margin);
            prop_assert!(c.program(chip,timing,None).is_ok());
        }
    }

    #[test]
    fn duration_precision_and_large_products(
        clock in 1u32..=u32::MAX,line in 1u32..=u32::MAX,rows in any::<u16>(),seconds in any::<u64>()
    ){
        let mut timing=mode(Chip::Imx471);
        timing.clock_hz=clock;
        timing.line_clocks=line;
        let t=timing.duration(rows).unwrap().as_nanos();
        let cycles=u128::from(rows)*u128::from(line);
        let c=u128::from(clock);
        prop_assert!(t*c>=cycles*1_000_000_000);
        prop_assert!(t*c-cycles*1_000_000_000<c);
        let expected=(u128::from(seconds)*c).div_ceil(u128::from(line));
        prop_assert_eq!(timing.lines(Duration::from_secs(seconds)),u16::try_from(expected).ok());
    }

    #[test]
    fn long_duration_conversion_and_latch(lines in 4..=128*(0xfffc-48u32)){
        let chip=Chip::Imx858;
        let timing=mode(chip);
        let duration=timing.duration32(lines).unwrap();
        let rounded=timing.lines32(duration).unwrap();
        prop_assert!((lines..=lines+1).contains(&rounded));
        let (sim,mut b,mut sensor)=bring_up(chip);
        sim.run(sensor.stream_on(&mut b,&sim)).unwrap();
        sim.run(sensor.update(&mut b,&sim,1,Exposure::Long{lines,gain:Gain::minimum(chip)})).unwrap();
        let frame=target(&mut b).frame().unwrap();
        let effective=u32::from(frame.coarse)<<frame.shift;
        prop_assert_eq!(sensor.applied().unwrap().long_lines(),effective);
        prop_assert!(effective>=lines && effective-lines<(1<<frame.shift));
        prop_assert_eq!(target(&mut b).violation(),None);
    }

    #[test]
    fn staggered_shrinking_and_growing(
        long in 8192..=32000u16, prior in 4..=8192u16, short in 4..=8192u16
    ) {
        let (sim,mut b,mut sensor)=world(Chip::Imx858);
        let table=imx_table(true);
        sim.run(sensor.start(&mut b,&sim)).unwrap();
        sim.run(sensor.configure(&mut b,&sim,imx_setup(&table,paired(8200,prior)))).unwrap();
        sim.run(sensor.stream_on(&mut b,&sim)).unwrap();
        sim.run(sensor.update(&mut b,&sim,1,paired(long,short))).unwrap();
        sim.run(sensor.verify_imx858(&mut b,&sim)).unwrap();
        let f=target(&mut b).frame().unwrap();
        let prior=prior.div_ceil(8)*8;
        let short=short.div_ceil(8)*8;
        let long=long.div_ceil(8)*8;
        prop_assert_eq!(f.coarse*2,long);
        prop_assert_eq!(f.secondary.unwrap().coarse*2,short);
        prop_assert!(f.lines*2 >= long + short.max(prior) + 192);
        prop_assert!(f.lines*2 >= 2528 + prior.saturating_sub(short));
        prop_assert_eq!(target(&mut b).violation(),None);
    }
    #[test]
    fn defect_coordinates_ignore_padding(index in any::<usize>(),x in 0..8192u16,y in 0..4096u16,noise in any::<u32>()){
        let shift=7-index%8;
        let point=Defect{x,y};
        let raw=(noise&!(0x01ff_ffff<<shift))|(point.packed()<<shift);
        prop_assert_eq!(Defect::decode(index,raw.to_be_bytes()),point);
    }

    #[test]
    fn custom_analog_fields_cannot_truncate(
        a in 0..2_200_000u32,b in 0..2_200_000u32,digital in any::<u16>()
    ){
        let mut profile=Isocell::S5KJN5;
        profile.limits.analog_max=b;
        profile.limits.digital_max=digital;
        let chip=Chip::Isocell(profile);
        let valid=(1024..=32*65535).contains(&b)&&digital>=1024;
        prop_assert_eq!(Sensor::new(ADDRESS,chip).is_ok(),valid);
        let gain=Gain{analog:a,digital};
        let result=gain.encode(chip);
        prop_assert_eq!(result.is_ok(),valid&&(1024..=b).contains(&a));
        if let Ok(code)=result{
            prop_assert_eq!(u32::from(code.analog),a/32);
            prop_assert_eq!(code.digital,digital/4);
        }
    }
}
