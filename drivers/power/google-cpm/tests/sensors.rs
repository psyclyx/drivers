//! Battery thermal telemetry, gauge integration and MDIS qualification.
use charger::Point;
use google_cpm::{
    Error, Invalid,
    battery::{
        Adapter,
        sensors::{Filter, Limits, MorePower, Status, VirtualTemperature, hda},
    },
};
use i2c_model::SimI2c;
use max77779::{Gauge, Sense, Timeouts};
use max77779_model::{FG, ModelConfig, WordBank};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::Zones;

fn status(capacity: u8) -> Status {
    Status {
        charging: true,
        rest_disabled: true,
        capacity,
        current_ua: 400_000,
        demand_ua: 4_000_000,
        thermal: Some(0),
        adapter: Adapter {
            voltage: 90,
            amperage: 31,
        },
        max_ratio: Some(70),
    }
}

#[test]
fn gauge() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = SimI2c::new(ModelConfig::default().bus());
    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let regs = &mut bus.bus.target_mut::<WordBank>(FG).unwrap().device.reg;
    regs[0x1b] = 26 * 256;
    regs[0x1d] = (-2560i16).cast_unsigned();
    let sample = sim.run(gauge.sample(&mut bus, &sim)).unwrap();
    assert_eq!(sample.avg_current, -2_000_000);
    assert_eq!(sample.cycle_count(), 14);
    let estimate = VirtualTemperature::new(sample.temperature, sample.avg_current, 125).unwrap();
    assert_eq!(estimate.cached_temperature(()), Some(25_500));
    assert_eq!(sample.pack().unwrap().temperature_mc, 26_000);
    assert_eq!(sample.cached_temperature(()), Some(26_000));
}

#[test]
fn extremes() {
    let mut filter = Filter::new(-42);
    assert_eq!(filter.push(i16::MAX), -42);
    assert_eq!(filter.push(i16::MIN), -42);
    assert_eq!(filter.push(42), -14);
    assert_eq!(filter.push(43), 14);
    assert!(VirtualTemperature::new(100, i64::MIN, u16::MAX).is_err());
    assert!(VirtualTemperature::new(i16::MIN, i64::MAX, 1).is_err());
    assert_eq!(
        VirtualTemperature::new(100, i64::MIN, 0)
            .unwrap()
            .millicelsius(),
        10_000
    );
    assert_eq!(hda(-1, 0), -1);
    assert_eq!(hda(-1, 1), 0);
    assert_eq!(hda(3, 3), 1);
    assert_eq!(hda(2, 3), 0);
}

#[test]
fn qualification() {
    assert!(
        MorePower::new(Limits {
            low: 80,
            ..Limits::LINUX
        })
        .is_err()
    );
    let mut indication = MorePower::new(Limits::LINUX).unwrap();
    assert_eq!(indication.update(status(79)), Ok(true));
    for s in [
        Status {
            charging: false,
            ..status(80)
        },
        Status {
            rest_disabled: false,
            ..status(80)
        },
        Status {
            current_ua: 399_999,
            ..status(80)
        },
        Status {
            demand_ua: 0,
            ..status(80)
        },
        Status {
            thermal: Some(1),
            ..status(80)
        },
    ] {
        assert_eq!(indication.update(s), Ok(false));
        assert!(!indication.held());
    }
    assert_eq!(
        indication.update(Status {
            max_ratio: None,
            ..status(80)
        }),
        Ok(false)
    );
    assert!(indication.held());
    assert_eq!(indication.update(status(51)), Ok(false));
    let weak = Adapter {
        voltage: 100,
        amperage: 30,
    };
    assert_eq!(
        indication.update(Status {
            adapter: weak,
            ..status(50)
        }),
        Ok(false)
    );
    assert!(!indication.held());
    assert_eq!(
        indication.update(Status {
            max_ratio: Some(69),
            ..status(60)
        }),
        Ok(false)
    );
    assert_eq!(
        indication.update(status(101)),
        Err(Error::Invalid(Invalid::Request))
    );
    assert_eq!(
        indication.update(Status {
            thermal: None,
            ..status(60)
        }),
        Ok(true)
    );
}
#[test]
fn peak() {
    let mut adapter = Adapter::default();
    adapter
        .observe(Point {
            uv: 9_099_999,
            ua: 2_099_999,
        })
        .unwrap();
    let first = Adapter {
        voltage: 90,
        amperage: 20,
    };
    assert_eq!(adapter, first);
    adapter
        .observe(Point {
            uv: 6_000_000,
            ua: 3_000_000,
        })
        .unwrap();
    assert_eq!(adapter, first);
    assert!(
        adapter
            .observe(Point {
                uv: 25_600_000,
                ua: 1_000_000
            })
            .is_err()
    );
    assert_eq!(adapter, first);
    adapter
        .observe(Point {
            uv: 5_000_000,
            ua: 3_700_000,
        })
        .unwrap();
    assert_eq!(
        adapter,
        Adapter {
            voltage: 50,
            amperage: 37
        }
    );
}

proptest! {
    #[test]
    fn current(t:i16,current in -20_000_000i64..=20_000_000,weight:u16){
        let loss=i128::from(current).pow(2)*i128::from(weight)/1_000_000_000_000;
        let expected=i128::from(t)*100-loss;
        let hot=VirtualTemperature::new(t,current,weight).unwrap();
        prop_assert_eq!(i128::from(hot.millicelsius()),expected);
        prop_assert_eq!(hot,VirtualTemperature::new(t,-current,weight).unwrap());
    }
    #[test]
    fn moving(samples in any::<[i16;16]>()){
        let mut filter=Filter::new(samples[0]);
        let mut history=vec![samples[0];5];
        for sample in samples{
            history.push(sample);
            let mut window=history[history.len()-5..].to_vec();
            window.sort_unstable();
            let sum:i32=window[1..4].iter().copied().map(i32::from).sum();
            prop_assert_eq!(i32::from(filter.push(sample)),sum/3);
        }
    }
    #[test]
    fn holds(capacities in prop::collection::vec(0_u8..=100,1..50),limit:u8){
        let mut indication=MorePower::new(Limits::LINUX).unwrap();
        let mut hold=false;
        for capacity in capacities{
            if capacity>=80 {hold=true;}
            if capacity<=50 {hold=false;}
            let s=Status{adapter:Adapter{voltage:100,amperage:limit},..status(capacity)};
            prop_assert_eq!(indication.update(s),Ok(!hold && limit>30));
        }
    }
    #[test]
    fn rating(first in any::<(u8,u8)>(),uv:u32,ua:u32){
        let mut adapter=Adapter{voltage:first.0,amperage:first.1};
        let result=adapter.observe(Point{uv,ua});
        let rating=(uv/100_000,ua/100_000);
        let valid=rating.0<256&&rating.1<256;
        prop_assert_eq!(result.is_ok(),valid);
        let old=(u32::from(first.0),u32::from(first.1));
        let expected=if valid&&rating.0*rating.1>old.0*old.1{rating}else{old};
        prop_assert_eq!((u32::from(adapter.voltage),u32::from(adapter.amperage)),expected);
    }
}
