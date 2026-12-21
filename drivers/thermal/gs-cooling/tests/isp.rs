//! Camera frame-rate limits and change notifications.
use ect::{Ect, Range};
use ect_model::{block, image, ranges};
use gs_cooling::{
    Invalid,
    isp::{Isp, Notice, Table},
};
use hw::{NopHal, hal::block_on};
use proptest::prelude::*;
use thermal::Cooling;
fn trip(maximum: u32) -> Range {
    Range {
        lower: 0,
        upper: 90,
        maximum,
        trip: 0,
        flags: 0,
    }
}
fn fixture(rates: &[u32]) -> Vec<u8> {
    let records: Vec<_> = rates.iter().copied().map(trip).collect();
    image(&[("THERMAL", block(1, &[("ISP", ranges(&records))]))])
}
#[test]
fn notify() {
    let data = fixture(&[120, 60, 60, 30, 0]);
    let mut output = [0; 4];
    let table = Table::new(Ect::new(&data).unwrap(), "ISP", &mut output).unwrap();
    assert_eq!(table.maximum(), 3);
    assert_eq!(table.limit(trip(60)), 1);
    assert_eq!(table.limit(trip(59)), 3);
    let mut device = Isp::new(table);
    let mut notices = Vec::new();
    for state in [0, 1, 1, 3, 3, 0] {
        block_on(
            device.cool(&mut |n| notices.push(n), &NopHal, state),
            || panic!("unexpected yield"),
        )
        .unwrap();
    }
    assert_eq!(
        notices,
        [
            Notice { state: 1, fps: 60 },
            Notice { state: 3, fps: 0 },
            Notice { state: 0, fps: 120 }
        ]
    );
    assert_eq!(device.apply(4), Err(Invalid::Level.into()));
    assert_eq!(device.apply(0), Ok(None));
}
#[test]
fn malformed() {
    for rates in [&[][..], &[90, 60, 120], &[u32::MAX], &[u32::MAX - 1]] {
        let data = fixture(rates);
        assert_eq!(
            Table::new(Ect::new(&data).unwrap(), "ISP", &mut [0; 3]),
            Err(Invalid::Table.into())
        );
    }
    let data = fixture(&[30, 60, 90]);
    assert_eq!(
        Table::new(Ect::new(&data).unwrap(), "ISP", &mut [0; 2]),
        Err(Invalid::Capacity.into())
    );
}
proptest! {
    #[test]
    fn sorted(mut rates in proptest::collection::vec(0..241u32,1..24),reverse in any::<bool>()){
        rates.sort_unstable();
        if reverse{rates.reverse();}
        let data=fixture(&rates);
        let mut buf=[0;24];
        let t=Table::new(Ect::new(&data).unwrap(),"ISP",&mut buf).unwrap();
        rates.sort_unstable_by(|a,b|b.cmp(a));
        rates.dedup();
        prop_assert_eq!(t.maximum() as usize,rates.len()-1);
        for (i,&fps) in rates.iter().enumerate(){
            prop_assert_eq!(t.fps(i as u32),Ok(fps));
            prop_assert_eq!(t.level(fps),Ok(i as u32));
        }
    }
}
