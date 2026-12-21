//! Thermal trip selection across signed bounds and unordered inputs.
use proptest::prelude::*;
use thermal::{Trip, Window};

#[test]
fn equality() {
    let trips = [
        Trip {
            temperature: 3000,
            hysteresis: 1000,
        },
        Trip {
            temperature: -2000,
            hysteresis: 2000,
        },
    ];
    let check = |v, low, high| assert_eq!(Window::around(v, &trips), Window { low, high });
    check(-4000, None, Some(-2000));
    check(-2000, Some(-4000), Some(3000));
    check(2000, Some(-4000), Some(3000));
    check(2001, Some(2000), Some(3000));
    check(3000, Some(2000), None);
    assert_eq!(Window::around(0, &[]), Window::default());
    assert_eq!(
        Window::around(
            0,
            &[Trip {
                temperature: i32::MIN,
                hysteresis: 1
            }]
        ),
        Window::default()
    );
}
proptest! {
    #[test]
    fn edges(x:i32,values in prop::collection::vec((any::<i32>(),any::<u32>()),0..32)){
        let mut trips=values.iter().map(|&(temperature,hysteresis)|Trip{temperature,hysteresis}).collect::<Vec<_>>();
        let low=values.iter().filter_map(|&(t,h)|i32::try_from(i64::from(t)-i64::from(h)).ok()).filter(|&v|v<x).max();
        let high=values.iter().map(|&(t,_)|t).filter(|&v|v>x).min();
        prop_assert_eq!(Window::around(x,&trips),Window{low,high});
        trips.reverse();
        prop_assert_eq!(Window::around(x,&trips),Window{low,high});
    }
}
