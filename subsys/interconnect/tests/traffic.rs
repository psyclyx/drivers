//! Bandwidth arithmetic and devfreq table lookup.
use interconnect::{Bandwidth, OperatingPoints, Traffic, Vote};
use proptest::prelude::*;
proptest! {
#[test]
fn concurrent_traffic(a in any::<[u64;4]>(), b in any::<[u64;4]>(), k in any::<[u32;4]>()){
    let build=|[read,write,peak,rt]:[u64;4]|Traffic{read,write,peak,rt};
    let left=build(a);
    let right=build(b);
    let expected=(0..4).all(|i|u128::from(a[i])+u128::from(b[i])<=u128::from(u64::MAX));
    let sum=left.checked_add(right);
    prop_assert_eq!(sum.is_some(),expected);
    prop_assert_eq!(left.checked_add(Traffic::OFF),Some(left));
    prop_assert_eq!(sum,right.checked_add(left));
    if expected {
        prop_assert_eq!(sum,Some(build(core::array::from_fn(|i|a[i]+b[i]))));
    }
    prop_assert_eq!(Traffic::kbps(k[0],k[1],k[2],k[3]),build(k.map(|v|u64::from(v)*1000)));
}
#[test]
fn merge(a:u64,b:u64,c:u64,d:u64){
 let x=Bandwidth{average:a,peak:b};
 let y=Bandwidth{average:c,peak:d};
 let total=u128::from(a)+u128::from(c);
 let expected=u64::try_from(total).ok().map(|average|Bandwidth{average,peak:if b>d{b}else{d}});
 prop_assert_eq!(x.checked_combine(y),expected);
 prop_assert_eq!(y.checked_combine(x),expected);
}
#[test]
fn select(mut t in prop::collection::vec(any::<u32>(),0..40),a:u32,b:u32){
 prop_assert_eq!(OperatingPoints::new(&t).is_some(),t.iter().zip(t.iter().skip(1)).all(|(x,y)|x<y));
 t.sort_unstable();t.dedup();
 let rates=OperatingPoints::new(&t).unwrap();
 let bw=Vote{average:a,peak:b}.bandwidth(rates);
 let p=t.iter().find(|&&n|n>=b).or_else(||t.last()).copied().unwrap_or(b);
 let exact=|n|u64::from(n)*1_048_576;
 prop_assert_eq!(bw.peak,exact(p)-exact(p)%1000);
 prop_assert_eq!(bw.average,exact(a)-exact(a)%1000);
 prop_assert_eq!(Bandwidth::kbps(a,b),Bandwidth{average:1000*u64::from(a),peak:1000*u64::from(b)});
}
}

#[test]
fn directional_replacement_and_refusal() {
    use hw::{Kind, NopHal, hal::block_on};
    use interconnect::Path;
    use interconnect_model::Directional;
    let mut sink = Directional::default();
    let demand = Traffic::kbps(100, 60, 200, 90);
    block_on(sink.request(&mut (), &NopHal, demand), || panic!("wait")).unwrap();
    sink.reject = Some(Kind::Device);
    assert_eq!(
        block_on(sink.request(&mut (), &NopHal, Traffic::OFF), || panic!(
            "wait"
        )),
        Err(Kind::Device)
    );
    assert_eq!(sink.accepted, [demand]);
    block_on(sink.request(&mut (), &NopHal, Traffic::OFF), || {
        panic!("wait")
    })
    .unwrap();
    assert_eq!(sink.accepted, [demand, Traffic::OFF]);
}

proptest! {
    #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
    #[test]
    fn complete_path_vectors(mut keys in prop::collection::vec(any::<u16>(),0..40),key in any::<u16>()){
        use interconnect::Table;
        let row=|n:u16|{
            let k=u32::from(n);
            (n,[Bandwidth::kbps(k,k+3),Bandwidth::kbps(k+1,k+4)])
        };
        let mut rows:Vec<_>=keys.iter().copied().map(row).collect();
        let mut sorted=keys.clone();
        sorted.sort_unstable();
        sorted.dedup();
        prop_assert_eq!(Table::new(&rows).is_some(),!keys.is_empty()&&keys==sorted);
        keys.sort_unstable();
        keys.dedup();
        rows=keys.into_iter().map(row).collect();
        if let Some(t)=Table::new(&rows){
            let exact=rows.iter().find(|r|r.0==key).map(|r|r.1);
            let ceiling=rows.iter().find(|r|r.0>=key).unwrap_or_else(||rows.last().unwrap()).1;
            prop_assert_eq!(t.exact(key),exact);
            prop_assert_eq!(t.ceiling(key),ceiling);
        }
    }
}
#[test]
fn vectors_require_at_least_one_path_per_row() {
    assert!(interconnect::Table::new(&[(0u8, [])]).is_none());
}
