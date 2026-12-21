//! Complete physical demand changes in an ordered level sequence.
use hw::{Diag, Kind, Sleep};
use regulator::{
    Level,
    demand::{Consumer, Demand, Switch},
    sequence::{Sequence, Step},
};
use sim::{DMA_BASE, FlatRegs, Sim};
type Votes = Vec<(u8, Demand)>;
struct Client(u8, Option<Kind>);
impl Consumer<Votes> for Client {
    type Error = Kind;
    fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        log: &mut Votes,
        _: &H,
        request: Demand,
    ) -> impl core::future::Future<Output = Result<(), Kind>> {
        log.push((self.0, request));
        core::future::ready(self.1.take().map_or(Ok(()), Err))
    }
}
const ACTIVE: Demand = Demand {
    enabled: true,
    voltage: Some((800_000, 850_000)),
    load_ua: Some(100),
};
#[test]
fn levels_select_complete_requests() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut log = Votes::new();
    let mut port = Switch::new(Client(6, None), ACTIVE).unwrap();
    {
        let f = port.level(&mut log, &hw::NopHal, 1);
        hw::testing::assert_send(&f);
        println!("switch {}", size_of_val(&f));
        s.run(f).unwrap();
    }
    assert_eq!(s.run(port.level(&mut log, &s, 2)), Err(Kind::Invalid));
    s.run(port.level(&mut log, &s, 0)).unwrap();
    assert_eq!(log, [(6, ACTIVE), (6, Demand::OFF)]);
    assert_eq!(port.into_inner().0, 6);
}
#[test]
fn reject_inactive_or_malformed_votes() {
    for request in [
        Demand::OFF,
        Demand {
            enabled: false,
            ..ACTIVE
        },
        Demand {
            voltage: Some((10, 9)),
            ..ACTIVE
        },
    ] {
        assert!(Switch::new((), request).is_err());
        assert!(Switch::array([(), ()], [ACTIVE, request]).is_err());
    }
}
#[test]
fn interrupted_request_is_withdrawn_before_reuse() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut log = Votes::new();
    let mut providers = Switch::array(
        [Client(5, None), Client(3, Some(Kind::Gone))],
        [Demand::ON, ACTIVE],
    )
    .unwrap();
    let mut sequence = Sequence::new([Step::new(1); 2]).unwrap();
    assert_eq!(
        s.run(sequence.set(2, &mut providers, &mut log, &s)),
        Err(Kind::Gone)
    );
    assert!(sequence.pending());
    s.run(sequence.set(0, &mut providers, &mut log, &s))
        .unwrap();
    assert_eq!(
        log,
        [
            (5, Demand::ON),
            (3, ACTIVE),
            (3, Demand::OFF),
            (5, Demand::OFF)
        ]
    );
    assert_eq!(sequence.held(), 0);
}
