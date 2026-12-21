//! Placement, discovery, transmitter replacement and interrupted samples.
use hw::{Diag, Sleep};
use i2c::{Adapter, Func, I2c, Msg};
use i2c_model::{PauseAfter, SimI2c};
use proptest::prelude::*;
use ra9530::{
    Controller, Error, Invalid,
    alignment::{Curve, Reading, Segment, Status, Tracker},
    regs::{EPP_TX_MFG_CODE, IOUT, OP_FREQ, PROP_TX_ID, STATUS, SYSTEM_MODE},
};
use ra9530_model::{CONFIG, Radio};
use sim::{DMA_BASE, FlatRegs, Sim};

const ID: u32 = 0xa503_1019;
const CURVE: Curve = Curve {
    low: Segment {
        offset_hz: 112_000,
        hz_per_10ma: 137,
    },
    high: Segment {
        offset_hz: 118_000,
        hz_per_10ma: 23,
    },
    crossover_ma: 450,
    delta_hz: -1000,
};

fn radio(link: &mut SimI2c) -> &mut Radio {
    link.bus.target_mut(CONFIG.addr).unwrap()
}

fn setup() -> (Sim<FlatRegs>, SimI2c, Controller, Tracker) {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut link = SimI2c::new(Radio::new(ra9530_model::ModelConfig::default()).bus());
    let mut receiver = Controller::new(CONFIG).unwrap();
    sim.run(receiver.start(&mut link, &sim)).unwrap();
    let d = radio(&mut link);
    d.set(EPP_TX_MFG_CODE, 0x72);
    d.set(PROP_TX_ID, ID as u16);
    d.set(PROP_TX_ID + 2, (ID >> 16) as u16);
    d.set(IOUT, 1009);
    d.set(OP_FREQ, 111);
    let id = sim.run(receiver.capabilities(&mut link, &sim)).unwrap().id;
    assert_eq!(id, ID);
    (sim, link, receiver, Tracker::new(id, CURVE).unwrap())
}

const FIRST: Status = Status::Sample(Reading {
    filtered_ma: 100,
    threshold_hz: 111_000,
    centered: true,
    changed: true,
});

#[test]
fn discovery_and_events() {
    let (sim, mut link, receiver, mut tracker) = setup();
    let writes = radio(&mut link).writes.len();
    radio(&mut link).set(EPP_TX_MFG_CODE, 0);
    for _ in 1..30 {
        assert_eq!(
            sim.run(tracker.poll(&receiver, &mut link, &sim)),
            Ok(Status::Pending)
        );
    }
    radio(&mut link).set(EPP_TX_MFG_CODE, 0x72);
    assert_eq!(sim.run(tracker.poll(&receiver, &mut link, &sim)), Ok(FIRST));
    for (i, threshold) in [(2, 112_370), (3, 113_740), (4, 115_110), (5, 116_080)] {
        assert_eq!(
            sim.run(tracker.poll(&receiver, &mut link, &sim)),
            Ok(Status::Sample(Reading {
                filtered_ma: i * 100,
                threshold_hz: threshold,
                centered: false,
                changed: i == 2,
            }))
        );
    }
    radio(&mut link).set(OP_FREQ, 118);
    for i in 6..=11 {
        let Ok(Status::Sample(r)) = sim.run(tracker.poll(&receiver, &mut link, &sim)) else {
            panic!()
        };
        assert_eq!(r.filtered_ma, i.min(10) * 100);
        assert!(r.centered);
        assert_eq!(r.changed, i == 6);
    }
    radio(&mut link).set(IOUT, 9);
    assert!(matches!(
        sim.run(tracker.poll(&receiver, &mut link, &sim)),
        Ok(Status::Sample(Reading {
            filtered_ma: 900,
            ..
        }))
    ));
    assert_eq!(radio(&mut link).writes.len(), writes);
}

#[test]
fn discovery_expires_and_stops_io() {
    let (sim, mut link, receiver, mut tracker) = setup();
    radio(&mut link).set(EPP_TX_MFG_CODE, 0);
    for _ in 1..30 {
        assert_eq!(
            sim.run(tracker.poll(&receiver, &mut link, &sim)),
            Ok(Status::Pending)
        );
    }
    assert_eq!(
        sim.run(tracker.poll(&receiver, &mut link, &sim)),
        Ok(Status::Unavailable)
    );
    radio(&mut link).set(EPP_TX_MFG_CODE, 0x72);
    let before = link.transfers;
    assert_eq!(
        sim.run(tracker.poll(&receiver, &mut link, &sim)),
        Ok(Status::Unavailable)
    );
    assert_eq!(link.transfers, before);
    assert!(Tracker::new(0, CURVE).is_err());
    assert!(
        Tracker::new(
            ID,
            Curve {
                crossover_ma: 0,
                ..CURVE
            }
        )
        .is_err()
    );
    assert!(
        Tracker::new(
            ID,
            Curve {
                low: Segment {
                    offset_hz: 0,
                    ..CURVE.low
                },
                ..CURVE
            }
        )
        .is_err()
    );
}

// Change a register after returning the load/frequency burst.
struct Swapped<'a> {
    link: &'a mut SimI2c,
    reg: u16,
    value: u16,
}

impl Adapter for Swapped<'_> {
    type Error = <SimI2c as Adapter>::Error;
    fn functionality(&self) -> Func {
        self.link.functionality()
    }
}

impl I2c for Swapped<'_> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<(), Self::Error> {
        self.link.transfer(h, msgs).await?;
        if matches!(msgs,[Msg{buf:i2c::Buf::Write(bytes),..}, ..] if *bytes == IOUT.to_be_bytes()) {
            radio(self.link).set(self.reg, self.value);
        }
        Ok(())
    }
}

#[test]
fn foreign_or_ended_session_rejects_sample() {
    for (reg, value) in [
        (EPP_TX_MFG_CODE, 0x73),
        (PROP_TX_ID + 2, 0x2484),
        (STATUS, 0),
        (SYSTEM_MODE, 1),
        (SYSTEM_MODE, 3),
    ] {
        let (sim, mut link, receiver, mut tracker) = setup();
        assert_eq!(sim.run(tracker.poll(&receiver, &mut link, &sim)), Ok(FIRST));
        assert_eq!(
            sim.run(tracker.poll(
                &receiver,
                &mut Swapped {
                    link: &mut link,
                    reg,
                    value
                },
                &sim
            )),
            Ok(Status::Unavailable)
        );
        assert_eq!(radio(&mut link).word(reg), value);
        let mut tracker = Tracker::new(ID, CURVE).unwrap();
        assert_eq!(
            sim.run(tracker.poll(&receiver, &mut link, &sim)),
            Ok(Status::Unavailable)
        );
    }
}

#[test]
fn drop_or_bus_failure_discards_history() {
    for i in 1..=9 {
        let (sim, mut link, receiver, mut tracker) = setup();
        assert_eq!(sim.run(tracker.poll(&receiver, &mut link, &sim)), Ok(FIRST));
        {
            let mut bus = PauseAfter::new(&mut link, i);
            let mut f = core::pin::pin!(tracker.poll(&receiver, &mut bus, &sim));
            assert!(hw::exec::step(f.as_mut()).is_pending());
        }
        assert_eq!(sim.run(tracker.poll(&receiver, &mut link, &sim)), Ok(FIRST));
        link.inject(i2c_model::Fault::Fail {
            kind: i2c::ErrorKind::DataNak,
            times: 1,
        });
        assert!(sim.run(tracker.poll(&receiver, &mut link, &sim)).is_err());
        assert_eq!(sim.run(tracker.poll(&receiver, &mut link, &sim)), Ok(FIRST));
    }
}

#[test]
fn full_scale_and_integer_edges() {
    let (sim, mut link, receiver, _) = setup();
    let mut tracker = Tracker::new(
        ID,
        Curve {
            high: Segment {
                offset_hz: 500_000,
                ..CURVE.high
            },
            ..CURVE
        },
    )
    .unwrap();
    radio(&mut link).set(IOUT, u16::MAX);
    for i in 1..=35 {
        let Ok(Status::Sample(r)) = sim.run(tracker.poll(&receiver, &mut link, &sim)) else {
            panic!()
        };
        assert_eq!(r.filtered_ma, 6553 * i.min(10));
    }
    assert_eq!(CURVE.threshold_hz(450), Ok(115_795));
    assert_eq!(CURVE.threshold_hz(451), Ok(116_193));
    assert_eq!(
        CURVE.threshold_hz(u16::MAX),
        Err(Error::Invalid(Invalid::Limits))
    );
}

#[test]
fn send_size() {
    let h = hw::NopHal::new();
    let mut link =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let receiver = Controller::new(CONFIG).unwrap();
    let mut tracker = Tracker::new(ID, CURVE).unwrap();
    let f = tracker.poll(&receiver, &mut link, &h);
    hw::testing::assert_send(&f);
    println!("alignment {}", size_of_val(&f));
}

proptest! {
    #[test]
    fn threshold_has_no_wrapping(ma in any::<u16>(),trim in any::<i32>(),offset in 1..=u32::MAX, scale in 1..=u32::MAX){
        let segment=Segment{offset_hz:offset,hz_per_10ma:scale};
        let curve=Curve{low:segment,high:segment,delta_hz:trim,..CURVE};
        let shift=(i128::from(ma)-100).max(0)*i128::from(scale)/10;
        let signed=i128::from(offset)+i128::from(trim)+if ma>curve.crossover_ma {-shift}else{shift};
        let expected=u32::try_from(signed).ok().filter(|v|*v!=0);
        prop_assert_eq!(curve.threshold_hz(ma).ok(),expected);
    }
}
