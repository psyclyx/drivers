//! Light seen by a receiver.
use hw::{Kind, NopHal};
use ir_spi::{Blaster, DUTY, Error, Fault, Invalid, MAX_PATTERN, Modulator, State};
use ir_spi_model::{Receiver, decode, nec};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{Fault as Break, SimSpi, TargetBus};

const HZ: u32 = 5_000_000;
const CLIENT: spi::Client = spi::Client {
    cs: 0,
    max_hz: HZ,
    mode: spi::Mode::Mode0,
};
fn host() -> (Sim<FlatRegs>, SimSpi) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimSpi::new(TargetBus::default().with(0, Receiver::default())),
    )
}
fn image(m: Modulator, pattern: &[u32]) -> Vec<u8> {
    let mut v = vec![0xff; m.size(pattern).unwrap()];
    assert_eq!(m.encode(pattern, &mut v).unwrap().bytes().len(), v.len());
    v
}

#[test]
fn a_key_arrives_at_the_receiver() {
    let (s, mut spi) = host();
    let m = Modulator::new(HZ, 38_000, DUTY).unwrap();
    // 131.6 bits per period.
    assert_eq!(m.carrier(), (132, 44));
    let pattern = nec(0x5a, 0x17);
    let mut buffer = vec![0xff; m.size(&pattern).unwrap() + 3];
    let burst = m.encode(&pattern, &mut buffer).unwrap();
    let mut ir = Blaster::new(CLIENT);
    s.go(ir.send(&mut spi, &s, burst)).unwrap();
    assert_eq!(ir.state(), State::Ready);
    assert_eq!(spi.bus.messages.len(), 1);
    let r = spi.bus.target::<Receiver>(0).unwrap();
    assert!(!r.lit());
    let marks = r.marks(HZ);
    // 9 ms hold 340 whole periods of 26.4 us.
    assert_eq!(
        (
            marks[0].start,
            marks[0].cycles,
            marks[0].period,
            marks[0].lit
        ),
        (0, 340, 132, 44)
    );
    assert_eq!(decode(&marks, HZ), Some((0x5a, 0x17)));
}

#[test]
fn limits() {
    let e = |i| Err(Error::Invalid(i));
    for (args, i) in [
        ((999_999, 38_000, 3), Invalid::Clock),
        ((10_000_001, 38_000, 3), Invalid::Clock),
        ((HZ, 19_999, 3), Invalid::Carrier),
        ((HZ, 60_001, 3), Invalid::Carrier),
        ((HZ, 38_000, 1), Invalid::Duty),
        ((HZ, 38_000, 17), Invalid::Duty),
    ] {
        assert_eq!(
            Modulator::new(args.0, args.1, args.2),
            e(i).map(|()| unreachable!())
        );
    }
    let m = Modulator::new(HZ, 38_000, DUTY).unwrap();
    assert_eq!(m.size(&[]), Err(Error::Invalid(Invalid::Pattern)));
    let long = vec![0; MAX_PATTERN + 1];
    assert_eq!(m.size(&long), Err(Error::Invalid(Invalid::Pattern)));
    assert_eq!(m.size(&long[1..]), Ok(8));
    // 4194303 bytes, of which eight stay dark.
    assert_eq!(m.size(&[6_710_873]), Ok(4_194_303));
    assert_eq!(m.size(&[6_710_874]), Err(Error::Invalid(Invalid::Long)));
    assert_eq!(m.size(&[u32::MAX; 9]), Err(Error::Invalid(Invalid::Long)));
    assert_eq!(
        m.encode(&[100], &mut [0; 69]),
        Err(Error::Invalid(Invalid::Buffer))
    );
}

#[test]
fn an_interrupted_burst_must_be_darkened() {
    let (s, mut spi) = host();
    let m = Modulator::new(HZ, 38_000, DUTY).unwrap();
    let bytes = image(m, &[300]);
    let mut copy = bytes.clone();
    let burst = m.encode(&[300], &mut copy).unwrap();
    let mut ir = Blaster::new(CLIENT);
    spi.inject(Break::FailAfter(2));
    assert!(matches!(
        s.go(ir.send(&mut spi, &s, burst)),
        Err(Error::Device(Fault::Bus(_)))
    ));
    assert_eq!(ir.state(), State::Failed);
    assert!(spi.bus.target::<Receiver>(0).unwrap().lit());
    assert_eq!(
        s.go(ir.send(&mut spi, &s, burst)),
        Err(Error::Invalid(Invalid::State))
    );
    s.go(ir.quiet(&mut spi, &s)).unwrap();
    assert!(!spi.bus.target::<Receiver>(0).unwrap().lit());
    s.go(ir.send(&mut spi, &s, burst)).unwrap();
    spi.vanish();
    let gone = s.go(ir.send(&mut spi, &s, burst)).unwrap_err();
    assert_eq!((gone, gone.kind()), (Error::Gone, Kind::Gone));
    assert_eq!(ir.state(), State::Failed);
}

#[test]
fn futures_are_send() {
    let mut bus = SimBus;
    let m = Modulator::new(HZ, 38_000, DUTY).unwrap();
    let mut copy = image(m, &[300]);
    let burst = m.encode(&[300], &mut copy).unwrap();
    let mut ir = Blaster::new(CLIENT);
    let f = ir.send(&mut bus, &NopHal, burst);
    hw::testing::assert_send(&f);
    println!("send {}", size_of_val(&f));
    drop(f);
    let f = ir.quiet(&mut bus, &NopHal);
    hw::testing::assert_send(&f);
    println!("quiet {}", size_of_val(&f));
}
/// A bus whose futures are Send.
struct SimBus;
impl spi::Spi for SimBus {
    type Error = Kind;
    #[allow(clippy::unused_async_trait_impl)]
    async fn transfer<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        _: &H,
        _: spi::Client,
        _: &mut [spi::Transfer<'_>],
    ) -> Result<(), Kind> {
        Ok(())
    }
}

proptest! {
    /// Every mark starts on the bit of its nominal time, however long the
    /// pattern, and holds as many periods as fit.
    #[test]
    fn timing_does_not_drift(
        clock in 1_000_000u32..=10_000_000,
        carrier in 20_000u32..=60_000,
        duty in 2u32..=16,
        pairs in prop::collection::vec((120u32..3000, 150u32..3000), 1..24),
    ) {
        let m = Modulator::new(clock, carrier, duty).unwrap();
        let (period, lit) = m.carrier();
        // Nearest whole number of bits. A bit is rounded down to 10 ps.
        prop_assert!((f64::from(clock) / f64::from(carrier) - f64::from(period)).abs() < 0.55);
        let pattern: Vec<u32> = pairs.iter().flat_map(|p| [p.0, p.1]).collect();
        let mut target = Receiver::default();
        for byte in image(m, &pattern) {
            spi_model::Target::exchange(&mut target, byte);
        }
        prop_assert!(!target.lit());
        let marks = target.marks(clock);
        prop_assert_eq!(marks.len(), pairs.len());
        let bit = 100_000_000_000 / u64::from(clock);
        let mut time = 0u64;
        for (mark, (on, off)) in marks.iter().zip(&pairs) {
            prop_assert_eq!(mark.start as u64, time * 100_000 / bit);
            let cycles = u64::from(*on) * 100_000 / (bit * u64::from(period));
            prop_assert_eq!(mark.cycles as u64, cycles);
            prop_assert_eq!(mark.period, period as usize);
            prop_assert_eq!(mark.lit, lit as usize);
            time += u64::from(on + off);
        }
    }
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
