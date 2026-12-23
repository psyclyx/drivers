//! Live serial settings, FIFO framing and source clock handoff.
mod common;
use common::*;
use hw::{
    Mmio, NopHal,
    testing::{PresetMmio, assert_send},
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_geni::{
    Controller, Error, Fault, Invalid, Result, State, regs,
    uart::{Source, Timeouts},
};
use uart::{Flow, Line, Uart};

const SLOW: Source = Source {
    hz: 7_372_800,
    index: 1,
};
const FAST: Source = Source {
    hz: 64_000_000,
    index: 4,
};
const RATES: [Source; 3] = [
    SLOW,
    Source {
        hz: 19_200_000,
        index: 2,
    },
    FAST,
];
const HIGH: Line = Line::new(4_000_000, Flow::RtsCts);
const INIT: Line = Line::new(115_200, Flow::RtsCts);
const PULSE: Line = Line::new(2400, Flow::Hold);

#[test]
fn retune_and_flow() {
    let (s, mut c) = up(UART);
    let m = s.mmio();
    assert_eq!(
        s.run(c.set_line(&s, HIGH)),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert_eq!(c.state(), State::Running);
    let mut switches = Vec::new();
    {
        let mut p = c
            .uart_with_clock(
                async |rate| {
                    switches.push(rate);
                    Source::select(&RATES, rate)
                },
                Timeouts::LINUX,
            )
            .unwrap();
        s.run(p.set_line(&s, PULSE)).unwrap();
        assert_eq!(m.read(regs::SE_UART_MANUAL_RFR), 0x8000_0002);
        assert_eq!(m.read(regs::SE_UART_TX_TRANS_CFG), 2);
        assert_eq!(m.read(regs::GENI_SER_M_CLK_CFG), (192 << 4) | 1);
        assert_eq!(p.write(&[0xc0]), Ok(1));
        s.run(p.set_line(&s, INIT)).unwrap();
        assert_eq!(m.read(regs::SE_UART_MANUAL_RFR), 0);
        assert_eq!(m.read(regs::SE_UART_TX_TRANS_CFG), 0);
        s.run(p.set_line(
            &s,
            Line {
                flow: Flow::Hold,
                ..INIT
            },
        ))
        .unwrap();
        s.run(p.set_line(
            &s,
            Line {
                flow: Flow::Hold,
                ..HIGH
            },
        ))
        .unwrap();
        assert_eq!(m.read(regs::GENI_SER_M_CLK_CFG), 17);
        assert_eq!(m.read(regs::GENI_SER_S_CLK_CFG), 17);
        assert_eq!(m.read(regs::SE_GENI_CLK_SEL), 4);
        s.run(p.set_line(&s, HIGH)).unwrap();
        assert!(p.tx_idle().unwrap());
        assert_eq!(p.write(b"seventeen letters"), Ok(16));
        assert_eq!(p.write(b"s"), Ok(1));
        s.with_device(|m, _| {
            assert_eq!(m.tx, b"\xc0seventeen letters");
            m.receive(&[255, 255, 255, 255, 5, 4]);
        });
        let mut dst = [0; 6];
        assert_eq!(p.read(&mut dst[..2]), Ok(2));
        assert_eq!(p.read(&mut dst[2..]), Ok(4));
        assert_eq!(dst, [255, 255, 255, 255, 5, 4]);
    }
    assert_eq!(switches, [2400, 115_200, 4_000_000]);
    assert_eq!(c.uart_source(), FAST);
    s.run(c.set_line(
        &s,
        Line {
            flow: Flow::Ready,
            ..HIGH
        },
    ))
    .unwrap();
    assert_eq!(m.read(regs::SE_UART_MANUAL_RFR), 0x8000_0001);
    assert_eq!(m.read(regs::SE_UART_TX_TRANS_CFG), 2);
    s.run(c.start(&s)).unwrap();
    assert_eq!(m.read(regs::SE_UART_MANUAL_RFR), 0);
    assert_eq!(m.read(regs::GENI_SER_M_CLK_CFG), 17);
}

#[test]
fn timeout_fault_and_restart() {
    let (s, mut c) = up(UART);
    let handle = c.irq_handle().unwrap();
    s.with_device(|m, _| m.receive_with_status(&[2], 1 << 9));
    assert!(matches!(
        c.read(&mut [0]),
        Err(Error::Device(Fault::Line(_)))
    ));
    // Said once. The handler has its own look at a new one.
    assert_eq!(c.read(&mut [0]), Ok(1));
    s.with_device(|m, _| m.receive_with_status(&[2], 1 << 9));
    let irq = handle.take_irq().unwrap();
    assert!(matches!(irq.check_rx(), Err(Error::Device(Fault::Line(_)))));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.read(&mut [0]), Ok(0));

    assert!(s.run_within(us(2), c.set_line(&s, PULSE)).is_none());
    assert_eq!(c.state(), State::Busy);
    assert_eq!(c.write(&[4]), Err(Error::Invalid(Invalid::State)));
    s.run(c.start(&s)).unwrap();
    {
        let mut p = c.uart_with_clock(async |_| None, Timeouts::LINUX).unwrap();
        assert_eq!(
            s.run(p.set_line(&s, HIGH)),
            Err(Error::Invalid(Invalid::Clock))
        );
    }
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, _| m.inject(qcom_geni_model::Fault::Stall));
    assert_eq!(c.write(&[4]), Ok(1));
    assert_eq!(c.write(&[5]), Ok(0));
    assert!(!c.tx_idle().unwrap());
    assert!(matches!(
        s.run(c.set_line(&s, PULSE)),
        Err(Error::Timeout {
            waiting_for: qcom_geni::Wait::Drain,
            ..
        })
    ));
    s.run(c.start(&s)).unwrap();
    assert!(c.tx_idle().unwrap());
}

fn exercise(plan: &Removal) -> Result<()> {
    let s = world(UART);
    let r = s
        .run_within(ms(80), async {
            let mut c = Controller::new(Faulty::new(s.mmio(), plan), fast(UART))?;
            c.start(&s).await?;
            let mut p =
                c.uart_with_clock(async |baud| Source::select(&RATES, baud), Timeouts::LINUX)?;
            p.set_line(&s, HIGH).await?;
            p.write(&[1, 2, 3, 4])?;
            s.with_device(|m, _| m.receive(&[255; 4]));
            let mut bytes = [0; 4];
            p.read(&mut bytes)?;
            assert_eq!(bytes, [255; 4]);
            p.tx_idle()?;
            c.stop(&s).await
        })
        .expect("bounded");
    assert_eq!(audit::fences(&s.records(), regs::GENI).count(), 0);
    assert_eq!(audit::sync(&s.records(), regs::GENI).count(), 0);
    r
}
#[test]
fn adapter_removal() {
    let clean = Removal::after(u64::MAX);
    exercise(&clean).unwrap();
    println!("serial accesses {}", clean.accesses());
    for k in 0..=clean.accesses() {
        let plan = Removal::after(k);
        let result = exercise(&plan);
        if plan.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "{k}");
        } else {
            result.unwrap();
        }
    }
}
#[test]
fn line_send() {
    let m = PresetMmio(&[
        (regs::GENI_FW_REVISION_RO.offset, 0x200),
        (regs::SE_HW_PARAM_0.offset, 0x2010_0000),
        (regs::SE_HW_PARAM_1.offset, 0x2010_0000),
    ]);
    let mut c = Controller::new(m, fast(UART)).unwrap();
    let h = NopHal::new();
    let f = c.set_line(&h, PULSE);
    assert_send(&f);
    println!("set_line {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn selection(baud in 1u32..4_100_000,hz in any::<u32>(), index in 0u8..12){
        let src=Source{hz,index};
        if Source::select(&[src],baud).is_some(){
            prop_assert!(index<=7 && (300..=4_000_000).contains(&baud));
            let div=hz.div_ceil(baud*16);
            prop_assert!((1..=4095).contains(&div));
            prop_assert!(Line::new(baud,Flow::Ready).accepts(hz/div/16,20_000));
        }
    }
}
