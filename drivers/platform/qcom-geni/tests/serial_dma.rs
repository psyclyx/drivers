//! High-speed serial DMA, draining, wake reconstruction and fault recovery.
mod common;
use common::{UART, World, fast, world};
use hw::{
    BusAddr, DmaBuffer, Mmio,
    dma::HostDma,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use qcom_geni::{
    Error, Fault, Invalid, Payloads, Result, State, Wait, regs,
    uart::{DmaPort, Source},
};
use qcom_geni_model::{Fault as Injection, GeniModel};
use sim::{SimDma, SimMmio};
use uart::{Flow, Line, Uart};

const LOW: Source = Source {
    hz: 7_372_800,
    index: 0,
};
const HIGH: Source = Source {
    hz: 64_000_000,
    index: 5,
};
const LINE: Line = Line::new(4_000_000, Flow::RtsCts);
async fn select(baud: u32) -> Option<Source> {
    Source::select(&[LOW, HIGH], baud)
}
fn payloads(s: &World) -> Payloads<SimDma<GeniModel>> {
    Payloads {
        tx: s.alloc(64, 64),
        rx: s.alloc(80, 64),
    }
}
fn port(
    s: &World,
) -> DmaPort<'_, SimMmio<GeniModel>, World, SimDma<GeniModel>, impl AsyncFnMut(u32) -> Option<Source>>
{
    DmaPort::new(
        s.mmio(),
        s,
        payloads(s),
        s.alloc(96, 64),
        fast(UART),
        select,
    )
    .unwrap()
}
fn push(s: &World, bytes: &[u8], end: bool) -> usize {
    s.with_device(|d, b| d.receive_dma(b, bytes, end, 0))
}
#[test]
fn simultaneous_dma_and_partial_reads() {
    let s = world(UART);
    let mut p = port(&s);
    s.run(p.start(&s)).unwrap();
    assert_eq!(p.source(), LOW);
    let a: Vec<u8> = (0..80).collect();
    assert_eq!(push(&s, &a[..22], false), 22);
    assert!(!s.irq_asserted());
    s.with_device(|d, _| d.inject(Injection::Stall));
    assert_eq!(p.write(&[9; 65]), Ok(64));
    assert_eq!(p.write(&[1]), Ok(0));
    assert_eq!(p.tx_idle(), Ok(false));
    assert_eq!(push(&s, &a[22..], false), 58);
    assert!(s.irq_asserted());
    assert_eq!(p.service(), Ok(false));
    assert_eq!(p.available(), 80);
    assert!(!s.irq_asserted());
    let mut dst = [0; 88];
    assert_eq!(p.read(&mut dst[..5]), Ok(5));
    assert_eq!(push(&s, &[3, 4, 5], true), 3);
    s.with_device(GeniModel::finish_tx);
    assert_eq!(p.service(), Ok(true));
    assert_eq!(p.available(), 78);
    // Both mappings are with the reader. Never overwrite unread data.
    assert_eq!(push(&s, &[6; 5], true), 0);
    assert_eq!(p.read(&mut dst[5..81]), Ok(76));
    assert_eq!(push(&s, &[6; 5], true), 5);
    assert_eq!(p.read(&mut dst[81..]), Ok(7));
    assert_eq!(&dst[..80], &a);
    assert_eq!(&dst[80..], &[3, 4, 5, 6, 6, 6, 6, 6]);
    assert_eq!(p.write(&[0xab]), Ok(1));
    s.with_device(|d, _| assert_eq!(d.tx, [&[9; 64][..], &[0xab]].concat()));
    s.run(p.stop(&s)).unwrap();
    let (pair, spare) = p.into_buffers().ok().unwrap();
    assert_eq!((pair.rx.len(), spare.len()), (80, 96));
    assert_eq!(
        audit::fences(&s.records(), regs::GENI).collect::<Vec<_>>(),
        []
    );
    assert_eq!(
        audit::sync(&s.records(), regs::GENI).collect::<Vec<_>>(),
        []
    );
}

#[test]
fn partial_before_cancel_and_wake_before_dma() {
    let s = world(UART);
    let mut p = port(&s);
    s.run(p.start(&s)).unwrap();
    assert_eq!(push(&s, &[4, 5, 6], false), 3);
    assert_eq!(s.run(p.suspend(&s, 0xfd)), Err(Invalid::Pending.into()));
    assert_eq!(p.state(), State::Running);
    assert_eq!(p.available(), 3);
    s.run(p.set_line(&s, LINE)).unwrap();
    assert_eq!(p.available(), 3);
    let mut v = [0; 3];
    assert_eq!(p.read(&mut v), Ok(3));
    assert_eq!(v, [4, 5, 6]);
    s.run(p.set_line(&s, LINE)).unwrap();
    assert_eq!(p.source(), HIGH);
    assert_eq!(s.mmio().read(regs::GENI_SER_M_CLK_CFG), 17);
    assert_eq!(s.mmio().read(regs::GENI_SER_S_CLK_CFG), 17);
    assert_eq!(p.wake_edge(), Err(Invalid::State.into()));
    s.run(p.suspend(&s, 0xfd)).unwrap();
    assert_eq!(p.state(), State::Stopped);
    assert_eq!(push(&s, &[1], true), 0);
    let mut p = p.into_buffers().err().unwrap();
    let before = s.records().len();
    for edge in 1..=8 {
        assert_eq!(p.wake_edge(), Ok(edge == 3));
    }
    assert_eq!(s.records().len(), before);
    s.run(p.resume(&s)).unwrap();
    assert_eq!(push(&s, &[1, 2], true), 2);
    assert_eq!(p.read(&mut []), Ok(0));
    assert_eq!(p.read(&mut v), Ok(3));
    assert_eq!(v, [0xfd, 1, 2]);
    assert_eq!(p.read(&mut v), Ok(0));
    for (byte, edges) in [(0xfd, 2), (0, 8)] {
        s.run(p.suspend(&s, byte)).unwrap();
        for _ in 0..edges {
            assert_eq!(p.wake_edge(), Ok(false));
        }
        s.run(p.resume(&s)).unwrap();
        assert_eq!(p.read(&mut v), Ok(0));
    }
    s.run(p.stop(&s)).unwrap();
}

#[test]
fn wrong_protocol_aliases_and_overflow_never_claim_the_engine() {
    let s = world(UART);
    let memory = |base| HostDma::new([0u8; 16], BusAddr(base));
    for address in [0, 0x1000, 0x2008, u64::MAX - 3] {
        let pair = Payloads {
            tx: memory(0x1000),
            rx: memory(0x2000),
        };
        let r = DmaPort::new(s.mmio(), &s, pair, memory(address), fast(UART), select);
        assert!(matches!(r, Err(Error::Invalid(Invalid::Mapping))));
    }
    let r = DmaPort::new(
        s.mmio(),
        &s,
        payloads(&s),
        s.alloc(64, 64),
        fast(common::I2C),
        select,
    );
    assert!(matches!(r, Err(Error::Unsupported(_))));
    let other = world(common::I2C);
    let mut p = port(&other);
    assert!(matches!(
        other.run(p.start(&other)),
        Err(Error::Unsupported(_))
    ));
    assert_eq!(p.state(), State::Attached);
    assert!(p.into_buffers().is_ok());
}
#[test]
fn dropped_change_and_dma_reset_require_recovery() {
    let s = world(UART);
    let mut p = port(&s);
    s.run(p.start(&s)).unwrap();
    assert!(s.run_within(us(1), p.set_line(&s, LINE)).is_none());
    assert_eq!(p.state(), State::Busy);
    assert_eq!(p.write(&[4]), Err(Invalid::State.into()));
    let mut p = p.into_buffers().err().unwrap();
    s.run(p.stop(&s)).unwrap();
    s.run(p.start(&s)).unwrap();
    s.with_device(|d, _| d.inject(Injection::DmaReset));
    assert_eq!(p.write(&[1]), Ok(1));
    assert!(!p.tx_idle().unwrap());
    assert!(s.run_within(us(20), p.stop(&s)).is_none());
    assert_eq!(p.state(), State::Handoff);
    s.run(p.stop(&s)).unwrap();
    assert!(p.into_buffers().is_ok());
}
#[test]
fn short_counts_and_bus_errors_do_not_publish_input() {
    let s = world(UART);
    let mut p = port(&s);
    for (fault, expected) in [
        (Injection::Short, Fault::Count),
        (Injection::Bus, Fault::Dma(4)),
    ] {
        s.run(p.start(&s)).unwrap();
        s.with_device(|d, _| d.inject(fault));
        assert_eq!(p.write(&[4, 8]), Err(expected.into()));
        assert_eq!(p.state(), State::Failed);
        s.run(p.stop(&s)).unwrap();
    }
    for status in [0, 4] {
        s.run(p.start(&s)).unwrap();
        s.with_device(|d, cx| {
            if status == 0 {
                d.inject(Injection::Short);
            }
            d.receive_dma(cx, &[12, 24, 36], true, status);
        });
        let mut bytes = [99; 3];
        let error = match status {
            0 => Fault::Count,
            _ => Fault::Dma(status | 2),
        };
        assert_eq!(p.read(&mut bytes), Err(error.into()));
        assert_eq!(bytes, [99; 3]);
        assert_eq!(p.state(), State::Failed);
        assert_eq!(p.available(), 0);
        s.run(p.stop(&s)).unwrap();
    }
}

#[test]
fn line_errors_do_not_stop_the_port() {
    let s = world(UART);
    let mut p = port(&s);
    s.run(p.start(&s)).unwrap();
    // Parity drops the burst. Framing and breaks do not.
    for (status, kept) in [(32, 0), (64, 3), (128, 3), (256, 3)] {
        let mut bytes = [0; 3];
        s.with_device(|d, cx| d.receive_dma(cx, &[12, 24, 36], true, status));
        assert_eq!(p.read(&mut bytes), Ok(kept));
        assert_eq!(&bytes[..kept], &[12, 24, 36][..kept]);
        // The same while the clock changes, with nothing sampled before.
        s.with_device(|d, cx| d.receive_dma(cx, &[1, 2, 3], false, status));
        s.run(p.set_line(&s, LINE)).unwrap();
        s.run(p.set_line(&s, Line::new(115_200, LINE.flow)))
            .unwrap();
        while p.read(&mut bytes).unwrap() != 0 {}
        assert_eq!(push(&s, &[7, 8, 9], true), 3);
        assert_eq!(p.read(&mut bytes), Ok(3));
        assert_eq!(bytes, [7, 8, 9]);
    }
    s.run(p.stop(&s)).unwrap();
}

#[test]
fn stalled_transmit_times_out_before_source_change() {
    let s = world(UART);
    let mut cfg = fast(UART);
    cfg.timeouts.drain = hw::Bound::new(us(50), us(5));
    let mut p = DmaPort::new(s.mmio(), &s, payloads(&s), s.alloc(64, 64), cfg, select).unwrap();
    s.run(p.start(&s)).unwrap();
    s.with_device(|d, _| d.inject(Injection::Stall));
    assert_eq!(p.write(&[9]), Ok(1));
    assert!(matches!(
        s.run(p.set_line(&s, LINE)),
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    assert_eq!(p.source(), LOW);
    s.with_device(GeniModel::finish_tx);
    s.run(p.set_line(&s, LINE)).unwrap();
    assert_eq!(p.source(), HIGH);
    s.run(p.stop(&s)).unwrap();
}

fn exercise(plan: &Removal) -> Result<()> {
    let s = world(UART);
    let result = s
        .run_within(ms(80), async {
            let mut p = DmaPort::new(
                Faulty::new(s.mmio(), plan),
                &s,
                payloads(&s),
                s.alloc(64, 64),
                fast(UART),
                select,
            )?;
            p.start(&s).await?;
            p.set_line(&s, LINE).await?;
            p.write(&[7; 13])?;
            push(&s, &[6; 17], true);
            let mut v = [0; 17];
            p.read(&mut v)?;
            assert_eq!(v, [6; 17]);
            p.suspend(&s, 0xed).await?;
            for _ in 0..3 {
                p.wake_edge()?;
            }
            p.resume(&s).await?;
            assert_eq!(p.read(&mut v)?, 1);
            p.stop(&s).await
        })
        .unwrap();
    assert_eq!(audit::fences(&s.records(), regs::GENI).count(), 0);
    assert_eq!(audit::sync(&s.records(), regs::GENI).count(), 0);
    result
}
#[test]
fn dma_removal() {
    let clean = Removal::after(u64::MAX);
    exercise(&clean).unwrap();
    println!("serial DMA {} accesses", clean.accesses());
    for n in 0..=clean.accesses() {
        let plan = Removal::after(n);
        let result = exercise(&plan);
        if plan.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "n={n}");
        } else {
            result.unwrap();
        }
    }
}

#[test]
fn both_buffers_can_wait_across_a_baud_change() {
    let s = world(UART);
    let mut p = port(&s);
    s.run(p.start(&s)).unwrap();
    for complete in [false, true] {
        assert_eq!(push(&s, &[0, 1, 2], true), 3);
        p.service().unwrap();
        assert_eq!(push(&s, &[3, 4, 5], complete), 3);
        s.run(p.set_line(&s, LINE)).unwrap();
        assert_eq!(p.available(), 6);
        assert_eq!(push(&s, &[6], true), 0);
        let low = Line::new(115_200, Flow::Hold);
        s.run(p.set_line(&s, low)).unwrap();
        assert_eq!(p.available(), 6);
        s.run(p.set_line(&s, Line::new(low.baud, Flow::Ready)))
            .unwrap();
        assert_eq!(push(&s, &[6], true), 0);
        let mut dst = [0; 7];
        assert_eq!(p.read(&mut dst[..3]), Ok(3));
        assert_eq!(push(&s, &[6], true), 1);
        assert_eq!(p.read(&mut dst[3..]), Ok(4));
        assert_eq!(dst, [0, 1, 2, 3, 4, 5, 6]);
    }
    s.run(p.stop(&s)).unwrap();
}

#[test]
fn high_addresses_and_unmapped_spare() {
    use hw::{Segment, dma::Remap};
    use sim::{DmaAccess, DmaPages};
    let s = world(UART);
    let mut pages = DmaPages::new(4096).unwrap();
    let mut buffer = |tag: u64, access: Option<DmaAccess>| {
        let addr = BusAddr((tag << 32) | 0x4000);
        let d = s.alloc(4096, 4096);
        if let Some(access) = access {
            pages
                .capture(Segment::new(addr, 4096), access, |a| {
                    Some(d.bus_addr().offset(a.0 - addr.0))
                })
                .unwrap();
        }
        Remap::new(d, addr).ok().unwrap()
    };
    let pair = Payloads {
        tx: buffer(1, Some(DmaAccess::Read)),
        rx: buffer(2, Some(DmaAccess::Write)),
    };
    let spare = buffer(3, None);
    s.with_bus(|b| pages.install(b));
    let mut p = DmaPort::new(s.mmio(), &s, pair, spare, fast(UART), select).unwrap();
    s.run(p.start(&s)).unwrap();
    assert_eq!(s.mmio().read(regs::SE_DMA_RX_LEN), 2048);
    assert_eq!(p.write(&[0x7f; 511]), Ok(511));
    assert_eq!(s.mmio().read(regs::SE_DMA_TX_PTR_H), 1);
    assert_eq!(s.mmio().read(regs::SE_DMA_RX_PTR_H), 2);
    assert_eq!(push(&s, &[1, 2, 3, 4], true), 4);
    let mut bytes = [0; 4];
    assert_eq!(p.read(&mut bytes), Ok(4));
    assert_eq!(bytes, [1, 2, 3, 4]);
    assert_eq!(s.mmio().read(regs::SE_DMA_RX_PTR_H), 3);
    assert_eq!(push(&s, &[9, 10], true), 0);
    assert_eq!(p.read(&mut bytes), Err(Fault::Dma(4).into()));
    assert_eq!(bytes, [1, 2, 3, 4]);
    s.run(p.stop(&s)).unwrap();
    s.with_bus(sim::Bus::clear_dma_route);
}

#[test]
fn clock_provider_cancellation_keeps_mappings_owned() {
    for at in [1, 2] {
        let s = world(UART);
        let mut points = sim::Interruption::new(at);
        let mut p = DmaPort::new(
            s.mmio(),
            &s,
            payloads(&s),
            s.alloc(80, 64),
            fast(UART),
            async |_: u32| points.around(|| Some(HIGH)).await,
        )
        .unwrap();
        s.run(p.start(&s)).unwrap();
        assert!(s.run_within(ms(10), p.set_line(&s, LINE)).is_none());
        assert_eq!(p.state(), State::Busy);
        assert_eq!(p.source(), LOW);
        let mut p = p.into_buffers().err().unwrap();
        s.run(p.stop(&s)).unwrap();
        assert!(p.into_buffers().is_ok());
        assert!(points.hit());
    }
}

#[test]
fn futures_are_send() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    let h = NopHal::new();
    let buf = |base| HostDma::new([0_u8; 128], BusAddr(base));
    let mut p = DmaPort::new(
        ZeroMmio,
        &h,
        Payloads {
            tx: buf(0),
            rx: buf(128),
        },
        buf(256),
        fast(UART),
        select,
    )
    .unwrap();
    {
        let f = p.start(&h);
        assert_send(&f);
        println!("hs_start {}", size_of_val(&f));
    }
    {
        let f = p.set_line(&h, LINE);
        assert_send(&f);
        println!("hs_line {}", size_of_val(&f));
    }
    {
        let f = p.suspend(&h, 0xfd);
        assert_send(&f);
        println!("hs_suspend {}", size_of_val(&f));
    }
    {
        let f = p.resume(&h);
        assert_send(&f);
        println!("hs_resume {}", size_of_val(&f));
    }
    {
        let f = p.stop(&h);
        assert_send(&f);
        println!("hs_stop {}", size_of_val(&f));
    }
}
