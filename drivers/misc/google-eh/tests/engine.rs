//! Compression, decompression, interrupt handling and recovery.
mod common;
use common::{config, page, segment, world_with};
use core::pin::pin;
use google_eh::{
    Controller, Error, Fault, Invalid, Layout, Outcome, PAGE, Quirks, Source, State, Ticket,
    Unsupported, Wait,
    regs::{DCMD_DEST, DCMD_RES},
};
use google_eh_model::{
    Injection, Model, ModelConfig, buffers,
    codec::{Codec, Runs},
};
use hw::{BusAddr, DmaBuffer, Segment, exec::step, time::us};
use sim::{DMA_BASE, Sim};
#[test]
fn fifo_wrap_and_backpressure() {
    let (s, mut c) = world_with(config(Layout::Split), false);
    let src = page(&s, &[8; PAGE]);
    let request = segment(&src);
    assert_eq!(c.submit(&s, request), Err(Error::Invalid(Invalid::State)));
    assert_eq!(s.run(c.start(&s)).unwrap().vendor, 1);
    for batch in 0..4 {
        for n in 0..3 {
            assert_eq!(c.submit(&s, request), Ok(Some(Ticket((batch * 3 + n) % 8))));
        }
        assert_eq!(c.queue().free(), 0);
        assert_eq!(c.submit(&s, request), Ok(None));
        assert!(c.poll(&s).unwrap().is_none());
        assert_eq!(s.run(c.suspend(&s)), Err(Error::Invalid(Invalid::Busy)));
        s.advance(us(31));
        assert_eq!(c.ready(), Ok(3));
        for n in 0..3 {
            let done = c.poll(&s).unwrap().unwrap();
            assert_eq!(done.ticket, Ticket((batch * 3 + n) % 8));
            assert!(matches!(
                done.outcome,
                Outcome::Compressed { offset: 2048, .. }
            ));
            assert_eq!(done.copy(&mut [0; 1]), Err(Error::Invalid(Invalid::Length)));
        }
        assert_eq!(c.queue().free(), 3);
    }
    s.run(c.suspend(&s)).unwrap();
    assert_eq!(c.state(), State::Suspended);
    s.run(c.resume(&s)).unwrap();
    assert_eq!(c.queue().state().tail, 0);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.into_buffers().outputs.len(), PAGE * 4);
}
#[test]
fn block_selection() {
    for layout in [Layout::Page, Layout::Split] {
        let (s, mut c) = world_with(config(layout), false);
        s.run(c.start(&s)).unwrap();
        for len in [0, 100, 1500, 2500, 4096] {
            let mut raw = [0; PAGE];
            for (i, v) in raw[..len].iter_mut().enumerate() {
                *v = (i & 0xff) as u8;
            }
            let src = page(&s, &raw);
            c.submit(&s, segment(&src)).unwrap().unwrap();
            s.run(c.wait_ready(&s)).unwrap();
            let mut output = [0; PAGE];
            let done = c.poll(&s).unwrap().unwrap();
            let n = done.copy(&mut output).unwrap();
            match len {
                0 => {
                    assert_eq!(done.outcome, Outcome::Zero);
                    assert_eq!(n, 0);
                }
                4096 if layout == Layout::Split => {
                    assert_eq!(done.outcome, Outcome::Abort);
                    assert_eq!(n, 0);
                }
                4096 => {
                    assert_eq!(done.outcome, Outcome::Copied);
                    assert_eq!(output, raw);
                }
                _ => {
                    assert_eq!(Runs.decompress(&output[..n]), Some(raw));
                    if let Outcome::Compressed {
                        offset,
                        bytes,
                        hash,
                    } = done.outcome
                    {
                        assert_eq!(usize::from(bytes), n);
                        assert_eq!(hash, Runs.hash(&raw));
                        assert_eq!(
                            offset,
                            if layout == Layout::Split && n <= 1024 {
                                2048
                            } else {
                                0
                            }
                        );
                    } else {
                        panic!("expected a compressed block");
                    }
                }
            }
        }
    }
}
#[test]
fn independent_commands() {
    for status in [false, true] {
        let (s, mut c) = world_with(config(Layout::Page), status);
        s.run(c.start(&s)).unwrap();
        let dst = page(&s, &[0; PAGE]);
        let other = page(&s, &[0; PAGE]);
        let raw = [0x41; PAGE];
        let stream = Runs.compress(&raw);
        let input = page(&s, &stream);
        let mapped = Source::Mapped(Segment::new(input.bus_addr(), stream.len() as u32));
        let first = c
            .decompress(&s, mapped, segment(&dst), Some(Runs.hash(&raw)))
            .unwrap()
            .unwrap();
        assert_eq!(first.index(), 0);
        assert_eq!(
            s.with_device(|d, _| d.peek(DCMD_RES) >> 63),
            u64::from(status)
        );
        assert_eq!(c.poll_command(&s, first), Ok(false));
        assert_eq!(
            c.decompress(&s, mapped, segment(&dst), None),
            Err(Error::Invalid(Invalid::Buffer))
        );
        assert_eq!(
            c.submit(&s, segment(&dst)),
            Err(Error::Invalid(Invalid::Buffer))
        );
        assert_eq!(
            c.decompress(&s, Source::Bytes(&stream), segment(&input), None),
            Err(Error::Invalid(Invalid::Buffer))
        );
        let second = c
            .decompress(&s, Source::Bytes(&stream), segment(&other), Some(42))
            .unwrap()
            .unwrap();
        assert_eq!(second.index(), 1);
        let extra = s.alloc(PAGE, PAGE as u64);
        assert_eq!(c.decompress(&s, mapped, segment(&extra), None), Ok(None));
        assert_eq!(
            s.run(c.wait_command(&s, second)),
            Err(Error::Device(Fault::Decompression(6)))
        );
        assert!(s.irq_asserted());
        let irq = c.irq_handle().take_irq().unwrap();
        assert_eq!(irq.condition, 0x20);
        assert!(!s.irq_asserted());
        c.on_irq(&s, irq).unwrap();
        s.run(c.wait_command(&s, first)).unwrap();
        let mut result = [0; PAGE];
        dst.sync_for_cpu(0, PAGE);
        dst.read_bytes(0, &mut result);
        assert_eq!(result, raw);
        let err = c
            .decompress(&s, Source::Bytes(&[0x80]), segment(&dst), None)
            .unwrap()
            .unwrap();
        assert_ne!(err, first);
        assert_eq!(c.poll_command(&s, first), Err(Error::Invalid(Invalid::Tag)));
        assert_eq!(
            s.run(c.wait_command(&s, err)),
            Err(Error::Device(Fault::Decompression(4)))
        );
        assert_eq!(c.active_commands(), 0);
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn cancel_and_timeout() {
    let (s, mut c) = world_with(config(Layout::Page), true);
    {
        let mut f = pin!(c.start(&s));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(c.state(), State::Resetting);
    s.run(c.recover(&s)).unwrap();
    s.with_device(|d, _| d.inject(Injection::Compression(true)));
    let src = page(&s, &[0; PAGE]);
    c.submit(&s, segment(&src)).unwrap().unwrap();
    assert!(matches!(
        s.run(c.wait_ready(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Compress,
            ..
        })
    ));
    assert_eq!(c.queue().outstanding(), 1);
    s.with_device(|d, _| d.inject(Injection::Compression(false)));
    s.run(c.wait_ready(&s)).unwrap();
    assert_eq!(c.poll(&s).unwrap().unwrap().outcome, Outcome::Zero);
    s.with_device(|d, _| d.inject(Injection::Decompression(true)));
    let bytes = Runs.compress(&[4; PAGE]);
    let tag = c
        .decompress(&s, Source::Bytes(&bytes), segment(&src), None)
        .unwrap()
        .unwrap();
    {
        let mut f = pin!(c.wait_command(&s, tag));
        assert!(step(f.as_mut()).is_pending());
    }
    assert!(matches!(
        s.run(c.wait_command(&s, tag)),
        Err(Error::Timeout {
            waiting_for: Wait::Decompress,
            ..
        })
    ));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Invalid(Invalid::Busy)));
    s.with_device(|d, _| d.inject(Injection::Decompression(false)));
    s.run(c.wait_command(&s, tag)).unwrap();
    assert_eq!(s.with_device(|d, _| d.peek(DCMD_DEST) & 0xe), 2);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn bad_completions() {
    let (s, mut c) = world_with(config(Layout::Page), false);
    s.run(c.start(&s)).unwrap();
    let src = page(&s, &[3; PAGE]);
    for status in [5, 6] {
        s.with_device(|d, _| d.inject(Injection::Descriptor(status)));
        c.submit(&s, segment(&src)).unwrap().unwrap();
        s.run(c.wait_ready(&s)).unwrap();
        let irq = c.take_irq().unwrap();
        let done = c.poll(&s).unwrap().unwrap();
        assert_eq!(done.copy(&mut []), Ok(0));
        if status == 5 {
            assert_eq!(done.outcome, Outcome::Error);
            c.on_irq(&s, irq).unwrap();
            assert_eq!(c.state(), State::Running);
        } else {
            assert_eq!(done.outcome, Outcome::Halted);
            assert!(irq.fatal());
            assert!(irq.bus_address().unwrap().is_aligned(64));
            assert_eq!(c.state(), State::Failed);
            s.run(c.recover(&s)).unwrap();
        }
    }
    s.with_device(|d, _| d.inject(Injection::Selection(32)));
    c.submit(&s, segment(&src)).unwrap().unwrap();
    s.run(c.wait_ready(&s)).unwrap();
    assert!(matches!(c.poll(&s), Err(Error::Device(Fault::Descriptor))));
    assert_eq!(c.queue().outstanding(), 1);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.queue().outstanding(), 0);
    s.with_device(|d, _| d.inject(Injection::Completed(2)));
    assert!(matches!(c.poll(&s), Err(Error::Device(Fault::Index(2)))));
    s.run(c.recover(&s)).unwrap();
    s.with_device(|d, _| d.inject(Injection::Error(1)));
    let irq = c.irq_handle().take_irq().unwrap();
    assert_eq!(c.on_irq(&s, irq), Err(Error::Device(Fault::Engine(1))));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn platform_reset() {
    let mut cfg = config(Layout::Split);
    cfg.quirks = Quirks::IGNORE_GCTRL_RESET;
    let (s, mut c) = world_with(cfg, true);
    s.with_device(|d, _| {
        d.inject(Injection::Global(true));
        d.inject(Injection::Decompression(true));
    });
    s.run(c.start(&s)).unwrap();
    let dst = page(&s, &[0; PAGE]);
    let src = [5; 80];
    let tag = c
        .decompress(&s, Source::Bytes(&src), segment(&dst), None)
        .unwrap()
        .unwrap();
    assert_eq!(
        s.run(c.recover(&s)),
        Err(Error::Unsupported(Unsupported::Reset))
    );
    s.with_device(|d, _| d.inject(Injection::Reset));
    s.run(c.after_reset(&s)).unwrap();
    assert_eq!(c.poll_command(&s, tag), Err(Error::Invalid(Invalid::Tag)));
    assert_eq!(c.active_commands(), 0);
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn reset_bounds() {
    for (event, want) in [
        (Injection::Global(true), Wait::Global),
        (Injection::Fifo(true), Wait::Fifo),
    ] {
        let (s, mut c) = world_with(config(Layout::Page), false);
        s.with_device(|d, _| d.inject(event));
        let result = s.run_within(us(50), c.start(&s)).unwrap();
        assert!(matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==want));
        assert_eq!(c.state(), State::Failed);
    }
    let (s, mut c) = world_with(config(Layout::Page), false);
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(c.start(&s)), Err(Error::Gone));
}
#[test]
fn unsupported() {
    let cfg = config(Layout::Page);
    for (flags, want) in [
        (1 << 5, Unsupported::Descriptor(1)),
        (1 << 8, Unsupported::Commands(1)),
        (8 << 8, Unsupported::Result),
    ] {
        let s = Sim::new(
            Model::new(ModelConfig {
                features: flags,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(s.mmio(), buffers(&s, cfg, true), cfg).unwrap();
        assert_eq!(s.run(c.start(&s)), Err(Error::Unsupported(want)));
    }
}
#[test]
fn validate_before_submission() {
    let (s, mut c) = world_with(config(Layout::Page), true);
    s.run(c.start(&s)).unwrap();
    let pos = s.records().len();
    for s1 in [
        Segment::new(BusAddr(1), 4096),
        Segment::new(BusAddr(0), 32),
        Segment::new(BusAddr(1 << 40), 4096),
    ] {
        assert_eq!(c.submit(&s, s1), Err(Error::Invalid(Invalid::Page)));
    }
    let dst = Segment::new(BusAddr(0x5000), 4096);
    for source in [
        Source::Bytes(&[]),
        Source::Bytes(&[0; 4097]),
        Source::Mapped(Segment::new(BusAddr(65), 2)),
    ] {
        assert_eq!(
            c.decompress(&s, source, dst, None),
            Err(Error::Invalid(Invalid::Source))
        );
    }
    assert_eq!(s.records().len(), pos);
    let b = c.into_buffers();
    let alias = segment(&b.outputs);
    let mut fresh = Controller::new(s.mmio(), b, config(Layout::Page)).unwrap();
    s.run(fresh.start(&s)).unwrap();
    assert_eq!(
        fresh.submit(&s, alias),
        Err(Error::Invalid(Invalid::Buffer))
    );
}

#[test]
fn concurrent_no_writeback() {
    let cfg = config(Layout::Page);
    let s = Sim::new(
        Model::new(ModelConfig {
            features: 8 << 8,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), buffers(&s, cfg, false), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let src = page(&s, &[1; PAGE]);
    let dst = page(&s, &[0; PAGE]);
    c.submit(&s, segment(&src)).unwrap().unwrap();
    s.advance(us(1));
    let bytes = Runs.compress(&[9; PAGE]);
    let command = c
        .decompress(&s, Source::Bytes(&bytes), segment(&dst), None)
        .unwrap()
        .unwrap();
    s.advance(us(5));
    assert_eq!(c.poll_command(&s, command), Ok(true));
    assert_eq!(c.ready(), Ok(0));
    s.advance(us(4));
    assert_eq!(c.ready(), Ok(1));
    c.poll(&s).unwrap().unwrap();
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn handoff() {
    use google_eh::{Cursor, Queue};
    let (s, _) = world_with(config(Layout::Page), false);
    let b = buffers(&s, config(Layout::Page), false);
    let ring = b.fifo.bus_addr();
    let cursor = Cursor { head: 7, tail: 2 };
    let q = Queue::from_parts(b.fifo, b.outputs, 4, Layout::Page, cursor).unwrap();
    assert_eq!(q.state(), cursor);
    assert_eq!(q.outstanding(), 3);
    let (fifo, outputs) = q.into_buffers();
    assert_eq!(fifo.bus_addr(), ring);
    assert!(
        Queue::from_parts(fifo, outputs, 4, Layout::Page, Cursor { head: 0, tail: 4 }).is_err()
    );
}
#[test]
fn resources() {
    let (s, _) = world_with(config(Layout::Page), false);
    let cfg = config(Layout::Split);
    let mut b = buffers(&s, cfg, true);
    b.outputs = s.alloc(PAGE, PAGE as u64);
    assert!(matches!(
        Controller::new(s.mmio(), b, cfg),
        Err(Error::Invalid(Invalid::Buffer))
    ));
    let mut b = buffers(&s, cfg, true);
    b.results = Some(s.alloc(32, 64));
    assert!(matches!(
        Controller::new(s.mmio(), b, cfg),
        Err(Error::Invalid(Invalid::Buffer))
    ));
    let mut timed = cfg;
    timed.timeouts.global.poll = us(0);
    assert!(matches!(
        Controller::new(s.mmio(), buffers(&s, cfg, false), timed),
        Err(Error::Invalid(Invalid::Timing))
    ));
}
#[test]
fn unrecognized_status() {
    let (s, mut c) = world_with(config(Layout::Page), false);
    s.run(c.start(&s)).unwrap();
    let p = page(&s, &[0; PAGE]);
    s.with_device(|d, _| d.inject(Injection::Command(3)));
    let tag = c
        .decompress(&s, Source::Bytes(&[0x82, 1]), segment(&p), None)
        .unwrap()
        .unwrap();
    assert_eq!(
        s.run(c.wait_command(&s, tag)),
        Err(Error::Device(Fault::Decompression(3)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.active_commands(), 1);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.active_commands(), 0);
    s.run(c.stop(&s)).unwrap();
}
