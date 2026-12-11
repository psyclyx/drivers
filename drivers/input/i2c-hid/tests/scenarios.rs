//! Scenario tests: the driver against the model over the ideal adapter,
//! checking Linux's sequences (the bytes on the bus, their order, the
//! delays between them) and the outcomes.

mod common;

use common::*;
use hid::{ReportSizes, ReportType};
use hw::Instant;
use i2c::{Addr, Client, ErrorKind};
use i2c_hid::quirks::{HidId, lookup};
use i2c_hid::wire::input::max_wire_len;
use i2c_hid::wire::{DescError, HidDesc};
use i2c_hid::{
    Config, Error, Fault as HidFault, I2cHid, Input, Invalid, PowerState, Quirks, ResetAck, State,
    Unsupported, Wait, polled,
};
use i2c_hid_model::{Fault, MOUSE_RDESC, ModelConfig};
use i2c_model::BusEvent;

#[test]
fn attach_touches_nothing() {
    let (_sim, bus, dev) = world(ModelConfig::default());
    assert_eq!(bus.bus.events(), &[]);
    assert_eq!(dev.desc(), None);
    assert_eq!(dev.quirks(), Quirks::NONE);
    assert_eq!(
        I2cHid::new(Client::new(Addr::new(0)), linux_cfg()),
        Err(Invalid::Address)
    );
}

#[test]
fn descriptor_fetch() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    let desc = sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(desc, ModelConfig::default().desc);
    assert_eq!(dev.id(), Some(HidId::new(0x1234, 0x5678)));
    // i2c_hid_probe_address: one 1-byte read; then the descriptor register
    // written and 30 bytes read back with a repeated START.
    let ev = bus.bus.events();
    assert_eq!(
        ev[0],
        BusEvent::Start {
            addr: ADDR,
            read: true,
            ack: true
        }
    );
    assert!(matches!(ev[1], BusEvent::Read(_)));
    assert_eq!(ev[2], BusEvent::Stop);
    assert_eq!(writes(&bus), vec![vec![0x01, 0x00]]);
    let reads = ev.iter().filter(|e| matches!(e, BusEvent::Read(_))).count();
    assert_eq!(reads, 1 + 30);
}

#[test]
fn nothing_at_the_address_is_controller_gone() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bus.bus.detach(ADDR);
    assert_eq!(sim.run(dev.identify(&mut bus, &sim)), Err(Error::Gone));
    // Tried twice, 400 µs apart (i2c_hid_probe_address).
    assert_eq!(bus.transfers, 2);
    assert!(sim.now() >= Instant::from_nanos(400_000));
}

#[test]
fn sleepy_part_answers_the_second_probe() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    model(&mut bus).inject(Fault::NakNext(1));
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(model(&mut bus).stats().naks, 1);
}

#[test]
fn bad_descriptors_are_rejected_in_linux_order() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    model(&mut bus).inject(Fault::BadVersion(0x0200));
    assert_eq!(
        sim.run(dev.identify(&mut bus, &sim)),
        Err(Error::Device(HidFault::Descriptor(DescError::Version(
            0x0200
        ))))
    );
    assert_eq!(dev.desc(), None);

    let mut cfg = ModelConfig::default();
    cfg.desc.hid_desc_length = 28;
    let (sim, mut bus, mut dev) = world(cfg);
    assert_eq!(
        sim.run(dev.fetch_descriptor(&mut bus, &sim)),
        Err(Error::Device(HidFault::Descriptor(DescError::Length(28))))
    );

    let mut cfg = ModelConfig::default();
    cfg.desc.report_desc_length = 0;
    let (sim, mut bus, mut dev) = world(cfg);
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    let mut out = [0u8; 16];
    assert_eq!(
        sim.run(dev.parse(&mut bus, &sim, attn(&sim), &mut out)),
        Err(Error::Device(HidFault::Descriptor(
            DescError::ReportDescLength(0)
        )))
    );
}

#[test]
fn operations_before_the_descriptor_are_refused() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    assert_eq!(
        sim.run(dev.set_power(&mut bus, &sim, PowerState::On)),
        Err(Error::Invalid(Invalid::NoDescriptor))
    );
    let mut buf = [0u8; 8];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Err(Error::Invalid(Invalid::NoDescriptor))
    );
    assert_eq!(bus.bus.events(), &[]);
}

#[test]
fn reset_handshake_follows_linux() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    bus.bus.clear_events();
    let t0 = sim.now();
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::Acked);
    // SET_POWER ON, RESET, (ack read), SET_POWER ON.
    assert_eq!(
        commands(&bus),
        vec![SET_POWER_ON.to_vec(), RESET.to_vec(), SET_POWER_ON.to_vec()]
    );
    // The ack was a plain read of min(wMaxInputLength, 64) bytes.
    let reads = bus
        .bus
        .events()
        .iter()
        .filter(|e| matches!(e, BusEvent::Read(_)))
        .count();
    assert_eq!(reads, 6);
    // 60 ms after each PWR_ON, the 5 ms reset in between.
    let took = sim.now().since(t0);
    assert!(took >= ms(125) && took < ms(130), "{took:?}");
    assert!(!dev.reset_pending());
    assert_eq!(dev.power(), Some(PowerState::On));
    let st = model(&mut bus).stats();
    assert_eq!((st.resets, st.resets_done, st.power_on), (1, 1, 2));
}

#[test]
fn reset_without_ack_times_out_and_carries_on() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    model(&mut bus).inject(Fault::NoIrqAfterReset);
    let t0 = sim.now();
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::TimedOut);
    let took = sim.now().since(t0);
    // 60 + 1000 (+ a poll) + 60.
    assert!(took >= ms(1120) && took < ms(1125), "{took:?}");
    assert!(!dev.reset_pending());
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.starts_with("device did not ack reset"))
    );
}

#[test]
fn no_irq_after_reset_quirk_waits_the_fixed_delay() {
    // Hantick 5288 is in i2c_hid_quirks[] with NO_IRQ_AFTER_RESET.
    let cfg = ModelConfig::mouse(0x0911, 0x5288);
    let (sim, mut bus, mut dev) = world(cfg);
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(
        dev.quirks(),
        Quirks::NO_IRQ_AFTER_RESET | Quirks::BAD_INPUT_SIZE
    );
    model(&mut bus).inject(Fault::NoIrqAfterReset);
    let t0 = sim.now();
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::Assumed);
    let took = sim.now().since(t0);
    assert_eq!(took, ms(60 + 100 + 60));
}

#[test]
fn slow_reset_is_waited_for_up_to_the_bound() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    model(&mut bus).inject(Fault::SlowReset(ms(700)));
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::Acked);
    model(&mut bus).clear_faults();
    model(&mut bus).inject(Fault::SlowReset(ms(1500)));
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::TimedOut);
    // The late acknowledgement arrives with nothing pending: Empty.
    sim.advance(ms(1000));
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::Empty)
    );
}

#[test]
fn no_wakeup_after_reset_skips_the_second_power_on() {
    // ELAN (0x04f3, any product): NO_WAKEUP_AFTER_RESET | BOGUS_IRQ.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x04f3, 0x2a1c));
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(dev.quirks(), lookup(HidId::new(0x04f3, 0)));
    bus.bus.clear_events();
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::Acked);
    assert_eq!(commands(&bus), vec![SET_POWER_ON.to_vec(), RESET.to_vec()]);
}

#[test]
fn report_descriptor_after_reset() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    let (desc, rdesc) = bring_up(&sim, &mut bus, &mut dev);
    assert_eq!(rdesc, MOUSE_RDESC);
    assert_eq!(usize::from(desc.report_desc_length), rdesc.len());
    // The report descriptor register is read after the reset completed.
    let w = writes(&bus);
    let pos_reset = w.iter().position(|x| x[..] == RESET).unwrap();
    let pos_rdesc = w.iter().position(|x| x[..] == [0x02, 0x00]).unwrap();
    assert!(pos_rdesc > pos_reset);
    let sizes = ReportSizes::scan(&rdesc).unwrap();
    assert_eq!(
        max_wire_len(&sizes, ReportType::Input),
        u32::from(desc.max_input_length)
    );
}

#[test]
fn lifecycle_transitions_are_reported() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    assert_eq!(dev.state(), State::Attached);
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(dev.state(), State::Identified);
    bring_up(&sim, &mut bus, &mut dev);
    assert_eq!(dev.state(), State::On);
    let ev = sim.events();
    for to in ["-> On", "-> Resetting"] {
        assert!(ev.iter().any(|e| e.contains(to)), "{to} in {ev:?}");
    }
    sim.run(dev.suspend(&mut bus, &sim)).unwrap();
    assert_eq!(
        (dev.state(), dev.power()),
        (State::Asleep, Some(PowerState::Sleep))
    );
}

#[test]
fn report_descriptor_buffer_too_small() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    let mut out = [0u8; 10];
    assert_eq!(
        sim.run(dev.parse(&mut bus, &sim, attn(&sim), &mut out)),
        Err(Error::Invalid(Invalid::BufferTooSmall {
            need: MOUSE_RDESC.len(),
            have: 10
        }))
    );
}

#[test]
fn parse_retries_a_failed_reset_after_a_second() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    // Both SET_POWER ON tries of the first start_hwreset are NAKed.
    model(&mut bus).inject(Fault::NakNext(2));
    let t0 = sim.now();
    let mut out = [0u8; 256];
    let n = sim
        .run(dev.parse(&mut bus, &sim, attn(&sim), &mut out))
        .unwrap();
    assert_eq!(&out[..n], MOUSE_RDESC);
    assert!(sim.now().since(t0) >= ms(1000 + 125));
    assert_eq!(model(&mut bus).stats().resets, 1);
}

#[test]
fn parse_gives_up_after_four_attempts() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    model(&mut bus).inject(Fault::NakOpcode(i2c_hid::Opcode::RESET));
    let t0 = sim.now();
    let mut out = [0u8; 256];
    assert_eq!(
        sim.run(dev.parse(&mut bus, &sim, attn(&sim), &mut out)),
        Err(Error::Device(HidFault::Bus(ErrorKind::DataNak)))
    );
    // tries = 3: four attempts, each SET_POWER ON, RESET (NAKed),
    // SET_POWER SLEEP, then a second's back-off.
    let st = model(&mut bus).stats();
    assert_eq!((st.power_on, st.power_sleep, st.resets), (4, 4, 0));
    assert!(sim.now().since(t0) >= ms(4 * (60 + 1000)));
    assert!(!dev.reset_pending());
}

#[test]
fn input_reports_in_order() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    for r in [[1u8, 1, 2, 3], [1, 0, 0xff, 0x80], [1, 7, 0, 0]] {
        model(&mut bus).queue_input(&r);
    }
    for want in [[1u8, 1, 2, 3], [1, 0, 0xff, 0x80], [1, 7, 0, 0]] {
        let mut buf = [0u8; 64];
        let i = sim
            .run(dev.poll_input(&mut bus, &sim, attn(&sim), &mut buf, ms(10)))
            .unwrap();
        assert_eq!(
            i,
            Input::Report {
                len: 4,
                clamped: false
            }
        );
        assert_eq!(i.report(&buf), Some(&want[..]));
    }
    assert!(!bus.bus.irq_asserted(ADDR));
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.poll_input(&mut bus, &sim, attn(&sim), &mut buf, ms(5))),
        Err(Error::Timeout {
            waiting_for: Wait::Input,
            timeout: hw::Timeout::new(ms(5))
        })
    );
}

#[test]
fn input_read_is_capped_at_the_buffer_and_max_input_length() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    assert_eq!(dev.input_read_len::<ErrorKind>(64), Ok(6));
    assert_eq!(dev.input_read_len::<ErrorKind>(4), Ok(4));
    assert_eq!(
        dev.input_read_len::<ErrorKind>(1),
        Err(Error::Invalid(Invalid::BufferTooSmall { need: 2, have: 1 }))
    );
    // A 4-byte buffer cannot hold the 6-byte report: incomplete, dropped.
    model(&mut bus).queue_input(&[1, 2, 3, 4]);
    let mut buf = [0u8; 4];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::Incomplete { claimed: 6 })
    );
}

#[test]
fn reset_ack_in_the_input_stream() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).queue_input(&[1, 1, 1, 1]);
    // Start a reset by hand; the device drops its queue and acks later.
    sim.run(dev.start_reset(&mut bus, &sim)).unwrap();
    assert!(dev.reset_pending());
    let mut buf = [0u8; 64];
    // Before the ack the line stays up: the device is busy resetting (a
    // read now would answer length 0 too, which is why the reset wait
    // reads only on the line).
    assert!(!attn(&sim)(&mut bus));
    assert!(dev.reset_pending());
    sim.advance(ms(5));
    assert!(attn(&sim)(&mut bus));
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::ResetAck)
    );
    assert!(!dev.reset_pending());
    // finish_reset now finds nothing pending and just powers on.
    assert_eq!(
        sim.run(dev.finish_reset(&mut bus, &sim, attn(&sim))),
        Ok(ResetAck::Acked)
    );
}

#[test]
fn sync_interrupt_entry() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    assert_eq!(dev.on_input(&[0, 0]), Input::Empty);
    sim.run(dev.start_reset(&mut bus, &sim)).unwrap();
    assert_eq!(
        dev.on_input(&[6, 0, 1, 2, 3, 4]),
        Input::Report {
            len: 4,
            clamped: false
        }
    );
    assert!(dev.reset_pending());
    assert_eq!(dev.on_input(&[0, 0, 0, 0, 0, 0]), Input::ResetAck);
    assert!(!dev.reset_pending());
    assert_eq!(dev.on_input(&[1]), Input::Incomplete { claimed: 0 });
}

#[test]
fn bogus_length_is_dropped_or_clamped() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).inject(Fault::BogusInputLength(0x50));
    model(&mut bus).queue_input(&[1, 2, 3, 4]);
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::Incomplete { claimed: 0x50 })
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.starts_with("incomplete report"))
    );

    // Lenovo Legion Y720 (BAD_INPUT_SIZE): the read size stands in.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x048d, 0x837a));
    bring_up(&sim, &mut bus, &mut dev);
    assert_eq!(dev.quirks(), Quirks::BAD_INPUT_SIZE);
    model(&mut bus).inject(Fault::BogusInputLength(0x50));
    model(&mut bus).queue_input(&[1, 2, 3, 4]);
    let i = sim.run(dev.read_input(&mut bus, &sim, &mut buf)).unwrap();
    assert_eq!(
        i,
        Input::Report {
            len: 4,
            clamped: true
        }
    );
    assert_eq!(i.report(&buf), Some(&[1, 2, 3, 4][..]));
}

#[test]
fn bogus_irq_only_quiet_with_the_quirk() {
    let (sim, mut bus, mut dev) = world_with(
        ModelConfig::default(),
        linux_cfg().with_quirks(Quirks::BOGUS_IRQ),
    );
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).inject(Fault::BogusIrq);
    let mut buf = [0u8; 64];
    assert!(attn(&sim)(&mut bus));
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::Bogus)
    );
    // A real report still gets through the storm.
    model(&mut bus).queue_input(&[1, 9, 9, 9]);
    let i = sim
        .run(dev.poll_input(&mut bus, &sim, attn(&sim), &mut buf, ms(10)))
        .unwrap();
    assert_eq!(i.report(&buf), Some(&[1, 9, 9, 9][..]));

    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).inject(Fault::BogusIrq);
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Ok(Input::Incomplete { claimed: 0xffff })
    );
}

#[test]
fn get_report_short_and_escaped_ids() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).set_report_data(ReportType::Feature, 0x20, &[0xde, 0xad, 0xbe, 0xef]);
    model(&mut bus).set_report_data(ReportType::Input, 1, &[4, 5, 6]);
    bus.bus.clear_events();
    let mut buf = [0u8; 16];
    let n = sim
        .run(dev.get_report(&mut bus, &sim, ReportType::Feature, 0x20, &mut buf))
        .unwrap();
    assert_eq!(&buf[..n], &[0x20, 0xde, 0xad, 0xbe, 0xef]);
    // [cmd reg][0x3F escape, GET_REPORT, id][data reg]
    assert_eq!(writes(&bus), vec![vec![5, 0, 0x3f, 0x02, 0x20, 6, 0]]);
    bus.bus.clear_events();
    let n = sim
        .run(dev.get_report(&mut bus, &sim, ReportType::Input, 1, &mut buf))
        .unwrap();
    assert_eq!(&buf[..n], &[1, 4, 5, 6]);
    assert_eq!(writes(&bus), vec![vec![5, 0, 0x11, 0x02, 6, 0]]);
    // A report the device has nothing for: empty.
    assert_eq!(
        sim.run(dev.get_report(&mut bus, &sim, ReportType::Feature, 7, &mut buf)),
        Ok(1)
    );
    assert_eq!(
        sim.run(dev.get_report(&mut bus, &sim, ReportType::Output, 3, &mut buf)),
        Err(Error::Invalid(Invalid::ReportType))
    );
    // A buffer shorter than the report truncates it (Linux: min(recv_len, ret_count - 2)).
    let mut small = [0u8; 4];
    assert_eq!(
        sim.run(dev.get_report(&mut bus, &sim, ReportType::Feature, 0x20, &mut small)),
        Ok(2)
    );
    assert_eq!(&small[..2], &[0x20, 0xde]);
}

#[test]
fn get_report_wrong_id_is_rejected() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).set_report_data(ReportType::Feature, 0x20, &[1]);
    model(&mut bus).inject(Fault::WrongReportId);
    let mut buf = [0u8; 16];
    assert_eq!(
        sim.run(dev.get_report(&mut bus, &sim, ReportType::Feature, 0x20, &mut buf)),
        Err(Error::Device(HidFault::ReportIdMismatch {
            want: 0x20,
            got: 0x21
        }))
    );
}

#[test]
fn set_report_and_output_report() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    bus.bus.clear_events();
    let mut scratch = [0u8; 32];
    sim.run(dev.set_report(
        &mut bus,
        &sim,
        ReportType::Feature,
        0x20,
        &[9, 8, 7, 6],
        &mut scratch,
    ))
    .unwrap();
    assert_eq!(
        writes(&bus),
        vec![vec![5, 0, 0x3f, 0x03, 0x20, 6, 0, 7, 0, 0x20, 9, 8, 7, 6]]
    );
    assert_eq!(
        model(&mut bus).report_data(ReportType::Feature, 0x20),
        Some(&[9, 8, 7, 6][..])
    );
    sim.run(dev.set_report(&mut bus, &sim, ReportType::Output, 3, &[0x55], &mut scratch))
        .unwrap();
    assert_eq!(
        model(&mut bus).report_data(ReportType::Output, 3),
        Some(&[0x55][..])
    );
    bus.bus.clear_events();
    sim.run(dev.output_report(&mut bus, &sim, 3, &[0x0a], &mut scratch))
        .unwrap();
    assert_eq!(writes(&bus), vec![vec![4, 0, 4, 0, 3, 0x0a]]);
    assert_eq!(model(&mut bus).outputs(), &[(3, vec![0x0a])]);
    assert_eq!(model(&mut bus).stats().protocol_errors, 0);
    assert_eq!(
        sim.run(dev.set_report(&mut bus, &sim, ReportType::Input, 1, &[1], &mut scratch)),
        Err(Error::Invalid(Invalid::ReportType))
    );
    assert_eq!(
        sim.run(dev.set_report(
            &mut bus,
            &sim,
            ReportType::Feature,
            0x20,
            &[0; 40],
            &mut scratch
        )),
        Err(Error::Invalid(Invalid::BufferTooSmall {
            need: 50,
            have: 32
        }))
    );
}

#[test]
fn output_register_absent_is_unsupported() {
    let mut cfg = ModelConfig::default();
    cfg.desc.max_output_length = 0;
    let (sim, mut bus, mut dev) = world(cfg);
    bring_up(&sim, &mut bus, &mut dev);
    let mut scratch = [0u8; 8];
    assert_eq!(
        sim.run(dev.output_report(&mut bus, &sim, 3, &[1], &mut scratch)),
        Err(Error::Unsupported(Unsupported::OutputRegister))
    );
}

#[test]
fn power_sleep_and_wake_retry() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    sim.run(dev.set_power(&mut bus, &sim, PowerState::Sleep))
        .unwrap();
    assert_eq!(model(&mut bus).power(), PowerState::Sleep);
    // Asleep: a queued report does not raise the line.
    model(&mut bus).queue_input(&[1, 0, 0, 0]);
    assert!(!attn(&sim)(&mut bus));
    // The part misses the first ON (asleep); Linux retries after 400 µs
    // and then waits 60 ms.
    model(&mut bus).inject(Fault::NakNext(1));
    let t0 = sim.now();
    sim.run(dev.set_power(&mut bus, &sim, PowerState::On))
        .unwrap();
    assert_eq!(sim.now().since(t0), us(400) + ms(60));
    assert_eq!(model(&mut bus).power(), PowerState::On);
    assert!(attn(&sim)(&mut bus));
    // SLEEP is not retried.
    model(&mut bus).inject(Fault::NakNext(1));
    assert_eq!(
        sim.run(dev.set_power(&mut bus, &sim, PowerState::Sleep)),
        Err(Error::Gone)
    );
    assert_eq!(dev.power(), Some(PowerState::On));
    // ON fails twice: gone.
    model(&mut bus).inject(Fault::NakNext(2));
    assert_eq!(
        sim.run(dev.set_power(&mut bus, &sim, PowerState::On)),
        Err(Error::Gone)
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l == "failed to change power setting.")
    );
}

#[test]
fn suspend_resume_quirks() {
    // Plain device: SLEEP on suspend, ON on resume.
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    bus.bus.clear_events();
    sim.run(dev.suspend(&mut bus, &sim)).unwrap();
    sim.run(dev.resume(&mut bus, &sim, attn(&sim))).unwrap();
    assert_eq!(
        commands(&bus),
        vec![SET_POWER_SLEEP.to_vec(), SET_POWER_ON.to_vec()]
    );

    // Cirque 1063: NO_SLEEP_ON_SUSPEND.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x0488, 0x1063));
    bring_up(&sim, &mut bus, &mut dev);
    bus.bus.clear_events();
    sim.run(dev.suspend(&mut bus, &sim)).unwrap();
    assert_eq!(commands(&bus), Vec::<Vec<u8>>::new());

    // ALPS: RESET_ON_RESUME.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x044e, 0x1215));
    bring_up(&sim, &mut bus, &mut dev);
    sim.run(dev.suspend(&mut bus, &sim)).unwrap();
    sim.run(dev.resume(&mut bus, &sim, attn(&sim))).unwrap();
    assert_eq!(model(&mut bus).stats().resets, 2);

    // Goodix 0d42: DELAY_WAKEUP_AFTER_RESUME.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x27c6, 0x0d42));
    bring_up(&sim, &mut bus, &mut dev);
    let t0 = sim.now();
    sim.run(dev.resume(&mut bus, &sim, attn(&sim))).unwrap();
    assert_eq!(sim.now().since(t0), ms(1500 + 60));

    // Shutdown is SLEEP.
    bus.bus.clear_events();
    sim.run(dev.shutdown(&mut bus, &sim)).unwrap();
    assert_eq!(commands(&bus), vec![SET_POWER_SLEEP.to_vec()]);
}

#[test]
fn re_power_on_quirk_at_start() {
    // QTEC (any product): RE_POWER_ON.
    let (sim, mut bus, mut dev) = world(ModelConfig::mouse(0x6243, 1));
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    let mut out = [0u8; 256];
    sim.run(dev.parse(&mut bus, &sim, attn(&sim), &mut out))
        .unwrap();
    let before = model(&mut bus).stats().power_on;
    sim.run(dev.start(&mut bus, &sim)).unwrap();
    assert_eq!(model(&mut bus).stats().power_on, before + 1);
    // Others: nothing.
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    let before = model(&mut bus).stats().power_on;
    sim.run(dev.start(&mut bus, &sim)).unwrap();
    assert_eq!(model(&mut bus).stats().power_on, before);
}

#[test]
fn device_vanishes_after_bring_up() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    model(&mut bus).vanish();
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Err(Error::Gone)
    );
    assert!(!attn(&sim)(&mut bus));
    // A reset against a vanished device: SET_POWER fails, gone.
    assert_eq!(
        sim.run(dev.reset(&mut bus, &sim, attn(&sim))),
        Err(Error::Gone)
    );
}

#[test]
fn adapter_errors_pass_through() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    bring_up(&sim, &mut bus, &mut dev);
    bus.inject(i2c_model::Fault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 1,
    });
    let mut buf = [0u8; 64];
    assert_eq!(
        sim.run(dev.read_input(&mut bus, &sim, &mut buf)),
        Err(Error::Device(HidFault::Bus(ErrorKind::ArbitrationLost)))
    );
}

#[test]
fn polled_mode_works_on_a_conforming_device() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    let mut out = [0u8; 256];
    let n = sim
        .run(dev.parse(&mut bus, &sim, polled(), &mut out))
        .unwrap();
    assert_eq!(&out[..n], MOUSE_RDESC);
    model(&mut bus).queue_input(&[1, 3, 3, 3]);
    let mut buf = [0u8; 64];
    let i = sim
        .run(dev.poll_input(&mut bus, &sim, polled(), &mut buf, ms(10)))
        .unwrap();
    assert_eq!(i.report(&buf), Some(&[1, 3, 3, 3][..]));
}

#[test]
fn descriptor_override_skips_the_fetch() {
    let (sim, mut bus, mut dev) = world(ModelConfig::default());
    let mut d = ModelConfig::mouse(0x0911, 0x5288).desc;
    assert_eq!(dev.use_descriptor(d), Ok(()));
    assert_eq!(
        dev.quirks(),
        Quirks::NO_IRQ_AFTER_RESET | Quirks::BAD_INPUT_SIZE
    );
    d.bcd_version = 0;
    assert_eq!(dev.use_descriptor(d), Err(DescError::Version(0)));
    let _ = (sim, &mut bus);
    // A fixed quirk set wins over the table.
    let mut dev2 =
        I2cHid::new(Client::new(ADDR), Config::new(1).with_quirks(Quirks::NONE)).unwrap();
    dev2.use_descriptor(HidDesc {
        bcd_version: 0x0100,
        ..ModelConfig::mouse(0x0911, 0x5288).desc
    })
    .unwrap();
    assert_eq!(dev2.quirks(), Quirks::NONE);
}

#[test]
fn boards_from_devicetree() {
    let b = i2c_hid::ctrl::board_for("goodix,gt7375p").unwrap();
    assert_eq!(b.hid_desc_register, 1);
    assert_eq!(b.post_reset_delay, ms(180));
    assert_eq!(Config::for_board(b).hid_desc_register, 1);
    assert!(i2c_hid::ctrl::board_for("acme,nothing").is_none());
}

#[test]
fn fast_timeouts_shorten_the_wait() {
    let (sim, mut bus, mut dev) =
        world_with(ModelConfig::default(), linux_cfg().with_timeouts(fast()));
    sim.run(dev.identify(&mut bus, &sim)).unwrap();
    model(&mut bus).inject(Fault::NoIrqAfterReset);
    let t0 = sim.now();
    assert_eq!(reset(&sim, &mut bus, &mut dev), ResetAck::TimedOut);
    assert!(sim.now().since(t0) < ms(200));
}
