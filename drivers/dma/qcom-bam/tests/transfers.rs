//! Independent FIFO progress, commands, scatter, data and error recovery.
mod common;
use common::*;
use dma::bam::{self, Command, Descriptor, Engine, Flags, Pipe};
use hw::{BusAddr, DmaBuffer, Mmio, Segment};
use qcom_bam::{Config, Error, Fault, Invalid, State, Unsupported, Wait};
use qcom_bam_model::{Fault as Inject, ModelConfig};
use sim::DMA_BASE;

const IN: Pipe = Pipe::Consumer;
const OUT: Pipe = Pipe::Producer;
fn submit<T: Engine>(c: &mut T, s: &World, pipe: Pipe, batch: &[Descriptor]) {
    assert!(c.free(pipe) >= batch.len());
    c.submit(s, pipe, batch).unwrap();
}
fn descriptor(addr: BusAddr, len: u32, flags: Flags) -> Descriptor {
    Descriptor::new(Segment::new(addr, len), flags)
}

#[test]
fn command_readback_and_unlock_above_four_gib() {
    let s = world_with(MODEL, HIGH);
    let mut slots = Slots::<8>::new();
    let mut c = slots.host(
        &s,
        Config {
            dma_bits: 36,
            ..config()
        },
    );
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.mmio().read(LAYOUT.channel(TX).high), 9);
    let result = s.alloc(4, 4);
    let mut commands = s.alloc(48, 16);
    let reg = 0x8abc_1234;
    for (index, command) in [
        Command::write(reg, 0x0034_0056, u32::MAX),
        Command::write(reg, 0xfefe_fefe, 0xff00_ff00),
        Command::read(reg, result.bus_addr()).unwrap(),
    ]
    .into_iter()
    .enumerate()
    {
        commands.write_bytes(index * 16, &command.encode());
    }
    commands.sync_for_device(0, 48);
    let lock = descriptor(commands.bus_addr(), 32, Flags::CMD | Flags::LOCK);
    submit(&mut c, &s, IN, &[lock]);
    let first = c.poll(&s, IN).unwrap().unwrap();
    assert_eq!(first.descriptor, lock);
    assert_eq!(first.bytes, 32);
    assert_eq!(s.with_device(|m, _| m.lock_owner(5)), Some(TX));
    let unlock = descriptor(
        commands.bus_addr().offset(32),
        16,
        Flags::CMD | Flags::UNLOCK | Flags::INT | Flags::NWD,
    );
    submit(&mut c, &s, IN, &[unlock]);
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap();
    assert_eq!(irq.pipes[0].0, 1);
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(irq), Ok(true));
    assert_eq!(c.poll(&s, IN).unwrap().unwrap().descriptor, unlock);
    assert_eq!(s.with_device(|m, _| m.lock_owner(5)), None);
    result.sync_for_cpu(0, 4);
    assert_eq!(result.read_u32_le(0), 0xfe34_fe56);
    assert_eq!(
        s.with_device(|m, _| m.target.registers[&0xbc_1234]),
        0xfe34_fe56
    );
}
#[test]
fn scatter_three_fragments_with_zero_length_unlock() {
    let s = world();
    let mut slots = Slots::<6>::new();
    let mut c = slots.up(&s);
    let mut command = s.alloc(16, 16);
    command.write_bytes(0, &Command::write(0x1c, 1, 1).encode());
    command.sync_for_device(0, 16);
    let mut data = s.alloc(11, 4);
    data.write_bytes(0, b"hello world");
    data.sync_for_device(0, 11);
    let mut batch = [Descriptor::EMPTY; 5];
    batch[0] = descriptor(command.bus_addr(), 16, Flags::CMD | Flags::LOCK);
    let input = [Segment::new(data.bus_addr(), 11)];
    let count = bam::scatter(&input, 4, Flags::EOT | Flags::NWD, &mut batch[1..]).unwrap();
    assert_eq!(count, 3);
    batch[4] = descriptor(command.bus_addr(), 0, Flags::CMD | Flags::UNLOCK);
    submit(&mut c, &s, IN, &batch);
    assert_eq!(c.free(IN), 0);
    assert_eq!(
        c.submit(&s, IN, &batch[..1]),
        Err(Error::Invalid(Invalid::Capacity))
    );
    s.run(c.drain(&s, IN)).unwrap();
    for d in batch {
        assert_eq!(c.poll(&s, IN).unwrap().unwrap().descriptor, d);
    }
    assert_eq!(c.free(IN), 5);
    assert_eq!(c.poll(&s, IN), Ok(None));
    s.with_device(|m, _| {
        let frames = &m.target.received;
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[0].data, b"hell");
        assert_eq!(frames[1].data, b"o wo");
        assert_eq!(frames[2].data, b"rld");
        assert_eq!(frames[2].flags, Flags::EOT | Flags::NWD);
        assert_eq!(m.lock_owner(5), None);
    });
}
#[test]
fn producer_short_eot_and_ring_wrap() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.up(&s);
    let data = s.alloc(24, 8);
    let batch: [Descriptor; 3] =
        core::array::from_fn(|i| descriptor(data.bus_addr().offset((i * 8) as u64), 8, Flags::INT));
    for cycle in 0..9 {
        let bytes = [cycle; 11];
        s.with_device(|m, _| {
            m.target.send(&bytes);
            m.target.send(&[]);
        });
        submit(&mut c, &s, OUT, &batch);
        for (i, &expected) in [8, 3, 0].iter().enumerate() {
            let result = c.poll(&s, OUT).unwrap().unwrap();
            assert_eq!(result.descriptor, batch[i]);
            assert_eq!(result.bytes, expected);
            assert_eq!(result.flags.contains(Flags::EOT), i != 0);
        }
        assert_eq!(c.cursor(OUT).pending(), 0);
        assert_eq!(c.free(OUT), 3);
        data.sync_for_cpu(0, 11);
        let mut read = [0; 11];
        data.read_bytes(0, &mut read);
        assert_eq!(read, bytes);
    }
    assert_eq!(s.with_device(|m, _| m.processed), 27);
}
#[test]
fn backpressure_and_retained_offsets() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.up(&s);
    let tx = s.alloc(32, 8);
    let rx = s.alloc(32, 8);
    s.with_device(|m, _| m.target.blocked = true);
    let send = descriptor(tx.bus_addr(), 32, Flags::EOT);
    let receive = descriptor(rx.bus_addr(), 32, Flags::INT);
    c.submit(&s, IN, &[send]).unwrap();
    c.submit(&s, OUT, &[receive]).unwrap();
    assert_eq!(c.poll(&s, IN), Ok(None));
    assert!(matches!(
        s.run(c.drain(&s, OUT)),
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    assert_eq!(c.fault(), None);
    let saved = c.cursor(IN);
    s.run(c.pause(&s)).unwrap();
    assert_eq!(c.state(), State::Paused);
    s.with_device(|m, _| {
        m.target.send(&[5, 6]);
        m.target.blocked = false;
    });
    s.tick();
    assert_eq!(s.with_device(|m, _| m.processed), 0);
    assert_eq!(c.free(IN), 0);
    s.run(c.resume(&s)).unwrap();
    assert_eq!(c.cursor(IN), saved);
    s.run(c.drain(&s, OUT)).unwrap();
    assert_eq!(c.poll(&s, OUT).unwrap().unwrap().bytes, 2);
    assert_eq!(c.poll(&s, IN).unwrap().unwrap().bytes, 32);
}
#[test]
fn invalid_batch_has_no_partial_publication() {
    let s = world();
    let mut slots = Slots::<8>::new();
    let mut c = slots.up(&s);
    let command = s.alloc(16, 8);
    let lock = descriptor(command.bus_addr(), 16, Flags::CMD | Flags::LOCK);
    let unlock = descriptor(command.bus_addr(), 0, Flags::CMD | Flags::UNLOCK);
    let valid = descriptor(command.bus_addr(), 12, Flags::NONE);
    let bad = descriptor(BusAddr(1 << 32), 2, Flags::INT);
    for (batch, why) in [
        ([valid, Descriptor::EMPTY], Invalid::Descriptor),
        ([valid, bad], Invalid::Address),
        ([lock, lock], Invalid::Lock),
        ([valid, unlock], Invalid::Lock),
    ] {
        assert_eq!(c.submit(&s, IN, &batch), Err(Error::Invalid(why)));
    }
    for id in [TX, RX] {
        let base = s.mmio().read(LAYOUT.channel(id).base);
        let alias = descriptor(BusAddr(u64::from(base) + 32), 3, Flags::INT);
        assert_eq!(
            c.submit(&s, OUT, &[alias]),
            Err(Error::Invalid(Invalid::Address))
        );
    }
    assert_eq!(
        c.submit(&s, OUT, &[lock]),
        Err(Error::Invalid(Invalid::Descriptor))
    );
    assert_eq!(c.cursor(IN).pending(), 0);
    assert_eq!(s.with_device(|m, _| m.processed), 0);
    c.submit(&s, IN, &[lock, valid, unlock]).unwrap();
    assert_eq!(s.with_device(|m, _| m.processed), 3);
}
#[test]
fn no_command_support_keeps_data_available() {
    let s = world_with(
        ModelConfig {
            commands: false,
            ..MODEL
        },
        DMA_BASE,
    );
    let mut slots = Slots::<2>::new();
    let mut c = slots.up(&s);
    let data = s.alloc(16, 8);
    let cmd = descriptor(data.bus_addr(), 16, Flags::CMD);
    assert_eq!(
        c.submit(&s, IN, &[cmd]),
        Err(Error::Unsupported(Unsupported::Command))
    );
    c.submit(&s, IN, &[descriptor(data.bus_addr(), 16, Flags::INT)])
        .unwrap();
    assert!(c.poll(&s, IN).unwrap().is_some());
}
#[test]
fn command_register_fault_latches() {
    let s = world();
    let mut slots = Slots::<2>::new();
    let mut c = slots.up(&s);
    let mut cmd = s.alloc(16, 8);
    cmd.write_u32_le(0, 0x7700_0000);
    cmd.sync_for_device(0, 16);
    c.submit(&s, IN, &[descriptor(cmd.bus_addr(), 16, Flags::CMD)])
        .unwrap();
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap();
    let error = Error::Device(Fault::Pipe(0x0200_0010));
    assert_eq!(c.on_irq(irq), Err(error));
    assert_eq!(c.poll(&s, OUT), Err(error));
    assert_eq!(c.free(OUT), 0);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.fault(), None);
}
#[test]
fn invalid_completion_cannot_release_memory() {
    for fault in [Inject::Address(RX), Inject::Long(RX)] {
        let s = world();
        let mut slots = Slots::<3>::new();
        let mut c = slots.up(&s);
        let out = s.alloc(12, 4);
        s.with_device(|m, _| {
            m.inject(fault);
            m.target.send(&[1; 12]);
        });
        c.submit(&s, OUT, &[descriptor(out.bus_addr(), 12, Flags::INT)])
            .unwrap();
        assert_eq!(c.poll(&s, OUT), Err(Error::Device(Fault::Completion)));
        assert_eq!(c.cursor(OUT).pending(), 1);
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn corrupt_offsets_and_errors() {
    for offset in [1, 8, 56, 64, 0xffff] {
        let s = world();
        let mut slots = Slots::<8>::new();
        let mut c = slots.up(&s);
        s.with_device(|m, _| m.inject(Inject::Cursor(TX, offset)));
        assert_eq!(
            c.poll(&s, IN),
            Err(Error::Device(Fault::Cursor(u32::from(offset))))
        );
        s.run(c.stop(&s)).unwrap();
    }
    let s = world();
    let mut slots = Slots::<8>::new();
    let mut c = slots.up(&s);
    s.with_device(|m, _| m.inject(Inject::Global(6)));
    assert_eq!(c.poll(&s, IN), Err(Error::Device(Fault::Global(6))));
    assert!(!s.irq_asserted());
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s, IN), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn late_fault_cannot_poison_a_restarted_pipe_pair() {
    let s = world();
    let mut slots = Slots::<2>::new();
    let mut c = slots.up(&s);
    s.with_device(|m, _| m.inject(Inject::Pipe(TX, 0x10)));
    assert!(s.irq_asserted());
    let irq = c.irq_handle().take_irq().unwrap();
    assert!(!s.irq_asserted());
    assert!(irq.check(&c.config()).is_err());
    s.run(c.stop(&s)).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.on_irq(irq), Err(Invalid::Stale.into()));
    assert_eq!(c.fault(), None);
    assert_eq!(c.poll(&s, OUT), Ok(None));
    s.run(c.stop(&s)).unwrap();
}
