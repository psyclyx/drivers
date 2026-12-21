//! Processing packet bounds and whole-operation validation.
mod common;
use common::{FINISH, processing::*};
use google_lwis::{
    Buffer, Check, Direction, Entry, Error, Fault, Invalid, Register, Span, Width,
    zuma::{
        Pointer,
        processing::{Binding, Completion, Patch, Processor, Role, Slot, State},
    },
};
use google_lwis_model::processing::{Operand, abort, launch, pointer};
use hw::{BusAddr, NopHal, dma::HostDma, time::us};
use proptest::prelude::*;

#[test]
fn no_missing_recursive_or_aliased_bindings() {
    let s = world(GSE);
    let mut store = Storage::new();
    assert!(matches!(
        store.attach(&s, s.mmio(), direct()),
        Err(Error::Invalid(Invalid::Packet))
    ));
    let [input, output, cmd] = command();
    assert!(matches!(
        store.attach(&s, s.mmio(), [cmd, cmd]),
        Err(Error::Invalid(Invalid::Packet))
    ));
    let mut other = output;
    other.binding = input.binding;
    assert!(matches!(
        store.attach(&s, s.mmio(), [input, other, cmd]),
        Err(Error::Invalid(Invalid::Ownership))
    ));
    other.binding = cmd.binding;
    assert!(matches!(
        store.attach(&s, s.mmio(), [input, other, cmd]),
        Err(Error::Invalid(Invalid::Ownership))
    ));
    other.binding = Binding::Indirect(Patch {
        low: 12,
        high: Some(64),
        shift: 0,
    });
    assert!(matches!(
        store.attach(&s, s.mmio(), [input, other, cmd]),
        Err(Error::Invalid(Invalid::Packet))
    ));
    let mut probe = Storage::new();
    let io = probe.io(s.mmio(), GSE).unwrap();
    let pdma = slot(&s, cmd);
    assert!(matches!(
        Processor::new(io, PHASE, [pdma]),
        Err(Error::Invalid(Invalid::Pipeline))
    ));

    let data = || {
        Buffer::new(
            HostDma::new([0; 32], BusAddr(0x1_0000_0000)),
            Direction::Bidirectional,
        )
        .unwrap()
    };
    assert!(matches!(
        Slot::new(Role::Command, input.binding, data(), 0, 8),
        Err(Error::Invalid(Invalid::Packet))
    ));
    let left = Slot::new(Role::Input, input.binding, data(), 0, 16).unwrap();
    let right = Slot::new(Role::Output, Binding::Direct(pointer(9)), data(), 8, 16).unwrap();
    let packet = Slot::new(Role::Command, cmd.binding, data(), 16, 16).unwrap();
    let host = Processor::new(store.io(s.mmio(), GSE).unwrap(), GSE, [left, right, packet]);
    assert!(matches!(host, Err(Error::Invalid(Invalid::Ownership))));
}

#[test]
fn packet_address_and_role_validation() {
    let data = |d| Buffer::new(HostDma::new([0; 64], BusAddr(0x1_0000_0000)), d).unwrap();
    let h = NopHal::new();
    let direct = Binding::Direct(pointer(0));
    for (role, direction) in [
        (Role::Input, Direction::FromDevice),
        (Role::Output, Direction::ToDevice),
        (Role::Command, Direction::FromDevice),
    ] {
        assert!(matches!(
            Slot::new(role, direct, data(direction), 0, 12),
            Err(Error::Invalid(Invalid::Ownership))
        ));
    }
    let mut packet = data(Direction::ToDevice);
    packet.publish(&h, 0, 12).unwrap();
    assert!(matches!(
        Slot::new(Role::Command, direct, packet, 0, 12),
        Err(Error::Invalid(Invalid::Ownership))
    ));
    let mut p = pointer(1);
    p.high = None;
    let make = |p| {
        Slot::new(
            Role::Input,
            Binding::Direct(p),
            data(Direction::ToDevice),
            0,
            64,
        )
    };
    assert!(matches!(make(p), Err(Error::Invalid(Invalid::Span))));
    assert!(make(Pointer { shift: 4, ..p }).is_ok());
    for (lo, hi) in [(0, None), (2, Some(8)), (0, Some(0)), (usize::MAX, None)] {
        let patch = Patch {
            low: lo,
            high: hi,
            shift: 0,
        };
        let mut bytes = [0x55; 16];
        let span = Span::new(BusAddr(0x1_0000_0000), 64, 0, 64).unwrap();
        assert!(patch.write(&mut bytes, span).is_err());
        assert_eq!(bytes, [0x55; 16]);
    }
}

#[test]
fn failed_preflight_does_not_publish_or_touch_registers() {
    let s = world(BAYER);
    let mut st = Storage::new();
    let mut c = bring_up(&s, &mut st);
    let before = s.records().len();
    let mut packet = [0; 64];
    let mask = FRONT.core.bayer(2).unwrap()[0].registers.unwrap().mask;
    for entry in [
        Entry::Write(pointer(3).low, 1),
        Entry::Modify(Check::new(pointer(3).high.unwrap(), 1, 1)),
        Entry::Write(Register::new(0, 0x40, Width::W8), 3),
        Entry::Write(Register::dword(0, mask), 0),
        Entry::Write(Register::dword(0, 0x43), 3),
        Entry::Ignore,
        Entry::Read(Register::dword(0, 0)),
        Entry::Wait(us(1)),
    ] {
        let mut program = program();
        program[6] = entry;
        assert!(c.submit(&s, &mut program, &mut packet).is_err());
    }
    assert_eq!(
        c.submit(&s, &mut program()[..5], &mut packet),
        Err(Invalid::Storage.into())
    );
    assert_eq!(
        c.submit(&s, &mut program(), &mut packet[..63]),
        Err(Invalid::Packet.into())
    );
    assert_eq!(s.records().len(), before);
    assert_eq!(c.state(), State::Ready);
    assert!(!c.pending());
    c.submit(&s, &mut program(), &mut packet).unwrap();
    assert!(matches!(
        s.run(c.finish(&s, FINISH)),
        Ok(Completion::Frame(_))
    ));
    c.stop(&s).unwrap();
}

#[test]
fn assertion_after_activation_keeps_every_slot_through_abort() {
    let s = world(PHASE);
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage);
    let mut entries = [Entry::Ignore; 8];
    entries[6] = Entry::Assert(Check::new(Register::dword(0, 0x84), 1, 1));
    entries[7] = launch();
    assert_eq!(
        c.submit(&s, &mut entries, &mut [0; 64]),
        Err(Fault::Assertion { entry: 6, value: 0 }.into())
    );
    assert!(c.pending());
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        c.abort(&s, &[Entry::Write(pointer(3).low, 0)]),
        Err(Invalid::Trigger.into())
    );
    c.abort(&s, &[abort()]).unwrap();
    assert_eq!(s.run(c.finish(&s, FINISH)), Ok(Completion::Aborted));
    assert!(!c.pending());
}

#[test]
fn packet_exchange_rechecks_all_indirect_words() {
    let s = world(BAYER);
    let mut storage = Storage::new();
    let mut c = bring_up(&s, &mut storage);
    let mut cmd = slot(&s, Operand::direct(3, Role::Command, 16));
    assert_eq!(c.exchange(2, &mut cmd), Err(Invalid::Packet.into()));
    assert_eq!(c.packet_bytes(), 64);
    assert_eq!(c.input(&s, 0, 31, &[0; 2]), Err(Invalid::Span.into()));
    assert_eq!(c.input(&s, 2, 0, &[0]), Err(Invalid::Ownership.into()));
    let mut changed = slot(&s, Operand::direct(4, Role::Output, 32));
    assert_eq!(c.exchange(1, &mut changed), Err(Invalid::Ownership.into()));
    c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
    let Completion::Frame(done) = s.run(c.finish(&s, FINISH)).unwrap() else {
        panic!()
    };
    assert_eq!(
        c.read(&s, done, 0, 0, &mut [0; 1]),
        Err(Invalid::Ownership.into())
    );
    assert_eq!(
        c.read(&s, done, 1, usize::MAX, &mut [0; 1]),
        Err(Invalid::Span.into())
    );
    c.stop(&s).unwrap();
}

proptest! {
    #[test]
    fn shifted_address_words_are_little_endian(
        units in 0u64..(1u64<<44), shift in 0u8..=20, split in any::<bool>(), bytes in 1usize..=256)
    {
        let address=units<<shift;
        let span=Span::new(BusAddr(address),bytes,0,bytes).unwrap();
        let patch=Patch{low:8,high:split.then_some(0),shift};
        let mut packet=[0x34;16];
        let fit=split||u32::try_from((address+(bytes as u64-1))>>shift).is_ok();
        prop_assert_eq!(patch.write(&mut packet,span).is_ok(),fit);
        if fit {
            let word=|i|u32::from_le_bytes(packet[i..i+4].try_into().unwrap());
            prop_assert_eq!(word(8),units as u32);
            prop_assert_eq!(word(0),if split{(units>>32) as u32}else{0x3434_3434});
            prop_assert_eq!((word(4),word(12)),(0x3434_3434,0x3434_3434));
        }else{prop_assert_eq!(packet,[0x34;16]);}
    }
    #[test]
    fn overlapping_extents_and_cpu_displacements(a in 0u64..=2048,b in 0u64..=2048,n in 1usize..=4096,m in 1usize..=4096,off in 0usize..=4096) {
        let x=Span::new(BusAddr(a),n+21,21,n).unwrap();
        let y=Span::new(BusAddr(b),m+37,37,m).unwrap();
        let overlaps=a+21 < b+37+m as u64 && b+37 < a+21+n as u64;
        prop_assert_eq!(x.overlaps(y),overlaps);
        prop_assert_eq!(y.overlaps(x),overlaps);
        prop_assert_eq!(x.position(off,m).ok(),(off+m<=n).then_some(21+off));
    }
}

#[test]
fn unavailable_command_input_and_output_memory_require_abort() {
    for index in 0..3 {
        let s = world(PHASE);
        let mut storage = Storage::new();
        let mut c = bring_up(&s, &mut storage);
        let extra = s.alloc(32, 32);
        s.with_device(|m, _| m.map(&extra));
        let bad = c.slot(index).unwrap().span().address();
        s.with_bus(|bus| {
            bus.set_dma_route(move |segment, _| (segment.addr != bad).then_some(segment));
        });
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        assert!(!s.with_device(|m, _| m.unmap(&extra)));
        assert!(s.run(c.finish(&s, FINISH)).is_err());
        assert!(c.pending());
        assert_eq!(
            s.with_device(|m, _| m.error()),
            Some(google_lwis_model::processing::Error::Address)
        );
        c.abort(&s, &[abort()]).unwrap();
        assert_eq!(s.run(c.finish(&s, FINISH)), Ok(Completion::Aborted));
        s.with_bus(sim::Bus::clear_dma_route);
        c.submit(&s, &mut program(), &mut [0; 64]).unwrap();
        assert!(matches!(
            s.run(c.finish(&s, FINISH)),
            Ok(Completion::Frame(_))
        ));
        c.stop(&s).unwrap();
        assert!(s.with_device(|m, _| m.unmap(&extra)));
        for dma in c.into_buffers() {
            assert!(s.with_device(|m, _| m.unmap(&dma)));
            assert!(!s.with_device(|m, _| m.unmap(&dma)));
        }
    }
}
