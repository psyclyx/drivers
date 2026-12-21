//! Buffered microphone read loans, matching and completion safety.
mod common;
use common::{BLOCK, LAB, NEXT, Pool, S, T, host, sink};
use q6::lsm::opcode as op;
use q6listen::{Block, Command, Error, Event, Fault, Invalid, Read, State, Step, Wait};
use q6listen_model::{Audio, Fault as Inject, Model, Port};
#[test]
fn basic_ack_is_not_a_completion_and_offset_is_respected() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut complete = None;
    s.with_device(|m, _| {
        m.link.transfer_ack = true;
        m.link.accepted = true;
        m.audio(
            S,
            Audio {
                bytes: vec![0x73; 34],
                offset: 24,
                time: Some((0x1_0000_0320, 0x8000_0000)),
                status: 0,
            },
        );
    });
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, |e| {
        if let Event::Read(sid, ticket, read) = e {
            assert_eq!(sid, S);
            complete = Some((ticket, read));
        }
    });
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    for _ in 0..2 {
        assert_eq!(client.step(&s), Ok(Step::Progress));
        assert_eq!(client.controller().read(ticket), Ok(Read::Pending));
        assert_eq!(client.release(ticket), Err(Error::Invalid(Invalid::Owned)));
    }
    let read = s.run(client.wait_read(&s, ticket)).unwrap();
    let Read::Data(done) = read else { panic!() };
    assert_eq!(
        (done.timestamp, done.flags),
        (Some(0x1_0000_0320), 0x8000_0000)
    );
    let mut bytes = [0x55; 42];
    assert!(client.controller().copy(ticket, &mut bytes[..32]).is_err());
    assert_eq!(bytes, [0x55; 42]);
    assert_eq!(client.controller().copy(ticket, &mut bytes), Ok(34));
    assert_eq!(&bytes[..34], &[0x73; 34]);
    assert_eq!(&bytes[34..], &[0x55; 8]);
    client.release(ticket).unwrap();
    assert!(client.controller().read(ticket).is_err());
    s.run(client.shutdown(&s, S)).unwrap();
    assert_eq!(complete, Some((ticket, read)));
}
#[test]
fn disjoint_reads_complete_out_of_order_and_slots_cannot_alias() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    s.with_device(|m, _| {
        m.link.inject(op::READ, Inject::Hold);
        for value in [1, 2, 3] {
            m.audio(
                S,
                Audio {
                    bytes: vec![value; 4],
                    ..Audio::default()
                },
            );
        }
    });
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let first = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert!(
        client
            .try_read(
                &s,
                S,
                Block {
                    offset: 64,
                    ..BLOCK
                }
            )
            .is_err()
    );
    let second = client.try_read(&s, S, NEXT).unwrap().unwrap();
    let third = client
        .try_read(
            &s,
            S,
            Block {
                offset: 1280,
                ..BLOCK
            },
        )
        .unwrap()
        .unwrap();
    assert_ne!(first.index(), second.index());
    assert_eq!(
        client.try_read(
            &s,
            S,
            Block {
                offset: 2048,
                ..BLOCK
            }
        ),
        Err(Error::Invalid(Invalid::Space))
    );
    s.run(client.wait_read(&s, third)).unwrap();
    assert!(matches!(
        client.controller().read(second),
        Ok(Read::Data(_))
    ));
    assert_eq!(client.controller().read(first), Ok(Read::Pending));
    assert!(client.validate(S, Command::Unmap(LAB)).is_err());
    assert!(client.try_read(&s, S, NEXT).is_err());
    s.with_device(|m, _| m.link.release(0));
    s.run(client.wait_read(&s, first)).unwrap();
    for (ticket, value) in [(first, 1), (second, 2), (third, 3)] {
        let mut dst = [0; 4];
        client.controller().copy(ticket, &mut dst).unwrap();
        assert_eq!(dst, [value; 4]);
        client.release(ticket).unwrap();
    }
    let again = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert_eq!(again.index(), first.index());
    assert_ne!(again, first);
    assert_eq!(client.release(first), Err(Error::Invalid(Invalid::Ticket)));
    s.run(client.shutdown(&s, S)).unwrap();
}
#[test]
fn alignment_bounds_and_would_block_do_not_borrow() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    for block in [
        Block {
            offset: 32,
            ..BLOCK
        },
        Block { bytes: 32, ..BLOCK },
        Block { bytes: 0, ..BLOCK },
        Block {
            offset: u32::MAX,
            ..BLOCK
        },
        Block { index: 40, ..BLOCK },
        Block {
            bytes: 8193,
            ..BLOCK
        },
    ] {
        assert!(client.try_read(&s, S, block).is_err());
    }
    assert!(client.try_read(&s, T, BLOCK).is_err());
    s.with_device(|m, _| m.link.busy = 1);
    assert_eq!(client.try_read(&s, S, BLOCK), Ok(None));
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert_eq!(ticket.index(), 0);
    assert_eq!(
        client.controller().copy(ticket, &mut [0; 1]),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(client.shutdown(&s, S)).unwrap();
    assert!(c.read(ticket).is_err());
}
#[test]
fn event_rejection_and_command_rejection_do_not_fail_other_reads() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.with_device(|m, _| {
        m.link.inject(op::READ, Inject::Reject(35));
        m.audio(
            S,
            Audio {
                status: 46,
                ..Audio::default()
            },
        );
    });
    for status in [35, 46] {
        let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
        assert_eq!(
            s.run(client.wait_read(&s, ticket)),
            Ok(Read::Rejected(status))
        );
        assert_eq!(
            client.controller().copy(ticket, &mut [0; 64]),
            Err(Error::Device(Fault::Read(status)))
        );
        client.release(ticket).unwrap();
    }
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert!(matches!(
        s.run(client.wait_read(&s, ticket)),
        Ok(Read::Data(_))
    ));
    s.run(client.shutdown(&s, S)).unwrap();
}
#[test]
fn timeout_does_not_recycle_dma_and_eob_retires_the_loan() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.with_device(|m, _| m.link.inject(op::READ, Inject::Hold));
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert!(matches!(
        s.run(client.wait_read(&s, ticket)),
        Err(Error::Timeout {
            waiting_for: Wait::Capture,
            ..
        })
    ));
    assert!(client.release(ticket).is_err());
    assert!(client.try_read(&s, S, BLOCK).is_err());
    s.run(client.execute(&s, S, Command::EndBuffer)).unwrap();
    assert_eq!(client.controller().read(ticket), Ok(Read::Aborted));
    assert!(client.controller().copy(ticket, &mut [0; 640]).is_err());
    client.release(ticket).unwrap();
    assert!(client.try_read(&s, S, BLOCK).is_err());
    s.with_device(|m, _| {
        m.link.release(0);
        m.detect(S, 100, &[2]);
    });
    assert_eq!(client.step(&s), Ok(Step::Progress));
    assert_eq!(client.step(&s), Ok(Step::Event));
    let next = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    assert_ne!(ticket, next);
    s.run(client.shutdown(&s, S)).unwrap();
}
#[test]
fn wrong_identity_or_out_of_bounds_payload_is_a_terminal_error() {
    for offset in [4, 8, 12, 16, 20] {
        let s = host();
        let mut pool = Pool::new(&s);
        let mut c = pool.capture(&s);
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
        s.with_device(|m, _| {
            let mut event = m.link.pop().unwrap();
            event[apr::HEADER + offset..apr::HEADER + offset + 4].fill(0xff);
            m.link.push(&event);
        });
        assert!(matches!(
            client.step(&s),
            Err(Error::Device(Fault::Payload(_)))
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.read(ticket), Ok(Read::Pending));
        assert!(c.local(LAB).is_err());
        s.with_device(|m, _| *m = Model::default());
        c.after_reset(&s);
        assert!(c.local(LAB).is_ok() && c.read(ticket).is_err());
    }
}
#[test]
fn stale_read_tokens_and_mismatched_ports_are_ignored() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    s.with_device(|m, _| {
        let event = m.link.pop().unwrap();
        for offset in [4, 6, 8, 10, 12, 14] {
            let mut wrong = event.clone();
            wrong[offset] ^= 1;
            m.link.push(&wrong);
        }
        m.link.push(&event);
    });
    for _ in 0..6 {
        assert_eq!(client.step(&s), Ok(Step::Progress));
        assert_eq!(client.controller().read(ticket), Ok(Read::Pending));
    }
    assert_eq!(client.step(&s), Ok(Step::Event));
    assert!(matches!(
        client.controller().read(ticket),
        Ok(Read::Data(_))
    ));
    s.run(client.shutdown(&s, S)).unwrap();
}

#[test]
fn stale_port_cannot_consume_a_cached_completion() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
    let done = s.run(client.wait_read(&s, ticket)).unwrap();
    assert!(matches!(done, Read::Data(_)));
    let mut fresh = ipc_model::Boot::new(Port(&s), 0);
    let mut replacement = c.bind(&mut fresh, sink);
    assert_eq!(replacement.release(ticket), Err(Error::Gone));
    assert_eq!(s.run(replacement.wait_read(&s, ticket)), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.read(ticket), Ok(done));
    assert!(c.copy(ticket, &mut [0; 4096]).is_err());
    c.after_reset(&s);
    assert!(c.read(ticket).is_err());
}
