//! Generated parameter and DMA ranges through the real APR client.
mod common;
use common::{BLOCK, LAB, OPEN, Pool, S, basic, host, sink};
use proptest::prelude::*;
use q6::{
    Id,
    lsm::{Property, Record},
};
use q6listen::{Block, Command, Completion, Event};
use q6listen_model::Port;
fn round_trip(
    module: u32,
    instance: u16,
    parameter: u16,
    bytes: Vec<u8>,
) -> Result<(), proptest::test_runner::TestCaseError> {
    let s = host();
    let mut scratch = [0; 160];
    let mut c = basic(&s, &mut scratch);
    let id = Id {
        module,
        instance,
        parameter: u32::from(parameter),
    };
    let mut out = Vec::new();
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, |e| {
            if let Event::Parameter(_, p) = e {
                assert_eq!(p.id, id);
                out.extend_from_slice(p.data);
            }
        });
        client.execute(&s, S, OPEN).await.unwrap();
        client
            .execute(
                &s,
                S,
                Command::Set(Record {
                    id,
                    property: Property::Custom(&bytes),
                }),
            )
            .await
            .unwrap();
        assert_eq!(
            client.execute(&s, S, Command::Get(id, 68)).await,
            Ok(Completion::Parameter(bytes.len()))
        );
        client.shutdown(&s, S).await.unwrap();
    });
    prop_assert_eq!(out, bytes);
    Ok(())
}
fn overlap(offset: u32, size: u32) -> Result<(), proptest::test_runner::TestCaseError> {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.capture(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    let first = Block {
        offset: 640,
        ..BLOCK
    };
    let ticket = client.try_read(&s, S, first).unwrap().unwrap();
    let second = Block {
        index: LAB,
        offset: offset * 64,
        bytes: size * 64,
    };
    let read = client.try_read(&s, S, second);
    let valid = size != 0 && offset + size <= 128 && (offset >= 20 || offset + size <= 10);
    prop_assert_eq!(matches!(read, Ok(Some(_))), valid);
    s.run(client.wait_read(&s, ticket)).unwrap();
    s.run(client.shutdown(&s, S)).unwrap();
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { failure_persistence: None, ..ProptestConfig::default() })]
    #[test]
    fn module_round_trip(
        module in any::<u32>(),
        instance in any::<u16>(),
        parameter in any::<u16>(),
        bytes in proptest::collection::vec(any::<u8>(), 0..=67),
    ) {
        round_trip(module, instance, parameter, bytes)?;
    }
    #[test]
    fn live_loan_excludes_each_intersecting_block(offset in 0u32..130, size in 0u32..129) {
        overlap(offset, size)?;
    }
}
