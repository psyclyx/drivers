//! Bounded checks of SEE protocol invariants.
use crate::{
    Binary32, Command, Effect, Error, Fault, Rate, Request, Suid, event,
    request::{Batching, Custom, Lookup},
    wire::{self, Reply},
};

#[kani::proof]
fn finite_positive_rates() {
    let raw: u32 = kani::any();
    assert_eq!(
        Rate::new(Binary32::from_bits(raw)).is_some(),
        (1..0x7f80_0000).contains(&raw)
    );
}
#[kani::proof]
fn qrtr_service() {
    let instance: u32 = kani::any();
    let service = wire::service(instance);
    assert_eq!(service.is_some(), instance < 1 << 24);
    if let Some(s) = service {
        assert_eq!(s.id, 400);
        assert_eq!(s.qmi_parts(), (1, instance));
    }
}
#[kani::proof]
fn counted_length() {
    let data: [u8; 9] = kani::any();
    let limit: usize = kani::any();
    let result = wire::counted(&data, limit);
    assert_eq!(result.is_ok(), data[0] == 7 && data[1] == 0 && limit >= 7);
    if let Ok(bytes) = result {
        assert_eq!(bytes.len(), 7);
    }
}
#[kani::proof]
fn reserved_messages() {
    let id: u32 = kani::any();
    let op = Command::Custom(Custom {
        id,
        payload: &[],
        effect: Effect::Query,
    });
    let req = Request::new(Suid { low: 0, high: 1 }, op);
    let ok = req.validate().is_ok();
    assert_eq!(ok, matches!(id,1|3..=9|11..=127|512..=767));
}
#[kani::proof]
fn directory_effect() {
    let updates: bool = kani::any();
    let cmd = Command::Lookup(Lookup {
        data_type: "",
        updates,
        default_only: kani::any(),
    });
    assert_eq!(cmd.effect() == Effect::Subscribe, updates);
    assert_eq!(cmd.effect() == Effect::Query, !updates);
}
#[kani::proof]
fn minimum_retention() {
    let period: u32 = kani::any();
    let flush: u32 = kani::any();
    let mut req = Request::new(Suid { low: 3, high: 4 }, Command::OnChange);
    req.policy.batching = Some(Batching {
        period,
        flush: Some(flush),
        flush_only: kani::any(),
        maximum: kani::any(),
    });
    assert_eq!(req.validate().is_ok(), flush >= period);
}
#[kani::proof]
fn service_precedence() {
    let status = qmi::Status {
        result: kani::any(),
        error: kani::any(),
    };
    let result: u32 = kani::any();
    let reply = Reply {
        transaction: None,
        status,
        client: None,
        result: Some(result),
    };
    let r = reply.check();
    assert_eq!(r.is_ok(), status.result == 0 && result == 0);
    if status.result != 0 {
        assert_eq!(r, Err(Error::Device(Fault::Service(status.error))));
    } else if result != 0 {
        assert_eq!(r, Err(Error::Device(Fault::Rejected(result))));
    }
}
#[kani::proof]
fn clock_overflow() {
    let stamp: u64 = kani::any();
    assert_eq!(
        event::nanoseconds(stamp, 1),
        stamp.checked_mul(1_000_000_000)
    );
    assert_eq!(event::nanoseconds(stamp, 0), None);
}
