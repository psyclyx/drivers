//! Protection level and service framing obligations.
use crate::{
    Policy,
    modern::valid_stream,
    wire::{self, Command, Operation},
};
use dp::hdcp::Version;

#[kani::proof]
fn trusted_demand_is_a_floor() {
    let policy = match kani::any::<u8>() {
        0 => Policy::Prefer22,
        1 => Policy::Require22,
        _ => Policy::LegacyOnly,
    };
    let level: u32 = kani::any();
    let result = policy.effective(level);
    if let Ok(p) = result {
        assert!(level <= 5);
        if level >= 2 {
            assert!(!p.permits(Version::V13));
        }
        if p.permits(Version::V13) {
            assert!(policy.permits(Version::V13));
        }
        if p.permits(Version::V22) {
            assert!(policy.permits(Version::V22));
        }
    }
}
#[kani::proof]
fn only_complete_replies_reach_the_exchange() {
    let n: usize = kani::any();
    let k = wire::prefix_len(n);
    assert!(k <= n && k <= 16);
    assert_eq!(k == 12, n == 12);
    assert_eq!(k == 16, n == 1036);
    assert_eq!(k == 0, n != 12 && n != 1036);
}
#[kani::proof]
fn reply_discriminator() {
    let command = Command::Protocol(Operation::Certificate);
    let mut buf = [0; wire::MAX_PACKET];
    let id: u32 = kani::any();
    let code: u32 = kani::any();
    let status: u32 = kani::any();
    wire::put(&mut buf, 0, id);
    wire::put(&mut buf, 4, status);
    wire::put(&mut buf, 12, code);
    assert_eq!(
        command.reply(&buf).is_ok(),
        id == 0x8000_0001 && code == 1 && status == 0
    );
    assert!(command.reply(&buf[..12]).is_err());
}
#[kani::proof]
fn scalar_response() {
    let mut buf = [0; 12];
    let code: u32 = kani::any();
    let status: u32 = kani::any();
    let level: u32 = kani::any();
    wire::put(&mut buf, 0, code);
    wire::put(&mut buf, 4, status);
    wire::put(&mut buf, 8, level);
    let reply = Command::Get.reply(&buf);
    assert_eq!(reply.is_ok(), code == 0x8000_0003 && status == 0);
    if let Ok(value) = reply {
        assert_eq!(value, level);
    }
}
#[kani::proof]
fn one_sst_stream() {
    let mut b = [0; 76];
    let v: u32 = kani::any();
    wire::put(&mut b, 72, v);
    assert_eq!(valid_stream(&b), v == 0x100 || v == 0x0100_0100);
    assert!(!valid_stream(&b[..75]));
}
