//! Service metadata, framing and byte order.
use dp::hdcp::Version;
use exynos_hdcp::wire::{Command, MAX_PACKET, Operation};
use proptest::prelude::*;

#[test]
fn scalar_headers_and_levels() {
    for (cmd, id, arg) in [
        (Command::Set(None), 2, 0),
        (Command::Set(Some(Version::V13)), 2, 1),
        (Command::Set(Some(Version::V22)), 2, 5),
        (Command::Get, 3, 0),
        (Command::Connect(true), 7, 1),
        (Command::Connect(false), 7, 0),
        (Command::Demand, 8, 0),
    ] {
        assert_eq!(cmd.header(), [id, 0, 0, 0, arg, 0, 0, 0]);
        assert_eq!(cmd.request_len(), 8);
        assert_eq!(cmd.response_len(), 12);
        let mut reply = [0; 12];
        reply[0] = id;
        reply[3] = 0x80;
        reply[8..].copy_from_slice(&[1, 2, 3, 4]);
        assert_eq!(cmd.reply(&reply), Ok(0x0403_0201));
    }
}
#[test]
fn scalar_or_full_union_required_and_explicit_refusals_preserved() {
    let cmd = Command::Protocol(Operation::VerifyV);
    assert_eq!(cmd.header(), [1, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(cmd.request_len(), 1032);
    assert_eq!(cmd.response_len(), 1036);
    let mut reply = [0; MAX_PACKET + 4];
    reply[0] = 1;
    reply[3] = 0x80;
    reply[12] = 15;
    for n in 0..=reply.len() {
        assert_eq!(cmd.reply(&reply[..n]).is_ok(), n == 1036);
    }
    reply[4..8].copy_from_slice(&(-5i32).to_le_bytes());
    for n in [12, 1036] {
        assert_eq!(
            cmd.reply(&reply[..n]),
            Err(gsa::Fault::Status(0xffff_fffb).into())
        );
    }
}
proptest! {
    #[test]
    fn scalar_requires_success_and_corresponding_command(v in any::<u32>(),status in any::<u32>(),good in any::<bool>()){
        let mut frame=[0;12];
        frame[0]=if good{3}else{8};
        frame[3]=0x80;
        frame[4..8].copy_from_slice(&status.to_le_bytes());
        frame[8..].copy_from_slice(&v.to_le_bytes());
        let r=Command::Get.reply(&frame);
        prop_assert_eq!(r.is_ok(),good&&status==0);
        if r.is_ok(){prop_assert_eq!(r,Ok(v));}
    }
    #[test]
    fn hci_body_never_inferred_from_length_alone(op in 0u8..32,direction in any::<bool>(),command in 0u8..8){
        let mut frame=[0;MAX_PACKET];
        frame[0]=command;
        frame[3]=if direction{0x80}else{0};
        frame[12]=op;
        let cmd=Command::Protocol(Operation::Session);
        prop_assert_eq!(cmd.reply(&frame).is_ok(),command==1&&direction&&op==7);
    }
}
