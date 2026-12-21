//! Call IDs and width constraints.
use super::{Function, Kind, Width};
#[kani::proof]
fn function_round_trip() {
    let kind = if kani::any() {
        Kind::Fast
    } else {
        Kind::Standard
    };
    let width = if kani::any() {
        Width::Smc64
    } else {
        Width::Smc32
    };
    let owner: u8 = kani::any();
    let n: u16 = kani::any();
    if let Some(f) = Function::new(kind, width, owner, n) {
        assert_eq!(f.owner(), owner);
        assert_eq!(f.width(), width);
        assert_eq!(f.kind(), kind);
        assert_eq!(f.number(), n);
        assert_eq!(Function::parse(f.raw()), Some(f));
    } else {
        assert!(owner >= 64);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn narrow_frame() {
    let value: u64 = kani::any();
    let index: u8 = kani::any();
    kani::assume(index > 0 && index <= 7);
    let regs = super::VERSION.frame([value; 7]);
    assert_eq!(regs[0], 0x8000_0000);
    assert_eq!(regs[index as usize], value & 0xffff_ffff);
}

#[kani::proof]
#[kani::unwind(9)]
fn privileged_register() {
    let frame: super::Registers = kani::any();
    if let Some(access) = super::exynos::Access::decode(frame) {
        let encoded = access.frame();
        for (i, word) in frame.iter().enumerate() {
            assert_eq!(encoded[i], *word);
        }
        assert_eq!(frame[0], 0x8200_0504);
        assert!(frame[1] <= 0xffff_fffc && frame[1] % 4 == 0);
        assert!(frame[2] < 3);
    }
}

use super::psci::{Entry, Format, Kind as Power, PowerState};
#[kani::proof]
fn decode_idle() {
    let raw: u32 = kani::any();
    let (format, reserved) = if kani::any() {
        (Format::Original, 0xfcfe_0000)
    } else {
        (Format::Extended, 0xb000_0000)
    };
    let decoded = PowerState::decode(format, raw);
    assert_eq!(decoded.is_none(), raw & reserved != 0);
    if let Some(state) = decoded {
        assert_eq!(state.encode(format), Some(raw));
    }
}
#[kani::proof]
fn encode_idle() {
    let state = PowerState {
        id: kani::any(),
        level: kani::any(),
        kind: if kani::any() {
            Power::Standby
        } else {
            Power::PowerDown
        },
    };
    let (format, valid) = if kani::any() {
        (Format::Original, state.id < 1 << 16 && state.level < 4)
    } else {
        (Format::Extended, state.id < 1 << 28 && state.level == 0)
    };
    let encoded = state.encode(format);
    assert_eq!(encoded.is_some(), valid);
    if let Some(raw) = encoded {
        assert_eq!(PowerState::decode(format, raw), Some(state));
    }
    let address: u64 = kani::any();
    let context: u64 = kani::any();
    let target = Entry::new(address, context);
    assert_eq!(target.is_some(), address % 4 == 0);
    if let Some(e) = target {
        assert_eq!(e.address(), address);
        assert_eq!(e.context(), context);
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn media_frames() {
    use super::exynos::media::Resource;
    let id: u32 = kani::any();
    let enable: bool = kani::any();
    let engine = Resource::Engine(id).frame(enable);
    assert_eq!(engine[0], 0x8200_2010);
    assert_eq!(engine[2], id as u64);
    assert_eq!(engine[3], enable as u64);
    assert_eq!(engine[1] | engine[4] | engine[5] | engine[6] | engine[7], 0);
    let fw = Resource::MfcFirmware(id).frame(enable);
    assert_eq!(fw[0], if enable { 0x8200_2112 } else { 0x8200_2113 });
    assert_eq!(fw[1], id as u64);
    assert_eq!(fw[2] | fw[3] | fw[4] | fw[5] | fw[6] | fw[7], 0);
}

#[kani::proof]
#[kani::unwind(9)]
fn media_uncertain_requires_release_success() {
    use super::exynos::media::{Error, Protection, Resource, State};
    struct Reply(Result<u64, hw::Kind>);
    impl super::Monitor for Reply {
        type Error = hw::Kind;
        fn invoke(&mut self, _: super::Registers) -> Result<super::Registers, hw::Kind> {
            self.0.map(|status| [status, 0, 0, 0, 0, 0, 0, 0])
        }
    }
    let mut lease = Protection::new(Resource::Engine(0));
    assert!(lease.set(&mut Reply(Err(hw::Kind::Device)), true).is_err());
    assert_eq!(lease.set(&mut Reply(Ok(0)), true), Err(Error::Uncertain));
    let reply: u64 = kani::any();
    let released = lease.set(&mut Reply(Ok(reply)), false);
    if reply as u32 == 0 {
        assert!(released.is_ok());
        assert_eq!(lease.state(), State::Free);
    } else {
        assert!(released.is_err());
        assert_eq!(lease.state(), State::Uncertain);
    }
}
