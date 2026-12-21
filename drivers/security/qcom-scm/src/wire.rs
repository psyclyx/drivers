//! linux: drivers/firmware/qcom_scm-smc.c qcom_scm_call_smccc.
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::{BusAddr, DmaBuffer};
use scm::{INDIRECT_START, MAX_ARGS, Mode, Reply, Request};
use smccc::{Function, Kind, Registers, Width};
/// Seven argument positions, including the one replaced by the pointer.
pub const EXT_ARGS: usize = MAX_ARGS - INDIRECT_START;
/// Firmware scratch allocation, zero-padded even for 32-bit calls.
pub const EXT_BYTES: usize = EXT_ARGS * 8;
/// Resume the interrupted call on this execution context.
pub const QCOM_SCM_INTERRUPTED: i64 = 1;
/// Reject before execution. Retrying the original request is allowed.
pub const QCOM_SCM_V2_EBUSY: i64 = -12;
/// Format a frame. No DMA access. The fourth register doubles as an
/// indirect list pointer. Never truncate an address or scalar.
#[inline]
pub fn frame(r: &Request, width: Width, scratch: BusAddr) -> Result<Registers> {
    let kind = if r.mode == Mode::Fast {
        Kind::Fast
    } else {
        Kind::Standard
    };
    let id = Function::new(kind, width, r.command.owner(), r.command.number())
        .ok_or(Error::Invalid(Invalid::Command))?;
    let a = r.words();
    let fourth = if r.indirect() {
        let end = scratch
            .0
            .checked_add(EXT_BYTES as u64 - 1)
            .filter(|_| scratch.is_aligned(8))
            .ok_or(Error::Invalid(Invalid::Scratch))?;
        if width.word(end) != end {
            return Err(Error::Unsupported(Unsupported::Width));
        }
        scratch.0
    } else {
        a[3]
    };
    if width == Width::Smc32 && a[..r.count()].iter().any(|&v| v > u64::from(u32::MAX)) {
        return Err(Error::Unsupported(Unsupported::Width));
    }
    Ok(id.frame([u64::from(r.arginfo()), a[0], a[1], a[2], fourth, 0, 0]))
}
/// Publish the extended list and return a checked SMCCC frame.
pub fn prepare(d: &mut impl DmaBuffer, r: &Request, width: Width) -> Result<Registers> {
    let regs = frame(r, width, d.bus_addr())?;
    if r.indirect() {
        if d.len() < EXT_BYTES {
            return Err(Error::Invalid(Invalid::Scratch));
        }
        let ext = &r.words()[INDIRECT_START..];
        match width {
            Width::Smc64 => {
                for (i, &v) in ext.iter().enumerate() {
                    d.write_u64_le(i * 8, v);
                }
            }
            Width::Smc32 => {
                for (i, &v) in ext.iter().enumerate() {
                    d.write_u32_le(i * 4, v as u32);
                }
                d.write_bytes(4 * EXT_ARGS, &[0; 4 * EXT_ARGS]);
            }
        }
        d.sync_for_device(0, EXT_BYTES);
    }
    Ok(regs)
}
/// Interpret the signed status in a0. The ABI uses signed 32-bit
/// error codes even on implementations which zero-extend them.
#[inline]
pub const fn status(regs: &Registers, width: Width) -> i64 {
    if matches!(width, Width::Smc32) || regs[0] <= u32::MAX as u64 {
        regs[0] as i32 as i64
    } else {
        regs[0].cast_signed()
    }
}
/// Decode service results once firmware has finished the call.
#[inline]
pub const fn decode(regs: &Registers, width: Width) -> Result<Reply> {
    match status(regs, width) {
        0 => Ok(Reply([
            width.word(regs[1]),
            width.word(regs[2]),
            width.word(regs[3]),
        ])),
        -4 => Err(Error::Unsupported(Unsupported::Function)),
        QCOM_SCM_V2_EBUSY => Err(Error::Device(Fault::Busy)),
        QCOM_SCM_INTERRUPTED => Err(Error::Device(Fault::Interrupted)),
        n => Err(Error::Device(Fault::Firmware(n))),
    }
}
/// linux: __qcom_scm_call_do_quirk. Only a0 and a6 change on reentry.
#[inline]
pub const fn continuation(mut original: Registers, result: &Registers) -> Registers {
    original[0] = QCOM_SCM_INTERRUPTED as u64;
    original[6] = result[6];
    original
}
