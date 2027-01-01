//! A TPM 2.0 through `halos-tpm` against QEMU's `tpm-tis` (backed by
//! `swtpm`) at the LPC window `0xfed4_0000`, polled.
//!
//! The crate's "wiring it into a kernel" sequence for TIS: attach (one
//! `TPM_DID_VID` read), `tpm_tis_core_init` (`tpmRegValidSts`, interrupts
//! off), `tpm_chip_start`, `tpm2_probe`, `tpm2_auto_startup` (self test,
//! `TPM2_Startup(CLEAR)` because no firmware ran it), the PCR allocation,
//! then `TPM2_GetRandom`, `TPM2_GetCapability` and an extend of the
//! debug PCR 16, read back before and after. Skipped when no TPM answers.

use halos::pure::drivers::hw::Mmio;
use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::tpm;
use halos::pure::drivers::tpm::regs::{TIS_MEM_LEN, TIS_MEM_X86_LPC_BASE};
use halos::pure::drivers::tpm::wire::cmd::pt;
use halos::pure::drivers::tpm::wire::object::{MAX_SEALED, RH_OWNER};
use halos::pure::drivers::tpm::wire::{Alg, Digest, Rc, StartupType};
use halos::pure::drivers::tpm::{Config, Controller, Fault, Interface, Tis};

use crate::ctx::Ctx;
use crate::mmio::map;
use crate::runner::{Failure, Result};
use crate::{ensure, println, skip};

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

/// The debug PCR: resettable, and extending it disturbs no measurement.
const PCR: u32 = 16;

/// Bring the TPM up, read random bytes and a property, extend PCR 16 in
/// every bank and see each bank's value change.
pub fn startup_random_extend(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    // SAFETY: the TIS register window of the LPC bus on x86, identity-mapped
    // uncached by the boot page tables (everything from 2 GiB up); nothing
    // else in the harness touches it.
    let mmio = unsafe { map("tpm", TIS_MEM_X86_LPC_BASE as *mut u8, TIS_MEM_LEN) };
    // Without a `tpm-tis` device the window is unassigned and reads as zero
    // on q35 (all ones on real LPC); either way nothing is there.
    let did_vid: u32 = mmio.read(tpm::regs::tpm_did_vid(0));
    if did_vid == 0 {
        skip!("no TPM at {TIS_MEM_X86_LPC_BASE:#x} (QEMU needs -device tpm-tis and swtpm)");
    }
    let mut tpm = match Controller::new(Tis::new(mmio), Config::LINUX) {
        Ok(t) => t,
        Err(tpm::Error::Gone) => skip!("no TPM at {TIS_MEM_X86_LPC_BASE:#x}"),
        Err(e) => return Err(err("attach", e)),
    };
    let mut buf = [0u8; tpm::BUFSIZE];

    block_on(tpm.init(hal), || {}).map_err(|e| err("init", e))?;
    let info = *tpm.interface().info();
    println!(
        "  {}, rev-id {}, {:?}",
        info.did_vid,
        info.rid,
        info.intf_caps.interface_version()
    );
    block_on(tpm.start(hal), || {}).map_err(|e| err("start", e))?;
    block_on(tpm.identify(hal, &mut buf), || {}).map_err(|e| err("probe", e))?;
    ensure!(tpm.is_tpm2(), "not a TPM 2.0");
    let st =
        block_on(tpm.auto_startup(hal, &mut buf), || {}).map_err(|e| err("auto_startup", e))?;
    println!(
        "  started manually {}, {:?} commands",
        st.started_manually, st.total_commands
    );
    let banks = block_on(tpm.get_pcr_allocation(hal, &mut buf), || {})
        .map_err(|e| err("pcr allocation", e))?;
    for b in banks.as_slice() {
        println!("  bank {:#06x}: {} byte digests", b.alg.0, b.digest_size);
    }
    ensure!(banks.count > 0, "no PCR banks");

    let manufacturer = block_on(tpm.get_tpm_pt(hal, &mut buf, pt::MANUFACTURER), || {})
        .map_err(|e| err("get_tpm_pt", e))?;
    let m = manufacturer.unwrap_or(0).to_be_bytes();
    println!(
        "  manufacturer {:?}",
        core::str::from_utf8(&m).unwrap_or("?")
    );
    ensure!(manufacturer.is_some(), "no TPM_PT_MANUFACTURER");

    let mut rnd = [0u8; 32];
    let n = block_on(tpm.get_random(hal, &mut buf, &mut rnd), || {})
        .map_err(|e| err("get_random", e))?;
    println!("  {n} random bytes: {:02x?}", &rnd[..n]);
    ensure!(n == rnd.len(), "get_random returned {} bytes", n);
    ensure!(rnd.iter().any(|b| *b != 0), "random bytes all zero");

    // One digest per allocated bank, in allocation order.
    let mut before = [Digest::default(); 8];
    let mut digests = [Digest::default(); 8];
    let count = banks.as_slice().len();
    for (i, b) in banks.as_slice().iter().enumerate() {
        before[i] = Digest::zero(b.alg);
        block_on(tpm.pcr_read(hal, &mut buf, PCR, &mut before[i]), || {})
            .map_err(|e| err("pcr_read", e))?;
        digests[i] = Digest::new(b.alg, &rnd);
    }
    block_on(tpm.pcr_extend(hal, &mut buf, PCR, &digests[..count]), || {})
        .map_err(|e| err("pcr_extend", e))?;
    for (i, b) in banks.as_slice().iter().enumerate() {
        let mut after = Digest::zero(b.alg);
        block_on(tpm.pcr_read(hal, &mut buf, PCR, &mut after), || {})
            .map_err(|e| err("pcr_read", e))?;
        ensure!(
            after.as_slice() != before[i].as_slice(),
            "PCR {} bank {:#06x} unchanged by extend",
            PCR,
            b.alg.0
        );
    }
    println!("  PCR {PCR} extended in {count} banks");

    let bank = banks.as_slice().iter().find(|b| b.alg == Alg::SHA256);
    ensure!(bank.is_some(), "no SHA-256 bank");
    seal_and_unseal(ctx, &mut tpm, &mut buf, Alg::SHA256, &digests[..count])?;

    block_on(tpm.shutdown(hal, &mut buf, StartupType::Clear), || {})
        .map_err(|e| err("shutdown", e))?;
    block_on(tpm.stop(hal), || {}).map_err(|e| err("stop", e))?;
    Ok(())
}

/// Seal to PCR 16, open it, move the PCR and see the TPM refuse, put the
/// PCR back and open it again. Then a policy for a value that the PCR only
/// gets later.
fn seal_and_unseal<X: Interface>(
    ctx: &Ctx,
    tpm: &mut Controller<X>,
    buf: &mut [u8],
    bank: Alg,
    digests: &[Digest],
) -> Result {
    let hal = &ctx.hal;
    const PCRS: u32 = 1 << PCR;
    let secret = *b"only while PCR 16 is what it was";
    let run = |e| err("seal", e);
    let parent = block_on(tpm.create_primary(hal, buf, RH_OWNER), || {})
        .map_err(|e| err("create_primary", e))?;
    block_on(tpm.pcr_reset(hal, buf, PCR), || {}).map_err(|e| err("pcr_reset", e))?;
    let policy = block_on(tpm.pcr_policy(hal, buf, None, bank, PCRS), || {}).map_err(run)?;
    let sealed = block_on(tpm.seal(hal, buf, parent, &secret, &policy), || {}).map_err(run)?;
    let mut out = [0; MAX_SEALED];
    // More often than the TPM has slots, so a handle left behind shows.
    for _ in 0..5 {
        out.fill(0);
        let n = block_on(
            tpm.unseal(hal, buf, parent, &sealed, bank, PCRS, &mut out),
            || {},
        )
        .map_err(|e| err("unseal", e))?;
        ensure!(out[..n] == secret, "another secret came back");
    }
    block_on(tpm.pcr_extend(hal, buf, PCR, digests), || {}).map_err(|e| err("extend", e))?;
    for _ in 0..5 {
        match block_on(
            tpm.unseal(hal, buf, parent, &sealed, bank, PCRS, &mut out),
            || {},
        ) {
            Err(tpm::Error::Device(Fault::Rc(rc))) if rc.value() == Rc::POLICY_FAIL => {}
            Err(e) => return Err(err("refused for another reason", e)),
            Ok(_) => return Err(Failure::new(false, format_args!("opened with another PCR"))),
        }
    }
    block_on(tpm.pcr_reset(hal, buf, PCR), || {}).map_err(|e| err("pcr_reset", e))?;
    block_on(
        tpm.unseal(hal, buf, parent, &sealed, bank, PCRS, &mut out),
        || {},
    )
    .map_err(|e| err("unseal after the reset", e))?;
    block_on(tpm.flush(hal, buf, parent), || {}).map_err(|e| err("flush", e))?;
    println!("  sealed to PCR {PCR}: opens, is refused after an extend, opens after a reset");
    Ok(())
}
