//! IPMI through `halos-ipmi` against QEMU's `ipmi-bmc-sim` behind
//! `isa-ipmi-kcs` (ports `0xca2`/`0xca3`) and `isa-ipmi-bt` (ports
//! `0xe4..=0xe6`), polled.
//!
//! The crate's "wiring it into a kernel" sequence for each interface:
//! attach (the all-ones test), `si_detect` (BT: `reset_flags` and Get BT
//! Interface Capabilities first), Get Device ID, then Get BMC Global Enables
//! as an ordinary command.

use halos::pure::drivers::hw::{PortWindow, hal::block_on};
use halos::pure::drivers::ipmi::regs::{ISA_BT_PORT, ISA_KCS_PORT};
use halos::pure::drivers::ipmi::wire::{DeviceId, Request};
use halos::pure::drivers::ipmi::{Config, Interface};

use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

fn show(name: &str, id: &DeviceId) {
    println!(
        "  {name}: device id {:#04x} rev {} fw {}.{:x} IPMI {}.{} mfg {:#08x} product {:#06x} support {:#04x}",
        id.device_id,
        id.revision(),
        id.firmware_major(),
        id.firmware_revision_2,
        id.ipmi_major(),
        id.ipmi_minor(),
        id.manufacturer_id,
        id.product_id,
        id.additional_device_support.0
    );
}

fn sane(id: &DeviceId) -> bool {
    // `ipmi-bmc-sim` reports IPMI 2.0; any real BMC is 1.0, 1.5 or 2.0.
    matches!(id.ipmi_version, 0x01 | 0x51 | 0x02) && id.device_available()
}

/// Get Device ID over KCS and over BT, Get BMC Global Enables over each, and both
/// answers sane.
pub fn device_id_kcs_and_bt(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let mut buf = [0u8; 32];

    let mut kcs = Interface::kcs(
        PortWindow::new(ctx.ports_for("ipmi-kcs"), ISA_KCS_PORT),
        Config::isa_kcs(),
    )
    .map_err(|e| err("kcs attach", e))?;
    let kid = block_on(kcs.identify(hal), || {}).map_err(|e| err("kcs detect", e))?;
    show("kcs", &kid);
    ensure!(sane(&kid), "kcs: implausible Get Device ID {:?}", kid);
    let ge = block_on(
        kcs.command(hal, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf),
        || {},
    )
    .map_err(|e| err("kcs global enables", e))?;
    println!("  kcs: global enables {ge:02x?}");
    ensure!(ge.len() == 1, "kcs: global enables {:02x?}", ge);

    let mut bt = Interface::bt(
        PortWindow::new(ctx.ports_for("ipmi-bt"), ISA_BT_PORT),
        Config::isa_bt(),
    )
    .map_err(|e| err("bt attach", e))?;
    bt.reset_flags();
    // bt_detect: a failure here keeps Linux's defaults and carries on.
    match block_on(bt.read_bt_capabilities(hal), || {}) {
        Ok(c) => println!(
            "  bt: capabilities outstanding {} in {} out {} req2rsp {} s retries {}",
            c.outstanding_requests, c.input_buffer, c.output_buffer, c.req2rsp_secs, c.retries
        ),
        Err(e) => println!("  bt: Get BT Capabilities failed ({e}), using defaults"),
    }
    let bid = block_on(bt.identify(hal), || {}).map_err(|e| err("bt detect", e))?;
    show("bt", &bid);
    ensure!(sane(&bid), "bt: implausible Get Device ID {:?}", bid);
    let ge = block_on(
        bt.command(hal, &Request::GET_BMC_GLOBAL_ENABLES, &mut buf),
        || {},
    )
    .map_err(|e| err("bt global enables", e))?;
    println!("  bt: global enables {ge:02x?} (seq now {})", bt.sm().seq());
    ensure!(ge.len() == 1, "bt: global enables {:02x?}", ge);
    // Two `ipmi-bmc-sim` instances with default properties.
    ensure!(kid == bid, "kcs and bt BMCs differ: {:?} vs {:?}", kid, bid);
    Ok(())
}
