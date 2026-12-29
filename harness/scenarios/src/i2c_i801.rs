//! SMBus through `halos-i2c-i801` against q35's built-in ICH9 SMBus
//! controller (00:1f.3, `hw/i2c/smbus_ich9.c` over `pm_smbus.c`) and the
//! eight SPD EEPROMs QEMU puts at `0x50..=0x57` (`smbus_eeprom_init`),
//! polled.
//!
//! The crate's "wiring it into a kernel" sequence: configuration from the
//! id table, the I/O BAR firmware assigned (`SMBBAR`), I/O decoding on,
//! attach, `init_pci`; then a Quick-command scan of the bus, the SPD
//! header bytes, and a write/read-back round trip through every
//! transaction type QEMU implements (byte data, word data, I2C block
//! write with `I2C_EN`, I2C block read, SMBus block write and read
//! through the 32-byte buffer), and `restore`.

use core::fmt;
use halos::pure::drivers::i2c_i801;

use halos::pure::drivers::hw::{PciConfig, PortWindow, hal::block_on};
use halos::pure::drivers::hw::{PciId, PciKey};
use halos::pure::drivers::i2c::{Addr, Client, ReadWrite};
use halos::pure::drivers::i2c_i801::{Config, Controller, SmbusBar};

use crate::bus::FunctionConfig;
use crate::ctx::{Ctx, VENDOR_INTEL};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// ICH9 SMBus (`PCI_DEVICE_ID_INTEL_ICH9_6`).
const DEVICE_ICH9_SMBUS: u16 = 0x2930;
/// `PCI_COMMAND` and its I/O space enable.
const PCI_COMMAND: u16 = 0x04;
const PCI_COMMAND_IO: u16 = 0x1;
/// An offset in the SPD EEPROM well past the bytes QEMU might ever fill.
const SCRATCH: u8 = 0xa0;

fn err(what: &str, e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

/// Scan, read SPD, write and read back through every transaction type.
pub fn spd_eeprom(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_INTEL, DEVICE_ICH9_SMBUS))
        .copied()
    else {
        skip!("no ICH9 SMBus on the bus");
    };
    let fcfg = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(cfg) = Config::for_pci(PciKey::read_from(&fcfg)) else {
        fail!("i2c-i801 would not bind {}", func.bdf);
    };
    let port = match SmbusBar::read_from(&fcfg) {
        Ok(SmbusBar::Io(p)) => p,
        Ok(SmbusBar::Mem(a)) => fail!("unexpected memory SMBus BAR at {a:#x}"),
        Err(e) => return Err(err("SMBBAR", e)),
    };
    // pci_enable_device: the enumerator leaves I/O decoding off.
    let cmd = fcfg.read16(PCI_COMMAND);
    fcfg.write16(PCI_COMMAND, cmd | PCI_COMMAND_IO);
    println!(
        "  {} {} features {:?}, SMBus I/O at {port:#x}",
        func.bdf, cfg.pci_id, cfg.features
    );

    let hal = &ctx.hal;
    // Polled: no interrupt line is routed in this harness.
    let mut smbus = Controller::new(
        PortWindow::new(ctx.ports_for("i2c-i801"), port),
        fcfg,
        cfg.with_irq(false),
    )
    .map_err(|e| err("attach", e))?;
    let saved = smbus.init_pci(hal).map_err(|e| err("init_pci", e))?;
    println!(
        "  hstcfg {:#04x} -> {:#04x}, features in force {:?}",
        saved.hstcfg,
        smbus.pci().read8(i2c_i801::regs::pci::SMBHSTCFG),
        smbus.features()
    );

    // i2cdetect-style scan with Quick Write.
    let mut found = [0u8; 16];
    let mut n = 0;
    for a in 0x08..0x78u8 {
        let c = Client::new(Addr::new(a));
        if block_on(c.quick(&mut smbus, hal, ReadWrite::Write), || {}).is_ok() && n < found.len() {
            found[n] = a;
            n += 1;
        }
    }
    println!("  quick scan: {:02x?}", &found[..n]);
    ensure!(
        found[..n] == [0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57],
        "expected the eight SPD EEPROMs, found {:02x?}",
        &found[..n]
    );

    let spd = Client::new(Addr::new(0x50));
    let mut head = [0u8; 16];
    let got = block_on(
        spd.read_i2c_block_data(&mut smbus, hal, 0, &mut head),
        || {},
    )
    .map_err(|e| err("SPD header", e))?;
    println!("  SPD 0x50 bytes 0..16: {:02x?}", &head[..got]);

    // Byte data.
    block_on(spd.write_byte_data(&mut smbus, hal, SCRATCH, 0x5a), || {})
        .map_err(|e| err("write byte", e))?;
    let b = block_on(spd.read_byte_data(&mut smbus, hal, SCRATCH), || {})
        .map_err(|e| err("read byte", e))?;
    ensure!(b == 0x5a, "byte data read back {b:#x}");
    // Word data.
    block_on(
        spd.write_word_data(&mut smbus, hal, SCRATCH + 2, 0xbeef),
        || {},
    )
    .map_err(|e| err("write word", e))?;
    let w = block_on(spd.read_word_data(&mut smbus, hal, SCRATCH + 2), || {})
        .map_err(|e| err("read word", e))?;
    ensure!(w == 0xbeef, "word data read back {w:#x}");
    // I2C block write (I2C_EN around it) and read (byte by byte, LAST_BYTE).
    let pattern: [u8; 16] = core::array::from_fn(|i| 0x30 + i as u8);
    block_on(
        spd.write_i2c_block_data(&mut smbus, hal, SCRATCH + 8, &pattern),
        || {},
    )
    .map_err(|e| err("I2C block write", e))?;
    let mut back = [0u8; 16];
    block_on(
        spd.read_i2c_block_data(&mut smbus, hal, SCRATCH + 8, &mut back),
        || {},
    )
    .map_err(|e| err("I2C block read", e))?;
    ensure!(back == pattern, "I2C block read back {:02x?}", back);
    // SMBus block write and read through the 32-byte buffer: the EEPROM
    // stores [count, bytes] and a block read at the same offset returns them.
    let blk: [u8; 32] = core::array::from_fn(|i| !(i as u8));
    block_on(
        spd.write_block_data(&mut smbus, hal, SCRATCH + 0x20, &blk),
        || {},
    )
    .map_err(|e| err("block write", e))?;
    let mut out = [0u8; 32];
    let k = block_on(
        spd.read_block_data(&mut smbus, hal, SCRATCH + 0x20, &mut out),
        || {},
    )
    .map_err(|e| err("block read", e))?;
    ensure!(
        k == 32 && out == blk,
        "block read back {k} bytes {:02x?}",
        out
    );
    // Another EEPROM is untouched.
    let other = block_on(
        Client::new(Addr::new(0x51)).read_byte_data(&mut smbus, hal, SCRATCH),
        || {},
    )
    .map_err(|e| err("0x51", e))?;
    println!(
        "  round trips ok (byte, word, I2C block 16, SMBus block 32); 0x51[{SCRATCH:#x}] = {other:#x}"
    );

    smbus.restore();
    Ok(())
}
