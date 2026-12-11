//! The indirect register windows, as pure protocols over [`Hw`]: ERI
//! (`_rtl_eri_write()`/`_rtl_eri_read()`), GPHY OCP (`r8168_phy_ocp_*()`),
//! MAC OCP (`r8168_mac_ocp_*()`), 8168dp OCP (`r8168dp_ocp_*()`), 8168ep
//! OCP over ERI (`r8168ep_ocp_*()`), EPHY (`rtl_ephy_*()`), CSI
//! (`rtl_csi_*()`), e-fuse (`rtl8168d_efuse_read()`), the 8169 MDIO window
//! (`r8169_mdio_*()`), the 8168dp MDIO gate (`r8168dp_2_mdio_*()`) and the
//! 8127 SerDes window (`r8127_sds_*()`).
//!
//! Each window is "write the command word, poll its flag, read the data".
//! Linux's `rtl_loop_wait_{high,low}()` bounds live in
//! [`Timeouts`](crate::ctrl::Timeouts); a miss is [`Error::Timeout`] here
//! where Linux logs and returns `~0`.

use crate::ctx::Hw;
use crate::error::{Error, Invalid, Wait};
use crate::quirks::MacVersion;
use crate::regs::{
    self, CSIAR, CSIDR, Csiar, DP_MDIO_ACCESS, EFUSEAR, EPHYAR, ERIAR, ERIDR, Efusear, Ephyar,
    Eriar, GPHY_OCP, OCPAR, OCPDR, Ocpar, Ocpdr, PHYAR, Phyar, R8127_SDS_ADDR, R8127_SDS_CMD,
    R8127_SDS_CMD_EXEC, R8127_SDS_CMD_WE, R8127_SDS_DATA_IN, R8127_SDS_DATA_OUT, eri_mask,
    eri_type,
};
use hw::wait;
use hw::{Diag, Mmio, Sleep};

// ---------------------------------------------------------------------------
// ERI
// ---------------------------------------------------------------------------

/// `r8168fp_adjust_ocp_cmd()`: "based on RTL8168FP_OOBMAC_BASE in vendor
/// driver".
#[inline]
#[must_use]
pub const fn adjust_ocp_cmd(cmd: u32, ty: u32, ver: MacVersion) -> u32 {
    if ty == eri_type::OOB && matches!(ver, MacVersion::V52) {
        cmd | (regs::R8168FP_OOBMAC_BASE << 18)
    } else {
        cmd
    }
}

/// `_rtl_eri_write(tp, addr, mask, val, type)`: `ERIDR = val; ERIAR =
/// WRITE_CMD | type | mask | addr; wait FLAG low`. `mask` is the 4-bit byte
/// enable ([`eri_mask`]); `addr` must be dword aligned and `mask` non-zero
/// (Linux `WARN`s and skips).
pub async fn eri_write_typed<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    mask: u32,
    val: u32,
    ty: u32,
) -> Result<(), Error> {
    if addr & 3 != 0 || mask == 0 {
        return Err(Invalid::EriAddress(addr).into());
    }
    let cmd = Eriar(0)
        .with(Eriar::FLAG, 1)
        .with(Eriar::TYPE, ty)
        .with(Eriar::MASK, mask)
        .with(Eriar::ADDR, u32::from(addr));
    hw.write(ERIDR, val);
    hw.write(ERIAR, Eriar(adjust_ocp_cmd(cmd.0, ty, ver)));
    wait::bit(
        hw.hal,
        Wait::EriarFlag,
        hw.regs,
        ERIAR,
        Eriar::FLAG,
        false,
        hw.t.eriar,
    )
    .await?;
    Ok(())
}

/// `_rtl_eri_read(tp, addr, type)`: `ERIAR = READ_CMD | type | MASK_1111 |
/// addr; wait FLAG high; ERIDR`.
pub async fn eri_read_typed<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    ty: u32,
) -> Result<u32, Error> {
    let cmd = Eriar(0)
        .with(Eriar::TYPE, ty)
        .with(Eriar::MASK, eri_mask::M1111)
        .with(Eriar::ADDR, u32::from(addr));
    hw.write(ERIAR, Eriar(adjust_ocp_cmd(cmd.0, ty, ver)));
    wait::bit(
        hw.hal,
        Wait::EriarFlag,
        hw.regs,
        ERIAR,
        Eriar::FLAG,
        true,
        hw.t.eriar,
    )
    .await?;
    Ok(hw.read(ERIDR))
}

/// `rtl_eri_write()`: an `ERIAR_EXGMAC` write.
#[inline]
pub async fn eri_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    mask: u32,
    val: u32,
) -> Result<(), Error> {
    eri_write_typed(hw, ver, addr, mask, val, eri_type::EXGMAC).await
}

/// `rtl_eri_read()`: an `ERIAR_EXGMAC` read.
#[inline]
pub async fn eri_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
) -> Result<u32, Error> {
    eri_read_typed(hw, ver, addr, eri_type::EXGMAC).await
}

/// `rtl_w0w1_eri()`: read, clear `m`, set `p`, write with all bytes enabled.
pub async fn eri_w0w1<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    p: u32,
    m: u32,
) -> Result<(), Error> {
    let val = eri_read(hw, ver, addr).await?;
    eri_write(hw, ver, addr, eri_mask::M1111, (val & !m) | p).await
}

/// `rtl_eri_set_bits()`.
#[inline]
pub async fn eri_set_bits<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    p: u32,
) -> Result<(), Error> {
    eri_w0w1(hw, ver, addr, p, 0).await
}

/// `rtl_eri_clear_bits()`.
#[inline]
pub async fn eri_clear_bits<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    addr: u16,
    m: u32,
) -> Result<(), Error> {
    eri_w0w1(hw, ver, addr, 0, m).await
}

// ---------------------------------------------------------------------------
// OCP (GPHY and MAC)
// ---------------------------------------------------------------------------

/// `rtl_ocp_reg_failure()`: an OCP register must be even and below `0x10000`.
#[inline]
pub const fn check_ocp_reg(reg: u32) -> Result<(), Invalid> {
    if reg & 0xffff_0001 != 0 {
        Err(Invalid::OcpRegister(reg))
    } else {
        Ok(())
    }
}

/// The OCP command word: `OCPAR_FLAG? | (reg << 15) | data`.
#[inline(always)]
#[must_use]
pub const fn ocp_cmd(reg: u32, data: u16, write: bool) -> u32 {
    (if write { 1u32 << 31 } else { 0 }) | (reg << 15) | data as u32
}

/// `r8168_phy_ocp_write()`: `GPHY_OCP = FLAG | reg << 15 | data; wait FLAG low`.
pub async fn phy_ocp_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u32,
    data: u16,
) -> Result<(), Error> {
    check_ocp_reg(reg)?;
    hw.write(GPHY_OCP, Ocpdr(ocp_cmd(reg, data, true)));
    wait::bit(
        hw.hal,
        Wait::GphyOcpFlag,
        hw.regs,
        GPHY_OCP,
        Ocpdr::FLAG,
        false,
        hw.t.gphy_ocp,
    )
    .await?;
    Ok(())
}

/// `r8168_phy_ocp_read()`: `GPHY_OCP = reg << 15; wait FLAG high; GPHY_OCP & 0xffff`.
pub async fn phy_ocp_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u32,
) -> Result<u16, Error> {
    check_ocp_reg(reg)?;
    hw.write(GPHY_OCP, Ocpdr(ocp_cmd(reg, 0, false)));
    let v = wait::bit(
        hw.hal,
        Wait::GphyOcpFlag,
        hw.regs,
        GPHY_OCP,
        Ocpdr::FLAG,
        true,
        hw.t.gphy_ocp,
    )
    .await?;
    Ok(v.get(Ocpdr::DATA) as u16)
}

/// `__r8168_mac_ocp_write()`: `OCPDR = FLAG | reg << 15 | data`. No wait:
/// the MAC OCP window completes synchronously.
#[inline]
pub fn mac_ocp_write<R: Mmio>(hw: &R, reg: u32, data: u16) -> Result<(), Invalid> {
    check_ocp_reg(reg)?;
    hw.write(OCPDR, Ocpdr(ocp_cmd(reg, data, true)));
    Ok(())
}

/// `__r8168_mac_ocp_read()`: `OCPDR = reg << 15; OCPDR & 0xffff`.
#[inline]
pub fn mac_ocp_read<R: Mmio>(hw: &R, reg: u32) -> Result<u16, Invalid> {
    check_ocp_reg(reg)?;
    hw.write(OCPDR, Ocpdr(ocp_cmd(reg, 0, false)));
    Ok(hw.read(OCPDR).get(Ocpdr::DATA) as u16)
}

/// `r8168_mac_ocp_modify()`: read, clear `mask`, set `set`, write.
#[inline]
pub fn mac_ocp_modify<R: Mmio>(hw: &R, reg: u32, mask: u16, set: u16) -> Result<(), Invalid> {
    let data = mac_ocp_read(hw, reg)?;
    mac_ocp_write(hw, reg, (data & !mask) | set)
}

// ---------------------------------------------------------------------------
// 8168dp / 8168ep OCP (DASH)
// ---------------------------------------------------------------------------

/// `r8168dp_ocp_read()`: `OCPAR = 0xf << 12 | reg; wait FLAG high; OCPDR`.
pub async fn dp_ocp_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u16,
) -> Result<u32, Error> {
    hw.write(
        OCPAR,
        Ocpar(0)
            .with(Ocpar::MASK, 0xf)
            .with(Ocpar::REG, u32::from(reg & 0x0fff)),
    );
    wait::bit(
        hw.hal,
        Wait::OcparFlag,
        hw.regs,
        OCPAR,
        Ocpar::FLAG,
        true,
        hw.t.ocpar,
    )
    .await?;
    Ok(hw.read(OCPDR).0)
}

/// `r8168dp_ocp_write()`: `OCPDR = data; OCPAR = FLAG | mask << 12 | reg; wait FLAG low`.
pub async fn dp_ocp_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mask: u8,
    reg: u16,
    data: u32,
) -> Result<(), Error> {
    hw.write(OCPDR, Ocpdr(data));
    hw.write(
        OCPAR,
        Ocpar(0)
            .with(Ocpar::FLAG, 1)
            .with(Ocpar::MASK, u32::from(mask & 0x0f))
            .with(Ocpar::REG, u32::from(reg & 0x0fff)),
    );
    wait::bit(
        hw.hal,
        Wait::OcparFlag,
        hw.regs,
        OCPAR,
        Ocpar::FLAG,
        false,
        hw.t.ocpar,
    )
    .await?;
    Ok(())
}

/// `r8168ep_ocp_read()`: an `ERIAR_OOB` read.
#[inline]
pub async fn ep_ocp_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    reg: u16,
) -> Result<u32, Error> {
    eri_read_typed(hw, ver, reg, eri_type::OOB).await
}

/// `r8168ep_ocp_write()`: an `ERIAR_OOB` write with `mask` as byte enables.
#[inline]
pub async fn ep_ocp_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    mask: u8,
    reg: u16,
    data: u32,
) -> Result<(), Error> {
    eri_write_typed(hw, ver, reg, u32::from(mask & 0x0f), data, eri_type::OOB).await
}

/// `r8168dp_oob_notify()`: `rtl_eri_write(0xe8, MASK_0001, cmd)` then
/// `r8168dp_ocp_write(0x1, 0x30, 1)`.
pub async fn dp_oob_notify<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ver: MacVersion,
    cmd: u32,
) -> Result<(), Error> {
    eri_write(hw, ver, 0xe8, eri_mask::M0001, cmd).await?;
    dp_ocp_write(hw, 0x1, 0x30, 0x0000_0001).await
}

/// `rtl8168_get_ocp_reg()`: the DASH status register of 8168dp (`0xb8` on
/// `VER_31`, `0x10` otherwise).
#[inline]
#[must_use]
pub const fn dp_ocp_status_reg(ver: MacVersion) -> u16 {
    if matches!(ver, MacVersion::V31) {
        0xb8
    } else {
        0x10
    }
}

// ---------------------------------------------------------------------------
// EPHY
// ---------------------------------------------------------------------------

/// `rtl_ephy_write()`: `EPHYAR = WRITE_CMD | value | reg << 16; wait FLAG
/// low; udelay(10)`.
pub async fn ephy_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u8,
    value: u16,
) -> Result<(), Error> {
    hw.write(
        EPHYAR,
        Ephyar(0)
            .with(Ephyar::FLAG, 1)
            .with(Ephyar::DATA, u32::from(value))
            .with(Ephyar::REG, u32::from(reg & 0x1f)),
    );
    wait::bit(
        hw.hal,
        Wait::EphyarFlag,
        hw.regs,
        EPHYAR,
        Ephyar::FLAG,
        false,
        hw.t.ephyar,
    )
    .await?;
    hw.sleep(hw.t.ephyar_gap).await;
    Ok(())
}

/// `rtl_ephy_read()`: `EPHYAR = reg << 16; wait FLAG high; EPHYAR & 0xffff`.
pub async fn ephy_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u8,
) -> Result<u16, Error> {
    hw.write(EPHYAR, Ephyar(0).with(Ephyar::REG, u32::from(reg & 0x1f)));
    let v = wait::bit(
        hw.hal,
        Wait::EphyarFlag,
        hw.regs,
        EPHYAR,
        Ephyar::FLAG,
        true,
        hw.t.ephyar,
    )
    .await?;
    Ok(v.get(Ephyar::DATA) as u16)
}

/// One row of an `ephy_info` table: `offset`, `mask`, `bits`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EphyInfo {
    /// EPHY register.
    pub offset: u8,
    /// Bits to clear.
    pub mask: u16,
    /// Bits to set.
    pub bits: u16,
}

/// `{ offset, mask, bits }`.
pub const fn ephy(offset: u8, mask: u16, bits: u16) -> EphyInfo {
    EphyInfo { offset, mask, bits }
}

/// `rtl_ephy_init()`: for each row, `write(offset, (read(offset) & ~mask) | bits)`.
pub async fn ephy_init<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    table: &[EphyInfo],
) -> Result<(), Error> {
    for e in table {
        let w = (ephy_read(hw, e.offset).await? & !e.mask) | e.bits;
        ephy_write(hw, e.offset, w).await?;
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// CSI
// ---------------------------------------------------------------------------

/// `rtl_csi_write()`: `CSIDR = value; CSIAR = WRITE_CMD | addr | BYTE_ENABLE
/// | func << 16; wait FLAG low`. `func` is the PCI function number.
pub async fn csi_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    func: u8,
    addr: u16,
    value: u32,
) -> Result<(), Error> {
    hw.write(CSIDR, value);
    hw.write(
        CSIAR,
        Csiar(0)
            .with(Csiar::FLAG, 1)
            .with(Csiar::ADDR, u32::from(addr & 0x0fff))
            .with(Csiar::BYTE_ENABLE, 0xf)
            .with(Csiar::FUNC, u32::from(func & 7)),
    );
    wait::bit(
        hw.hal,
        Wait::CsiarFlag,
        hw.regs,
        CSIAR,
        Csiar::FLAG,
        false,
        hw.t.csiar,
    )
    .await?;
    Ok(())
}

/// `rtl_csi_read()`: `CSIAR = addr | func << 16 | BYTE_ENABLE; wait FLAG high; CSIDR`.
pub async fn csi_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    func: u8,
    addr: u16,
) -> Result<u32, Error> {
    hw.write(
        CSIAR,
        Csiar(0)
            .with(Csiar::ADDR, u32::from(addr & 0x0fff))
            .with(Csiar::BYTE_ENABLE, 0xf)
            .with(Csiar::FUNC, u32::from(func & 7)),
    );
    wait::bit(
        hw.hal,
        Wait::CsiarFlag,
        hw.regs,
        CSIAR,
        Csiar::FLAG,
        true,
        hw.t.csiar,
    )
    .await?;
    Ok(hw.read(CSIDR))
}

/// `rtl_csi_mod()`: read-modify-write a dword-aligned CSI address ("No
/// native access to PCI extended config space, falling back to CSI").
pub async fn csi_mod<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    func: u8,
    addr: u16,
    mask: u32,
    set: u32,
) -> Result<(), Error> {
    if !addr.is_multiple_of(4) {
        return Err(Invalid::CsiAddress(addr).into());
    }
    let val = csi_read(hw, func, addr).await?;
    csi_write(hw, func, addr, (val & !mask) | set).await
}

// ---------------------------------------------------------------------------
// E-fuse
// ---------------------------------------------------------------------------

/// `rtl8168d_efuse_read()`: `EFUSEAR = reg << 8; wait FLAG high; EFUSEAR & 0xff`.
pub async fn efuse_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u16,
) -> Result<u8, Error> {
    hw.write(
        EFUSEAR,
        Efusear(0).with(Efusear::REG, u32::from(reg & 0x03ff)),
    );
    let v = wait::bit(
        hw.hal,
        Wait::EfusearFlag,
        hw.regs,
        EFUSEAR,
        Efusear::FLAG,
        true,
        hw.t.efusear,
    )
    .await?;
    Ok(v.get(Efusear::DATA) as u8)
}

// ---------------------------------------------------------------------------
// MDIO through PHYAR (8169/8168 before 8168g)
// ---------------------------------------------------------------------------

/// `r8169_mdio_write()`: `PHYAR = 0x80000000 | reg << 16 | value; wait FLAG
/// low; udelay(20)`.
pub async fn mdio_write_phyar<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u8,
    value: u16,
) -> Result<(), Error> {
    hw.write(
        PHYAR,
        Phyar(0)
            .with(Phyar::FLAG, 1)
            .with(Phyar::REG, u32::from(reg & 0x1f))
            .with(Phyar::DATA, u32::from(value)),
    );
    let r = wait::bit(
        hw.hal,
        Wait::PhyarFlag,
        hw.regs,
        PHYAR,
        Phyar::FLAG,
        false,
        hw.t.phyar,
    )
    .await;
    // The delay is owed whether or not the flag was seen (Linux: udelay
    // after the loop, unconditionally).
    hw.sleep(hw.t.phyar_gap).await;
    r?;
    Ok(())
}

/// `r8169_mdio_read()`: `PHYAR = reg << 16; wait FLAG high; PHYAR & 0xffff; udelay(20)`.
pub async fn mdio_read_phyar<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    reg: u8,
) -> Result<u16, Error> {
    hw.write(PHYAR, Phyar(0).with(Phyar::REG, u32::from(reg & 0x1f)));
    let r = wait::bit(
        hw.hal,
        Wait::PhyarFlag,
        hw.regs,
        PHYAR,
        Phyar::FLAG,
        true,
        hw.t.phyar,
    )
    .await;
    hw.sleep(hw.t.phyar_gap).await;
    Ok(r?.get(Phyar::DATA) as u16)
}

/// `r8168dp_2_mdio_start()`: clear bit 17 of `0xd0`.
#[inline]
pub fn dp2_mdio_start<R: Mmio>(hw: &R) {
    hw.modify(DP_MDIO_ACCESS, |v| v & !regs::R8168DP_1_MDIO_ACCESS_BIT);
}

/// `r8168dp_2_mdio_stop()`: set bit 17 of `0xd0`.
#[inline]
pub fn dp2_mdio_stop<R: Mmio>(hw: &R) {
    hw.modify(DP_MDIO_ACCESS, |v| v | regs::R8168DP_1_MDIO_ACCESS_BIT);
}

// ---------------------------------------------------------------------------
// 8127 SerDes
// ---------------------------------------------------------------------------

/// The SerDes address word: `(index << 11) | (page << 5) | reg`.
#[inline]
#[must_use]
pub const fn sds_addr(index: u16, page: u16, reg: u16) -> u16 {
    (index << 11) | (page << 5) | reg
}

/// `r8127_sds_read()`.
pub async fn sds_read<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    index: u16,
    page: u16,
    reg: u16,
) -> Result<u16, Error> {
    hw.write(R8127_SDS_ADDR, sds_addr(index, page, reg));
    hw.write(R8127_SDS_CMD, R8127_SDS_CMD_EXEC);
    wait::bit(
        hw.hal,
        Wait::SdsCmd,
        hw.regs,
        R8127_SDS_CMD,
        hw::Field::bit(0),
        false,
        hw.t.sds_cmd,
    )
    .await?;
    Ok(hw.read(R8127_SDS_DATA_OUT))
}

/// `r8127_sds_write()`.
pub async fn sds_write<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    index: u16,
    page: u16,
    reg: u16,
    val: u16,
) -> Result<(), Error> {
    hw.write(R8127_SDS_DATA_IN, val);
    hw.write(R8127_SDS_ADDR, sds_addr(index, page, reg));
    hw.write(R8127_SDS_CMD, R8127_SDS_CMD_EXEC | R8127_SDS_CMD_WE);
    wait::bit(
        hw.hal,
        Wait::SdsCmd,
        hw.regs,
        R8127_SDS_CMD,
        hw::Field::bit(0),
        false,
        hw.t.sds_cmd,
    )
    .await?;
    Ok(())
}

/// `r8127_sds_modify()`.
pub async fn sds_modify<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    index: u16,
    page: u16,
    reg: u16,
    clear: u16,
    set: u16,
) -> Result<(), Error> {
    let v = sds_read(hw, index, page, reg).await?;
    sds_write(hw, index, page, reg, (v & !clear) | set).await
}

/// `rtl8169_sds_read()`: a SerDes read through the MAC OCP window (8116AF /
/// 8127 PCS state).
pub fn sds_read_ocp<R: Mmio>(hw: &R, sds_reg: u16) -> Result<u16, Invalid> {
    mac_ocp_write(hw, u32::from(regs::OCP_SDS_ADDR_REG), sds_reg)?;
    mac_ocp_write(hw, u32::from(regs::OCP_SDS_CMD_REG), regs::SDS_CMD_READ)?;
    mac_ocp_read(hw, u32::from(regs::OCP_SDS_DATA_REG))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_words() {
        assert_eq!(
            ocp_cmd(0xe8de, 0x1234, true),
            0x8000_0000 | (0xe8de << 15) | 0x1234
        );
        assert_eq!(ocp_cmd(0xa400 + 2, 0, false), (0xa402) << 15);
        assert!(check_ocp_reg(0xa401).is_err());
        assert!(check_ocp_reg(0x1_0000).is_err());
        assert!(check_ocp_reg(0xfffe).is_ok());
        assert_eq!(
            adjust_ocp_cmd(0x8000_0000, eri_type::OOB, MacVersion::V52),
            0x8000_0000 | (0xf70 << 18)
        );
        assert_eq!(
            adjust_ocp_cmd(0x8000_0000, eri_type::OOB, MacVersion::V51),
            0x8000_0000
        );
        assert_eq!(adjust_ocp_cmd(1, eri_type::EXGMAC, MacVersion::V52), 1);
        assert_eq!(dp_ocp_status_reg(MacVersion::V31), 0xb8);
        assert_eq!(dp_ocp_status_reg(MacVersion::V28), 0x10);
        assert_eq!(sds_addr(0, 1, 31), (1 << 5) | 31);
    }
}
