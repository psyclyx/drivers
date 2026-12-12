//! ACCESS_REG and the registers Linux's bring-up uses (`port.c`
//! `mlx5_access_reg()`): the host endianness (`main.c` `set_hca_ctrl()`),
//! the firmware's default timeouts (`lib/tout.c` `tout_query_dtor()`), the
//! port's administrative state (`mlx5_set_port_admin_status()`,
//! `mlx5_query_port_admin_status()`) and its MTU (`mlx5_set_port_mtu()`,
//! `mlx5_query_port_mtu()`). Each register access is a [`Command`] whose
//! input and output carry the register at [`access_register::DATA`].

use super::commands::Command;
use super::ifc::{
    access_register, dtor_reg, host_endianness_reg, opcode, paos_reg, pmtu_reg, reg_id,
};
use super::prm::{Fld, Prm};
use crate::regs::iseg_timeout_ms;

const DATA: usize = access_register::DATA;

fn header<P: Prm + ?Sized>(p: &mut P, id: u16) {
    access_register::REGISTER_ID.set(p, u32::from(id));
}

/// The value `set_hca_ctrl()` writes for this build's byte order
/// (`MLX5_SET_HOST_ENDIANNESS`).
#[must_use]
pub const fn host_endianness() -> u8 {
    if cfg!(target_endian = "big") {
        host_endianness_reg::BIG as u8
    } else {
        host_endianness_reg::LITTLE as u8
    }
}

/// Write HOST_ENDIANNESS (`set_hca_ctrl()`; Linux skips it on a VF).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetHostEndianness(pub u8);

impl Command for SetHostEndianness {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = ();
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_WRITE
    }
    fn in_len(&self) -> usize {
        DATA + host_endianness_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + host_endianness_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::HOST_ENDIANNESS);
        host_endianness_reg::HE.at(DATA).set(p, u32::from(self.0));
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// The DTOR timeouts the control path uses, in milliseconds; 0 where the
/// firmware gives none (Linux then keeps its default).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Dtor {
    /// `pcie_toggle_to` (`MLX5_TO_PCI_TOGGLE_MS`).
    pub pcie_toggle_ms: u64,
    /// `health_poll_to` (`MLX5_TO_HEALTH_POLL_INTERVAL_MS`).
    pub health_poll_ms: u64,
    /// `fw_reset_to` (`MLX5_TO_FW_RESET_MS`, to which Linux adds the PCIe toggle).
    pub fw_reset_ms: u64,
    /// `tear_down_to` (`MLX5_TO_TEARDOWN_MS`).
    pub tear_down_ms: u64,
    /// `reclaim_pages_to` (`MLX5_TO_RECLAIM_PAGES_MS`).
    pub reclaim_pages_ms: u64,
}

/// Read DTOR (`tout_query_dtor()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryDtor;

impl Command for QueryDtor {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = Dtor;
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_READ
    }
    fn in_len(&self) -> usize {
        DATA + dtor_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + dtor_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::DTOR);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> Dtor {
        let ms = |f: Fld| iseg_timeout_ms(f.at(DATA).get(p));
        Dtor {
            pcie_toggle_ms: ms(dtor_reg::PCIE_TOGGLE_TO),
            health_poll_ms: ms(dtor_reg::HEALTH_POLL_TO),
            fw_reset_ms: ms(dtor_reg::FW_RESET_TO),
            tear_down_ms: ms(dtor_reg::TEAR_DOWN_TO),
            reclaim_pages_ms: ms(dtor_reg::RECLAIM_PAGES_TO),
        }
    }
}

/// A port's administrative or operational status (`enum mlx5_port_status`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortStatus {
    /// `MLX5_PORT_UP`.
    Up,
    /// `MLX5_PORT_DOWN`.
    Down,
    /// Anything else the firmware reports.
    Other(u8),
}

impl PortStatus {
    /// The register value.
    #[must_use]
    pub const fn raw(self) -> u32 {
        match self {
            Self::Up => paos_reg::UP,
            Self::Down => paos_reg::DOWN,
            Self::Other(v) => v as u32,
        }
    }
    /// From the register value.
    #[must_use]
    pub const fn from_raw(v: u32) -> Self {
        match v {
            paos_reg::UP => Self::Up,
            paos_reg::DOWN => Self::Down,
            _ => Self::Other(v as u8),
        }
    }
}

/// What PAOS reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Paos {
    /// `admin_status`.
    pub admin: PortStatus,
    /// `oper_status`.
    pub oper: PortStatus,
}

/// Write PAOS of port 1 with `ase` (`mlx5_set_port_admin_status()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetPaos(pub PortStatus);

impl Command for SetPaos {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = ();
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_WRITE
    }
    fn in_len(&self) -> usize {
        DATA + paos_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + paos_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::PAOS);
        paos_reg::LOCAL_PORT.at(DATA).set(p, 1);
        paos_reg::ADMIN_STATUS.at(DATA).set(p, self.0.raw());
        paos_reg::ASE.at(DATA).set(p, 1);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// Read PAOS of port 1 (`mlx5_query_port_admin_status()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryPaos;

impl Command for QueryPaos {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = Paos;
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_READ
    }
    fn in_len(&self) -> usize {
        DATA + paos_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + paos_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::PAOS);
        paos_reg::LOCAL_PORT.at(DATA).set(p, 1);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> Paos {
        Paos {
            admin: PortStatus::from_raw(paos_reg::ADMIN_STATUS.at(DATA).get(p)),
            oper: PortStatus::from_raw(paos_reg::OPER_STATUS.at(DATA).get(p)),
        }
    }
}

/// What PMTU reports: hardware MTUs (frame, VLAN tag and FCS included).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pmtu {
    /// `max_mtu`.
    pub max: u16,
    /// `admin_mtu`.
    pub admin: u16,
    /// `oper_mtu`.
    pub oper: u16,
}

/// Write PMTU's `admin_mtu` of port 1 (`mlx5_set_port_mtu()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetPmtu(pub u16);

impl Command for SetPmtu {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = ();
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_WRITE
    }
    fn in_len(&self) -> usize {
        DATA + pmtu_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + pmtu_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::PMTU);
        pmtu_reg::ADMIN_MTU.at(DATA).set(p, u32::from(self.0));
        pmtu_reg::LOCAL_PORT.at(DATA).set(p, 1);
    }
    fn decode<P: Prm + ?Sized>(&self, _: &P) {}
}

/// Read PMTU of port 1 (`mlx5_query_port_mtu()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueryPmtu;

impl Command for QueryPmtu {
    const OPCODE: u16 = opcode::ACCESS_REG;
    type Output = Pmtu;
    fn op_mod(&self) -> u16 {
        access_register::OP_MOD_READ
    }
    fn in_len(&self) -> usize {
        DATA + pmtu_reg::LEN
    }
    fn out_len(&self) -> usize {
        DATA + pmtu_reg::LEN
    }
    fn encode<P: Prm + ?Sized>(&self, p: &mut P) {
        header(p, reg_id::PMTU);
        pmtu_reg::LOCAL_PORT.at(DATA).set(p, 1);
    }
    fn decode<P: Prm + ?Sized>(&self, p: &P) -> Pmtu {
        Pmtu {
            max: pmtu_reg::MAX_MTU.at(DATA).get(p) as u16,
            admin: pmtu_reg::ADMIN_MTU.at(DATA).get(p) as u16,
            oper: pmtu_reg::OPER_MTU.at(DATA).get(p) as u16,
        }
    }
}

/// What Linux adds to the netdev MTU for the hardware MTU
/// (`MLX5E_ETH_HARD_MTU`: Ethernet header, one VLAN tag, FCS).
pub const HARD_MTU: u16 =
    (eth::frame::ETH_HLEN + eth::frame::VLAN_HLEN + eth::frame::ETH_FCS_LEN) as u16;

/// `MLX5E_SW2HW_MTU`.
#[must_use]
pub const fn sw_to_hw_mtu(sw: u16) -> u16 {
    sw.saturating_add(HARD_MTU)
}

/// `MLX5E_HW2SW_MTU`.
#[must_use]
pub const fn hw_to_sw_mtu(hw: u16) -> u16 {
    hw.saturating_sub(HARD_MTU)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::commands::write_header;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn encoded<C: Command>(c: &C) -> Vec<u8> {
        let mut b = vec![0u8; c.in_len()];
        write_header(b.as_mut_slice(), C::OPCODE, c.op_mod());
        c.encode(b.as_mut_slice());
        b
    }

    #[test]
    fn host_endianness_is_register_0x7004_written() {
        let b = encoded(&SetHostEndianness(host_endianness()));
        assert_eq!(&b[..2], &[0x08, 0x05]);
        assert_eq!(&b[6..8], &[0, 0], "op_mod 0: write");
        assert_eq!(&b[10..12], &[0x70, 0x04]);
        assert_eq!(b.len(), 0x20);
        assert_eq!(b[0x10], 0, "little-endian host");
    }

    #[test]
    fn paos_sets_admin_with_ase() {
        let b = encoded(&SetPaos(PortStatus::Up));
        // local_port 1, admin_status 1 (UP), ase
        assert_eq!(&b[0x10..0x18], &[0, 1, 1, 0, 0x80, 0, 0, 0]);
        let q = QueryPaos;
        assert_eq!(q.op_mod(), 1);
        let mut out = vec![0u8; q.out_len()];
        paos_reg::ADMIN_STATUS.at(0x10).set(out.as_mut_slice(), 2);
        paos_reg::OPER_STATUS.at(0x10).set(out.as_mut_slice(), 1);
        assert_eq!(
            q.decode(out.as_slice()),
            Paos {
                admin: PortStatus::Down,
                oper: PortStatus::Up
            }
        );
    }

    #[test]
    fn pmtu_and_dtor_decode() {
        let b = encoded(&SetPmtu(1522));
        assert_eq!(&b[0x14..0x16], &[0, 0]);
        assert_eq!(&b[0x18..0x1a], &1522u16.to_be_bytes());
        let mut out = vec![0u8; QueryDtor.out_len()];
        // pcie_toggle_to: 2 s; fw_reset_to: 60 s; reclaim_pages_to: 5000 ms
        dtor_reg::PCIE_TOGGLE_TO
            .at(0x10)
            .set(out.as_mut_slice(), (1 << 29) + 2);
        dtor_reg::FW_RESET_TO
            .at(0x10)
            .set(out.as_mut_slice(), (1 << 29) + 60);
        dtor_reg::RECLAIM_PAGES_TO
            .at(0x10)
            .set(out.as_mut_slice(), 5000);
        let d = QueryDtor.decode(out.as_slice());
        assert_eq!(
            (
                d.pcie_toggle_ms,
                d.fw_reset_ms,
                d.reclaim_pages_ms,
                d.health_poll_ms
            ),
            (2000, 60_000, 5000, 0)
        );
    }

    proptest! {
        #[test]
        fn mtu_conversions_invert(sw in 0u16..9000) {
            prop_assert_eq!(hw_to_sw_mtu(sw_to_hw_mtu(sw)), sw);
            prop_assert_eq!(sw_to_hw_mtu(sw) - sw, 22);
        }

        #[test]
        fn port_status_round_trips(v in 0u32..16) {
            prop_assert_eq!(PortStatus::from_raw(v).raw(), v);
        }
    }
}
