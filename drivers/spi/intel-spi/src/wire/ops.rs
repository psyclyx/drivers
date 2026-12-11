//! The SPI memory operations the controller accepts
//! (`INTEL_SPI_GENERIC_OPS`, `erase_64k_mem_ops[]`) and the match a
//! request goes through (`intel_spi_match_mem_op`, `intel_spi_cmp_mem_op`):
//! the controller runs a fixed set of flash commands, most of them through
//! a hardware sequencer cycle that replaces the opcode.

use spi_nor::opcode::{
    SPINOR_OP_BE_4K, SPINOR_OP_BE_4K_4B, SPINOR_OP_PP, SPINOR_OP_PP_4B, SPINOR_OP_RDID,
    SPINOR_OP_RDSFDP, SPINOR_OP_RDSR, SPINOR_OP_READ, SPINOR_OP_READ_4B, SPINOR_OP_READ_FAST,
    SPINOR_OP_READ_FAST_4B, SPINOR_OP_SE, SPINOR_OP_SE_4B, SPINOR_OP_WRDI, SPINOR_OP_WREN,
    SPINOR_OP_WRSR,
};

use super::cycle::FCycle;

/// The direction of an operation's data phase (`enum spi_mem_data_dir`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dir {
    /// `SPI_MEM_NO_DATA`.
    None,
    /// `SPI_MEM_DATA_IN`: from the flash.
    In,
    /// `SPI_MEM_DATA_OUT`: to the flash.
    Out,
}

/// The shape of a `struct spi_mem_op` the match looks at: a one-byte
/// opcode, its address length and the data phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MemOp {
    /// The opcode.
    pub opcode: u8,
    /// Opcode phase bus width.
    pub cmd_buswidth: u8,
    /// Address bytes (0: none).
    pub addr_nbytes: u8,
    /// The data phase direction.
    pub dir: Dir,
    /// Data phase bus width (ignored without data).
    pub data_buswidth: u8,
    /// Any phase is double transfer rate.
    pub dtr: bool,
}

impl MemOp {
    /// A single-wire operation.
    #[must_use]
    pub const fn new(opcode: u8, addr_nbytes: u8, dir: Dir) -> Self {
        Self {
            opcode,
            cmd_buswidth: 1,
            addr_nbytes,
            dir,
            data_buswidth: 1,
            dtr: false,
        }
    }
    /// With a wider data phase.
    #[must_use]
    pub const fn data_width(self, w: u8) -> Self {
        Self {
            data_buswidth: w,
            ..self
        }
    }
}

/// How the controller executes a matched operation (the row's
/// `exec_op`, with its `replacement_op`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Exec {
    /// `intel_spi_read_reg`: a register read (hardware cycle or software
    /// opcode, at most 64 bytes).
    ReadReg(FCycle),
    /// `intel_spi_write_reg`: a register write (WREN/WRDI are handled
    /// without a cycle; `None`: no replacement cycle).
    WriteReg(Option<FCycle>),
    /// `intel_spi_read`: hardware sequencer reads.
    Read,
    /// `intel_spi_write`: hardware sequencer writes.
    Write,
    /// `intel_spi_erase` with this cycle (or the opcode on the software
    /// sequencer).
    Erase(FCycle),
}

/// One row of the operation table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpRow {
    /// The operation template.
    pub op: MemOp,
    /// How it runs.
    pub exec: Exec,
}

const fn row(op: MemOp, exec: Exec) -> OpRow {
    OpRow { op, exec }
}

const fn read_rows(opcode: u8, addr: u8) -> [OpRow; 3] {
    [
        row(MemOp::new(opcode, addr, Dir::In), Exec::Read),
        row(MemOp::new(opcode, addr, Dir::In).data_width(2), Exec::Read),
        row(MemOp::new(opcode, addr, Dir::In).data_width(4), Exec::Read),
    ]
}

/// The rows of `INTEL_SPI_GENERIC_OPS` followed by the three 64 KiB erase
/// rows of `erase_64k_mem_ops[]`; [`GENERIC_OPS`] is the prefix.
pub const ALL_OPS: &[OpRow; 33] = &{
    let r3 = read_rows(SPINOR_OP_READ, 3);
    let r4 = read_rows(SPINOR_OP_READ, 4);
    let f3 = read_rows(SPINOR_OP_READ_FAST, 3);
    let f4 = read_rows(SPINOR_OP_READ_FAST, 4);
    let r4b = read_rows(SPINOR_OP_READ_4B, 4);
    let f4b = read_rows(SPINOR_OP_READ_FAST_4B, 4);
    [
        row(
            MemOp::new(SPINOR_OP_RDID, 0, Dir::In),
            Exec::ReadReg(FCycle::RdId),
        ),
        row(
            MemOp::new(SPINOR_OP_RDSR, 0, Dir::In),
            Exec::ReadReg(FCycle::RdSr),
        ),
        row(
            MemOp::new(SPINOR_OP_WRSR, 0, Dir::Out),
            Exec::WriteReg(Some(FCycle::WrSr)),
        ),
        row(
            MemOp::new(SPINOR_OP_RDSFDP, 3, Dir::In),
            Exec::ReadReg(FCycle::RdSfdp),
        ),
        r3[0],
        r3[1],
        r3[2],
        r4[0],
        r4[1],
        r4[2],
        f3[0],
        f3[1],
        f3[2],
        f4[0],
        f4[1],
        f4[2],
        r4b[0],
        r4b[1],
        r4b[2],
        f4b[0],
        f4b[1],
        f4b[2],
        row(MemOp::new(SPINOR_OP_PP, 3, Dir::Out), Exec::Write),
        row(MemOp::new(SPINOR_OP_PP, 4, Dir::Out), Exec::Write),
        row(MemOp::new(SPINOR_OP_PP_4B, 4, Dir::Out), Exec::Write),
        row(
            MemOp::new(SPINOR_OP_WREN, 0, Dir::None),
            Exec::WriteReg(None),
        ),
        row(
            MemOp::new(SPINOR_OP_WRDI, 0, Dir::None),
            Exec::WriteReg(None),
        ),
        row(
            MemOp::new(SPINOR_OP_BE_4K, 3, Dir::None),
            Exec::Erase(FCycle::Erase),
        ),
        row(
            MemOp::new(SPINOR_OP_BE_4K, 4, Dir::None),
            Exec::Erase(FCycle::Erase),
        ),
        row(
            MemOp::new(SPINOR_OP_BE_4K_4B, 4, Dir::None),
            Exec::Erase(FCycle::Erase),
        ),
        row(
            MemOp::new(SPINOR_OP_SE, 3, Dir::None),
            Exec::Erase(FCycle::Erase64K),
        ),
        row(
            MemOp::new(SPINOR_OP_SE, 4, Dir::None),
            Exec::Erase(FCycle::Erase64K),
        ),
        row(
            MemOp::new(SPINOR_OP_SE_4B, 4, Dir::None),
            Exec::Erase(FCycle::Erase64K),
        ),
    ]
};

/// `generic_mem_ops[]`.
pub const GENERIC_OPS: &[OpRow] = ALL_OPS.split_at(30).0;
/// `erase_64k_mem_ops[]`.
pub const ERASE_64K_OPS: &[OpRow] = ALL_OPS.as_slice();

/// `intel_spi_cmp_mem_op`: the opcode phase, the address length and the
/// data direction must match; the data width too when there is data.
#[must_use]
pub const fn matches(row: &MemOp, op: &MemOp) -> bool {
    row.opcode == op.opcode
        && row.cmd_buswidth == op.cmd_buswidth
        && row.dtr == op.dtr
        && row.addr_nbytes == op.addr_nbytes
        && row.dir as u8 == op.dir as u8
        && (matches!(row.dir, Dir::None) || row.data_buswidth == op.data_buswidth)
}

/// `intel_spi_match_mem_op`: the first row of `table` matching `op`.
#[must_use]
pub fn match_op(table: &[OpRow], op: &MemOp) -> Option<OpRow> {
    table.iter().find(|r| matches(&r.op, op)).copied()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables() {
        assert_eq!(GENERIC_OPS.len(), 30);
        assert_eq!(ERASE_64K_OPS.len(), 33);
        let se = MemOp::new(SPINOR_OP_SE, 3, Dir::None);
        assert_eq!(match_op(GENERIC_OPS, &se), None);
        assert_eq!(
            match_op(ERASE_64K_OPS, &se).unwrap().exec,
            Exec::Erase(FCycle::Erase64K)
        );
        let quad = MemOp::new(SPINOR_OP_READ_FAST, 3, Dir::In).data_width(4);
        assert_eq!(match_op(GENERIC_OPS, &quad).unwrap().exec, Exec::Read);
        let octal = quad.data_width(8);
        assert_eq!(match_op(GENERIC_OPS, &octal), None);
        let wren = MemOp {
            data_buswidth: 4,
            ..MemOp::new(SPINOR_OP_WREN, 0, Dir::None)
        };
        assert_eq!(
            match_op(GENERIC_OPS, &wren).unwrap().exec,
            Exec::WriteReg(None)
        );
        let dtr = MemOp {
            dtr: true,
            ..MemOp::new(SPINOR_OP_RDID, 0, Dir::In)
        };
        assert_eq!(match_op(GENERIC_OPS, &dtr), None);
        assert_eq!(match_op(ERASE_64K_OPS, &MemOp::new(0, 0, Dir::None)), None);
    }
}
