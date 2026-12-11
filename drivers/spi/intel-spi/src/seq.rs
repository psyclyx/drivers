//! The two sequencers and the operation dispatch: what
//! `intel_spi_hw_cycle`, `intel_spi_sw_cycle`, `intel_spi_read_reg`,
//! `intel_spi_write_reg`, `intel_spi_read`, `intel_spi_write`,
//! `intel_spi_erase` and `intel_spi_exec_mem_op` do.
//!
//! Every cycle is: program `FADDR` (and `FDATA` for a write), start the
//! cycle with `FGO`/`SCGO`, wait for `SCIP` to clear under
//! [`Timeouts::cycle`](crate::Timeouts), then read the status: `FCERR` is
//! [`Fault::Cycle`], `AEL` is [`Fault::Access`]. A read then drains
//! `FDATA` and reads the status once more: Linux's second status read,
//! moved after the FIFO so that a controller that left mid-read (whose
//! `FDATA` reads all ones, like erased flash) is reported `Gone`.

use hw::{Diag, Mmio, Reg, Sleep, wait};
use spi_nor::opcode::{SPINOR_OP_WRDI, SPINOR_OP_WREN};

use crate::ctrl::Controller;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::regs::{
    FADDR, FDATA, HSFSTS_CTL, HsfstsCtl, INTEL_SPI_FIFO_SZ, OPMENU0, OPTYPE_READ_NO_ADDR,
    OPTYPE_READ_WITH_ADDR, OPTYPE_WRITE_NO_ADDR, OPTYPE_WRITE_WITH_ADDR, PREOP_OPTYPE, SsfstsCtl,
};
use crate::wire::FCycle;
use crate::wire::cycle::{
    block_len, fifo_word, fifo_words, hw_go, opcode_index, preop_slot, sw_go, unfifo_word,
};
use crate::wire::ops::{self, Dir, Exec, MemOp, OpRow};

/// The data phase of an operation: the caller's buffer.
#[derive(Debug)]
pub enum Data<'a> {
    /// No data phase.
    None,
    /// Bytes from the flash.
    In(&'a mut [u8]),
    /// Bytes to the flash.
    Out(&'a [u8]),
}

impl Data<'_> {
    /// The direction.
    #[must_use]
    pub const fn dir(&self) -> Dir {
        match self {
            Self::None => Dir::None,
            Self::In(_) => Dir::In,
            Self::Out(_) => Dir::Out,
        }
    }
    /// Bytes in the data phase.
    #[must_use]
    pub const fn len(&self) -> usize {
        match self {
            Self::None => 0,
            Self::In(b) => b.len(),
            Self::Out(b) => b.len(),
        }
    }
    /// Is the data phase empty?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// `FCERR`/`AEL` → the fault, in Linux's order.
const fn status_fault(addr: u32, fcerr: bool, ael: bool, status: u32) -> Result<()> {
    let addr = addr as u64;
    if fcerr {
        Err(Error::Device(Fault::Cycle { addr, status }))
    } else if ael {
        Err(Error::Device(Fault::Access { addr, status }))
    } else {
        Ok(())
    }
}

impl<M: Mmio> Controller<M> {
    /// The operation table for this controller (`ispi->mem_ops`).
    #[must_use]
    pub fn ops(&self) -> &'static [OpRow] {
        if self.detected.erase_64k {
            ops::ERASE_64K_OPS
        } else {
            ops::GENERIC_OPS
        }
    }

    /// `intel_spi_supports_mem_op`: the operation is in the table and, on
    /// a locked controller whose register commands use the software
    /// sequencer, its opcode is in the firmware's menu.
    #[must_use]
    pub fn supports(&self, op: &MemOp) -> Option<OpRow> {
        let row = ops::match_op(self.ops(), op)?;
        if self.detected.swseq_reg
            && self.detected.locked
            && opcode_index(&self.detected.opcodes, op.opcode).is_none()
        {
            return None;
        }
        Some(row)
    }

    /// The software sequencer block (only called where it exists).
    fn sregs(&self) -> usize {
        self.layout.sregs.unwrap_or(0)
    }

    fn write_fifo(&self, data: &[u8]) {
        for i in 0..fifo_words(data.len()) {
            self.regs.write(FDATA.at(i, 4), fifo_word(data, i));
        }
    }

    /// Drain `buf.len()` bytes from `FDATA`, then confirm the controller
    /// is still there (Linux's status read, after the FIFO).
    fn read_fifo(&self, buf: &mut [u8]) -> Result<()> {
        for i in 0..fifo_words(buf.len()) {
            let w = self.regs.read(FDATA.at(i, 4));
            unfifo_word(buf, i, w);
        }
        self.hsfsts().map(|_| ())
    }

    /// Start a hardware cycle on the `FADDR`/`FDATA` already programmed
    /// and wait for it (`intel_spi_hw_cycle` and the cycle half of
    /// `intel_spi_read`/`_write`/`_erase`).
    async fn hw_run<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u32,
        cycle: FCycle,
        len: usize,
        clear_ael: bool,
    ) -> Result<()> {
        let cur = self.hsfsts()?;
        self.regs
            .write(HSFSTS_CTL, hw_go(cur, cycle, len, clear_ael));
        let st = wait::bit(
            hal,
            Wait::HwCycle,
            &self.regs,
            HSFSTS_CTL,
            HsfstsCtl::SCIP,
            false,
            self.cfg.timeouts.cycle,
        )
        .await?;
        status_fault(
            addr,
            st.is_set(HsfstsCtl::FCERR),
            st.is_set(HsfstsCtl::AEL),
            st.0,
        )
    }

    /// `intel_spi_opcode_index`: the `OPMENU` slot for `opcode` (locked:
    /// the firmware's; unlocked: program slot 0 and its type).
    fn opcode_slot(&self, opcode: u8, optype: u32) -> Result<usize> {
        if self.detected.locked {
            return opcode_index(&self.detected.opcodes, opcode)
                .ok_or(Error::Invalid(Invalid::Opcode(opcode)));
        }
        self.regs.write32(self.sregs() + OPMENU0, u32::from(opcode));
        let preop = self.regs.read16(self.sregs() + PREOP_OPTYPE);
        self.regs
            .write32(self.sregs() + PREOP_OPTYPE, optype << 16 | u32::from(preop));
        Ok(0)
    }

    /// `intel_spi_sw_cycle`: run `opcode` through the software sequencer
    /// with `len` data bytes, prefixed by the pending WREN (an atomic
    /// sequence) on a write type.
    async fn sw_cycle<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u32,
        opcode: u8,
        len: usize,
        optype: u32,
    ) -> Result<()> {
        let index = self.opcode_slot(opcode, optype)?;
        // linux: "Always clear it after each SW sequencer operation
        // regardless of whether it is successful or not."
        let atomic = self.atomic_preop.take();
        let slot = match atomic {
            None => None,
            Some(pre) => {
                if optype != OPTYPE_WRITE_NO_ADDR && optype != OPTYPE_WRITE_WITH_ADDR {
                    return Err(Invalid::AtomicRead.into());
                }
                let preop = self.regs.read16(self.sregs() + PREOP_OPTYPE);
                Some(preop_slot(preop, pre).ok_or(Error::Invalid(Invalid::Preop(pre)))?)
            }
        };
        let r = Reg::<SsfstsCtl>::new(self.sregs());
        self.regs.write(r, sw_go(index, len, slot));
        let st = wait::bit(
            hal,
            Wait::SwCycle,
            &self.regs,
            r,
            SsfstsCtl::SCIP,
            false,
            self.cfg.timeouts.cycle,
        )
        .await?;
        status_fault(
            addr,
            st.is_set(SsfstsCtl::FCERR),
            st.is_set(SsfstsCtl::AEL),
            st.0,
        )
    }

    /// `intel_spi_read`: hardware sequencer reads of at most 64 bytes,
    /// never across a 4 KiB boundary.
    // linux: intel_spi_read()
    pub(crate) async fn read_cycles<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        mut addr: u32,
        buf: &mut [u8],
    ) -> Result<()> {
        // linux: WARN_ON_ONCE(ispi->atomic_preopcode)
        self.atomic_preop = None;
        let mut done = 0;
        while done < buf.len() {
            let n = block_len(addr, buf.len() - done);
            self.regs.write(FADDR, addr);
            self.hw_run(hal, addr, FCycle::Read, n, true).await?;
            self.read_fifo(&mut buf[done..done + n])?;
            done += n;
            addr = addr.wrapping_add(n as u32);
        }
        Ok(())
    }

    /// `intel_spi_write`: hardware sequencer writes, the FIFO loaded
    /// before each cycle starts.
    // linux: intel_spi_write()
    pub(crate) async fn write_cycles<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        mut addr: u32,
        data: &[u8],
    ) -> Result<()> {
        self.atomic_preop = None;
        let mut done = 0;
        while done < data.len() {
            let n = block_len(addr, data.len() - done);
            self.regs.write(FADDR, addr);
            self.write_fifo(&data[done..done + n]);
            self.hw_run(hal, addr, FCycle::Write, n, true).await?;
            done += n;
            addr = addr.wrapping_add(n as u32);
        }
        Ok(())
    }

    /// `intel_spi_erase`: one block, through the hardware cycle or (when
    /// `LVSCC`/`UVSCC` have no erase opcode) the software sequencer with
    /// the opcode.
    // linux: intel_spi_erase()
    async fn erase_cycle<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u32,
        opcode: u8,
        cycle: FCycle,
    ) -> Result<()> {
        self.regs.write(FADDR, addr);
        if self.detected.swseq_erase {
            return self
                .sw_cycle(hal, addr, opcode, 0, OPTYPE_WRITE_WITH_ADDR)
                .await;
        }
        self.atomic_preop = None;
        self.hw_run(hal, addr, cycle, 0, true).await
    }

    /// `intel_spi_read_reg`: a register read of 1..=64 bytes. On an
    /// unlocked software sequencer an operation with an address (RDSFDP)
    /// gets `OPTYPE_READ_WITH_ADDR`: Linux programs `OPTYPE_READ_NO_ADDR`
    /// for every register read, which sends RDSFDP without its address.
    // linux: intel_spi_read_reg()
    async fn read_reg<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        op: &MemOp,
        cycle: FCycle,
        addr: u32,
        buf: &mut [u8],
    ) -> Result<()> {
        let opcode = op.opcode;
        let optype = if op.addr_nbytes == 0 {
            OPTYPE_READ_NO_ADDR
        } else {
            OPTYPE_READ_WITH_ADDR
        };
        if buf.is_empty() || buf.len() > INTEL_SPI_FIFO_SZ {
            return Err(Invalid::Length(buf.len()).into());
        }
        self.regs.write(FADDR, addr);
        if self.detected.swseq_reg {
            self.sw_cycle(hal, addr, opcode, buf.len(), optype).await?;
        } else {
            self.hw_run(hal, addr, cycle, buf.len(), false).await?;
        }
        self.read_fifo(buf)
    }

    /// `intel_spi_write_reg`: WREN arms the next software cycle's atomic
    /// prefix (and is a no-op for the hardware sequencer, which sends its
    /// own), WRDI is a no-op, anything else is a register write of
    /// 1..=64 bytes.
    // linux: intel_spi_write_reg()
    async fn write_reg<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        opcode: u8,
        cycle: Option<FCycle>,
        addr: u32,
        data: &[u8],
    ) -> Result<()> {
        if opcode == SPINOR_OP_WREN {
            if !self.detected.swseq_reg {
                return Ok(());
            }
            let preop = self.regs.read16(self.sregs() + PREOP_OPTYPE);
            if preop_slot(preop, opcode).is_none() {
                if self.detected.locked {
                    return Err(Invalid::Preop(opcode).into());
                }
                self.regs
                    .write32(self.sregs() + PREOP_OPTYPE, u32::from(opcode));
            }
            self.atomic_preop = Some(opcode);
            return Ok(());
        }
        if opcode == SPINOR_OP_WRDI {
            return Ok(());
        }
        if data.is_empty() || data.len() > INTEL_SPI_FIFO_SZ {
            return Err(Invalid::Length(data.len()).into());
        }
        self.regs.write(FADDR, addr);
        self.write_fifo(data);
        if self.detected.swseq_reg {
            return self
                .sw_cycle(hal, addr, opcode, data.len(), OPTYPE_WRITE_NO_ADDR)
                .await;
        }
        let Some(cycle) = cycle else {
            return Err(Unsupported::Op(opcode).into());
        };
        self.hw_run(hal, addr, cycle, data.len(), false).await
    }

    /// `intel_spi_exec_mem_op` (after `intel_spi_supports_mem_op`, as the
    /// spi-mem core calls them): run `op` at flash address `addr` with
    /// `data` as its data phase.
    // linux: intel_spi_exec_mem_op(), intel_spi_supports_mem_op()
    pub async fn exec<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        op: MemOp,
        addr: u32,
        data: Data<'_>,
    ) -> Result<()> {
        let Some(row) = self.supports(&op) else {
            return Err(Unsupported::Op(op.opcode).into());
        };
        if data.dir() as u8 != op.dir as u8 {
            return Err(Invalid::DataPhase.into());
        }
        match (row.exec, data) {
            (Exec::ReadReg(c), Data::In(b)) => self.read_reg(hal, &op, c, addr, b).await,
            (Exec::WriteReg(c), Data::Out(b)) => self.write_reg(hal, op.opcode, c, addr, b).await,
            (Exec::WriteReg(c), Data::None) => self.write_reg(hal, op.opcode, c, addr, &[]).await,
            (Exec::Read, Data::In(b)) => self.read_cycles(hal, addr, b).await,
            (Exec::Write, Data::Out(b)) => self.write_cycles(hal, addr, b).await,
            (Exec::Erase(c), Data::None) => self.erase_cycle(hal, addr, op.opcode, c).await,
            _ => Err(Invalid::DataPhase.into()),
        }
    }
}
