//! The flash behind the controller, as Linux's spi-nor core drives it
//! through this controller's operations: identification and SFDP
//! (`spi_nor_scan`), the ready wait (`spi_nor_wait_till_ready`), and the
//! read, page-program and erase loops (`spi_nor_read`, `spi_nor_write`,
//! `spi_nor_erase`), each refusing what the partition protects.
//!
//! Addresses are linear over both components: the second chip starts at
//! the first one's size (`intel_spi_chip_addr`).

use hw::{Diag, Mmio, Sleep, lifecycle, log, wait};
use spi_nor::opcode::{
    SPINOR_OP_PP, SPINOR_OP_PP_4B, SPINOR_OP_RDID, SPINOR_OP_RDSFDP, SPINOR_OP_RDSR,
    SPINOR_OP_WREN, SR_WIP,
};
use spi_nor::proto::{HWCAPS_READ_MASK, Hwcaps, READ_PROTOS, select_read};
use spi_nor::sfdp::{self, Header, ParamHeader, SFDP_4BAIT_ID};
use spi_nor::{EraseType, Params};

use crate::ctrl::{Controller, Flash, State};
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::regs::INTEL_SPI_FIFO_SZ;
use crate::seq::Data;
use crate::wire::ops::{Dir, MemOp};

/// Parameter headers read after the SFDP header (the BFPT revisions and
/// the 4BAIT are always among the first few).
pub const MAX_PARAM_HEADERS: usize = 8;

/// The largest BFPT read (`BFPT_DWORD_MAX` dwords).
const BFPT_BYTES: usize = sfdp::BFPT_DWORD_MAX * 4;

impl<M: Mmio> Controller<M> {
    /// Address bytes the spi-nor core would put on the bus.
    fn addr_nbytes(&self) -> u8 {
        match self.detected.flash {
            Some(f) if f.params.addr_nbytes == 4 || f.params.size > 16 << 20 => 4,
            _ => 3,
        }
    }

    /// Read SFDP bytes (RDSFDP register reads of at most 64 bytes).
    pub async fn read_sfdp<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        mut addr: u32,
        buf: &mut [u8],
    ) -> Result<()> {
        let op = MemOp::new(SPINOR_OP_RDSFDP, 3, Dir::In);
        for chunk in buf.chunks_mut(INTEL_SPI_FIFO_SZ) {
            let n = chunk.len() as u32;
            self.exec(hal, op, addr, Data::In(chunk)).await?;
            addr += n;
        }
        Ok(())
    }

    /// RDSR: status register 1.
    pub async fn read_status<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<u8> {
        let mut sr = [0u8; 1];
        self.exec(
            hal,
            MemOp::new(SPINOR_OP_RDSR, 0, Dir::In),
            0,
            Data::In(&mut sr),
        )
        .await?;
        Ok(sr[0])
    }

    /// `spi_nor_wait_till_ready`: poll RDSR until `WIP` clears, under
    /// [`Timeouts::ready`](crate::Timeouts).
    // linux: spi_nor_wait_till_ready(), spi_nor_sr_ready()
    pub async fn wait_ready<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let mut w = wait::Paced::start(hal, Wait::FlashReady, self.cfg.timeouts.ready);
        loop {
            let sr = self.read_status(hal).await?;
            if sr & SR_WIP == 0 {
                w.ready(sr);
                return Ok(());
            }
            w.not_yet(sr).await?;
        }
    }

    /// `spi_nor_write_enable`: WREN (for the software sequencer, the
    /// atomic prefix of the next cycle).
    async fn write_enable<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.exec(hal, MemOp::new(SPINOR_OP_WREN, 0, Dir::None), 0, Data::None)
            .await
    }

    /// The spi-nor core's scan through this controller: RDID, the SFDP
    /// header, the latest BFPT and the 4BAIT; the erase types the
    /// controller cannot issue masked out; the uniform erase and the read
    /// command chosen. Manufacturer tables and fixups are not applied; a
    /// flash without SFDP is refused.
    // linux: spi_nor_scan(), spi_nor_parse_sfdp(), spi_nor_select_read(), spi_nor_select_erase()
    pub async fn probe_flash<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<Flash> {
        let mut id = [0u8; 3];
        self.exec(
            hal,
            MemOp::new(SPINOR_OP_RDID, 0, Dir::In),
            0,
            Data::In(&mut id),
        )
        .await?;
        let mut h = [0u8; sfdp::HEADER_LEN];
        self.read_sfdp(hal, 0, &mut h).await?;
        let header = Header::decode(&h).map_err(Unsupported::Sfdp)?;
        let nph = usize::from(header.nph).min(MAX_PARAM_HEADERS);
        let mut ph = [0u8; MAX_PARAM_HEADERS * sfdp::PARAM_HEADER_LEN];
        let ph = &mut ph[..nph * sfdp::PARAM_HEADER_LEN];
        self.read_sfdp(hal, sfdp::HEADER_LEN as u32, ph).await?;
        let bfpt_h = sfdp::select_bfpt(header.bfpt, sfdp::param_headers(ph));
        let mut b = [0u8; BFPT_BYTES];
        let n = bfpt_h.len_bytes().min(BFPT_BYTES);
        self.read_sfdp(hal, bfpt_h.pointer, &mut b[..n]).await?;
        let mut params =
            sfdp::parse_bfpt(&bfpt_h, &sfdp::dwords(&b[..n])).map_err(Unsupported::Sfdp)?;
        for t in sfdp::param_headers(ph).filter(|t| t.id == SFDP_4BAIT_ID) {
            self.apply_4bait(hal, &mut params, &t).await?;
        }
        let flash = self.choose(id, params)?;
        self.detected.flash = Some(flash);
        lifecycle::enter(hal, &mut self.state, State::Ready);
        Ok(flash)
    }

    /// `spi_nor_parse_4bait`, rolled back on failure like every optional
    /// table.
    async fn apply_4bait<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        params: &mut Params,
        t: &ParamHeader,
    ) -> Result<()> {
        let mut d = [0u8; 8];
        self.read_sfdp(hal, t.pointer, &mut d).await?;
        let d: [u32; 2] = sfdp::dwords(&d);
        let saved = *params;
        if sfdp::apply_4bait(params, t, d[0], d[1]).is_err() {
            log!(
                hal,
                Warn,
                "Failed to parse optional parameter table: {:04x}",
                t.id
            );
            *params = saved;
        }
        Ok(())
    }

    /// The controller's side of `spi_nor_setup`: which reads it can carry
    /// (`spi_nor_spimem_adjust_hwcaps`), which erases
    /// (`intel_spi_supports_mem_op` on each erase opcode; Linux finds an
    /// unsupported one only when it erases), and the uniform erase.
    fn choose(&self, id: [u8; 3], mut params: Params) -> Result<Flash> {
        let nbytes = if params.addr_nbytes == 4 || params.size > 16 << 20 {
            4
        } else {
            3
        };
        let mut shared = 0u32;
        for bit in 0..16u32 {
            if params.hwcaps.0 & (1 << bit) == 0 {
                continue;
            }
            let Some(r) = params.read(bit) else { continue };
            let proto = READ_PROTOS[bit as usize];
            let op = MemOp {
                cmd_buswidth: proto.cmd,
                dtr: proto.dtr,
                ..MemOp::new(r.opcode, nbytes, Dir::In).data_width(proto.data)
            };
            if self.supports(&op).is_some() {
                shared |= 1 << bit;
            }
        }
        let read = select_read(Hwcaps(shared & HWCAPS_READ_MASK))
            .and_then(|b| params.read(b))
            .ok_or(Error::Unsupported(Unsupported::Op(0)))?;
        params.erase.retain(|t| {
            self.supports(&MemOp::new(t.opcode, nbytes, Dir::None))
                .is_some()
        });
        let erase = params.erase.select_uniform(self.cfg.use_4k_sectors);
        if erase.is_none() && params.erase.largest().is_none() {
            return Err(Unsupported::NoEraseType.into());
        }
        Ok(Flash {
            id,
            params,
            erase,
            read,
        })
    }

    fn flash(&self) -> Result<Flash> {
        self.detected.flash.ok_or(Error::Invalid(Invalid::NoFlash))
    }

    fn check_range(&self, addr: u64, len: u64) -> Result<()> {
        let size = self.flash_size().ok_or(Error::Invalid(Invalid::NoFlash))?;
        if addr.checked_add(len).is_none_or(|e| e > size) {
            return Err(Invalid::OutOfRange { addr, len }.into());
        }
        Ok(())
    }

    /// `spi_nor_read`: `buf.len()` bytes at `addr`, through the hardware
    /// sequencer (the read operation's `intel_spi_read`).
    // linux: spi_nor_read() -> spi_nor_read_data() -> intel_spi_dirmap_read()
    pub async fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u64,
        buf: &mut [u8],
    ) -> Result<()> {
        self.check_range(addr, buf.len() as u64)?;
        self.read_cycles(hal, addr as u32, buf).await
    }

    /// `spi_nor_write`: page by page, each a write enable, a page program
    /// and a ready wait. Refused outside the writable partition.
    // linux: spi_nor_write()
    pub async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u64,
        data: &[u8],
    ) -> Result<()> {
        let flash = self.flash()?;
        self.check_range(addr, data.len() as u64)?;
        if !self.may_write(addr, data.len() as u64) {
            return Err(Invalid::WriteProtected { addr }.into());
        }
        let page = u64::from(flash.params.page_size.max(1));
        let nbytes = self.addr_nbytes();
        let opcode = if flash.params.four_byte_opcodes {
            SPINOR_OP_PP_4B
        } else {
            SPINOR_OP_PP
        };
        let op = MemOp::new(opcode, nbytes, Dir::Out);
        let mut done = 0usize;
        while done < data.len() {
            let a = addr + done as u64;
            let n = ((page - (a & (page - 1))) as usize).min(data.len() - done);
            self.write_enable(hal).await?;
            self.exec(hal, op, a as u32, Data::Out(&data[done..done + n]))
                .await?;
            self.wait_ready(hal).await?;
            done += n;
        }
        Ok(())
    }

    /// `spi_nor_erase`: the erase plan for `len` bytes at `addr` (checked
    /// whole first, as Linux builds its command list before erasing),
    /// then per block a write enable, the erase and a ready wait. Refused
    /// outside the writable partition.
    // linux: spi_nor_erase(), spi_nor_erase_multi_sectors()
    pub async fn erase<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: u64,
        len: u64,
    ) -> Result<()> {
        let flash = self.flash()?;
        self.check_range(addr, len)?;
        if !self.may_write(addr, len) {
            return Err(Invalid::WriteProtected { addr }.into());
        }
        let map = flash.params.erase;
        let plan = map.plan(addr, len);
        plan.check().map_err(Invalid::Erase)?;
        let nbytes = self.addr_nbytes();
        for step in plan {
            let step = step.map_err(Invalid::Erase)?;
            self.write_enable(hal).await?;
            self.exec(
                hal,
                MemOp::new(step.opcode, nbytes, Dir::None),
                step.addr as u32,
                Data::None,
            )
            .await?;
            self.wait_ready(hal).await?;
        }
        Ok(())
    }

    /// The erase types left after the controller's restriction.
    #[must_use]
    pub fn erase_types(&self) -> Option<[EraseType; 4]> {
        self.detected.flash.map(|f| f.params.erase.types)
    }
}
