//! The NIC before 22000: a ROM that takes the firmware section by section
//! through the FH service channel (with the 8000/9000 secure-boot
//! handshake), RX DMA and TX scheduler the host configures, gen1 TFDs and
//! byte-count tables, firmware paging.
//!
//! Every order the Linux transport keeps is checked; a host that breaks
//! one gets nothing (no completion, no boot, no response) and the
//! refusal is recorded in [`Stats::violations`](crate::Stats::violations).

use hw::BusAddr;
use iwlwifi::regs::{
    FH_KW_MEM_ADDR_REG, FH_MEM_RCSR_CHNL0_CONFIG_REG, FH_RSCSR_CHNL0_RBDCB_BASE_REG,
    FH_RSCSR_CHNL0_STTS_WPTR_REG, FH_RSCSR_CHNL0_WPTR, FH_SRVC_CHNL_SRAM_ADDR_REG,
    FH_TCSR_CHNL_TX_BUF_STS_REG, FH_TCSR_CHNL_TX_CONFIG_REG, FH_TFDIB_CTRL0_REG,
    FH_TFDIB_CTRL1_REG, FH_UCODE_LOAD_STATUS, RFH_Q0_FRBDCB_WIDX_TRG, fh_mem_cbbc_queue, prph,
};
use iwlwifi::wire::cmd::{CmdId, group, op};
use iwlwifi::wire::tlv::Part;
use sim::Ctx;

use crate::{Boot, Gen, IwlModel, ModelConfig, SyntheticFw, TxQ, synthetic_firmware};

/// Where the firmware puts the scheduler's context in device memory.
const SCD_SRAM: u32 = 0x0080_8000;
/// What the context area holds before the host clears it.
const SCD_GARBAGE: u32 = 0xDEAD_BEEF;
/// The service channel's registers, in the order of their bit in
/// `Loader::written`.
const SRVC: [usize; 4] = [
    FH_SRVC_CHNL_SRAM_ADDR_REG.offset,
    FH_TFDIB_CTRL0_REG.offset + 9 * 8,
    FH_TFDIB_CTRL1_REG.offset + 9 * 8,
    FH_TCSR_CHNL_TX_BUF_STS_REG.offset + 9 * 0x20,
];
const SRVC_CONFIG: usize = FH_TCSR_CHNL_TX_CONFIG_REG.offset + 9 * 0x20;

/// The ROM's view of a section load in progress.
#[derive(Debug, Clone, Default)]
pub(crate) struct Loader {
    released: bool,
    paused: bool,
    written: u8,
    chunks: Vec<(u32, Vec<u8>)>,
    pub(crate) status: u32,
    cpu1_done: bool,
    failed: bool,
}

impl Loader {
    pub(crate) fn any_loaded(&self) -> bool {
        !self.chunks.is_empty()
    }
}

impl Gen {
    /// The 8000/9000 secure-boot handshake.
    const fn secure(self) -> bool {
        matches!(self, Gen::G8000 | Gen::G9000)
    }
}

impl IwlModel {
    fn reg(&self, o: usize) -> u32 {
        self.plain.get(&o).copied().unwrap_or(0)
    }
    /// The periphery address as the window decodes it (20 bits before
    /// AX210).
    fn pa(&self, a: u32) -> u32 {
        a & self.cfg.generation.prph_mask()
    }
    fn prph_at(&self, a: u32) -> u32 {
        self.prph.get(&self.pa(a)).copied().unwrap_or(0)
    }
    fn prph64(&self, a: u32) -> u64 {
        u64::from(self.prph_at(a)) | (u64::from(self.prph_at(a + 4)) << 32)
    }
    fn mac_access(&self) -> bool {
        self.owned() && self.active() && self.gp_cntrl & (1 << 3) != 0
    }
    fn refuse(&mut self, e: &'static str) {
        self.stats.violations.push(e);
        self.stats.boot_error = Some(e);
        self.ld.failed = true;
    }
    fn reset_rx(&mut self) {
        self.rx_fw_read = 0;
        self.rx_host_write = 0;
        self.rx_used_write = 0;
    }

    /// A periphery write only the gen1 parts react to; `true` when
    /// consumed.
    pub(crate) fn gen1_prph_write(&mut self, _cx: &mut Ctx, addr: u32, v: u32) -> bool {
        let g = self.cfg.generation;
        if addr == self.pa(prph::RELEASE_CPU_RESET) && g.secure() {
            self.ld.released = v & prph::RELEASE_CPU_RESET_BIT != 0;
            self.ld.status = 0;
            self.ld.cpu1_done = false;
            self.ld.chunks.clear();
            self.ld.failed = false;
            return true;
        }
        if addr == self.pa(prph::RFH_RXF_DMA_CFG) && g == Gen::G9000 && v == 0 {
            self.reset_rx();
        }
        false
    }

    /// A write to the FH register block (`0x1000..0x2000`), already stored.
    pub(crate) fn fh_write(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        let g = self.cfg.generation;
        if let Some(i) = SRVC.iter().position(|r| *r == o) {
            self.ld.written |= 1 << i;
        } else if o == SRVC_CONFIG {
            if v == 0 {
                self.ld.paused = true;
                self.ld.written = 0;
            } else {
                self.srvc_dma(cx, v);
            }
        } else if o == FH_UCODE_LOAD_STATUS.offset {
            self.load_status(cx, v);
        } else if o == FH_MEM_RCSR_CHNL0_CONFIG_REG.offset && g.legacy_rx() {
            if v == 0 {
                self.reset_rx();
            } else if self.reg(FH_RSCSR_CHNL0_RBDCB_BASE_REG.offset) == 0
                || self.reg(FH_RSCSR_CHNL0_STTS_WPTR_REG.offset) == 0
            {
                self.stats
                    .violations
                    .push("RX DMA enabled before its ring and status addresses");
            }
        } else if o == FH_RSCSR_CHNL0_WPTR.offset && g.legacy_rx() {
            if v != 0 && self.reg(FH_MEM_RCSR_CHNL0_CONFIG_REG.offset) & (1 << 31) == 0 {
                self.stats
                    .violations
                    .push("RX write index before the RX DMA is configured");
                return;
            }
            self.rx_host_write = v & 0xfff;
            self.drain_rx(cx);
            self.fw_after_restock(cx);
        } else if o == RFH_Q0_FRBDCB_WIDX_TRG.offset && g == Gen::G9000 {
            if v != 0
                && (self.prph_at(prph::RFH_RXF_DMA_CFG) & (1 << 31) == 0
                    || self.prph_at(prph::RFH_RXF_RXQ_ACTIVE) != 0x0001_0001)
            {
                self.stats
                    .violations
                    .push("RX write index before the RFH is configured");
                return;
            }
            self.rx_host_write = v;
            self.drain_rx(cx);
            self.fw_after_restock(cx);
        }
    }

    /// The service channel enabled: move the chunk into device memory and
    /// raise `FH_TX` / `D2S_CH0`, if the host set it up as Linux does.
    fn srvc_dma(&mut self, cx: &mut Ctx, v: u32) {
        let g = self.cfg.generation;
        let dst = self.reg(SRVC[0]);
        let ext = (prph::IWL_FW_MEM_EXTENDED_START..=prph::IWL_FW_MEM_EXTENDED_END).contains(&dst);
        let err = if !self.mac_access() {
            Some("service channel enabled without NIC access")
        } else if !self.ld.paused {
            Some("service channel enabled without a pause")
        } else if self.ld.written != 0xf {
            Some("service channel enabled before its address, length and status")
        } else if self.reg(SRVC[3]) != (1 << 20) | (1 << 12) | 3 {
            Some("service channel buffer status not TFDB_VALID, one TB")
        } else if v != 0x8000_0000 | 0x0010_0000 {
            Some("service channel config not ENABLE | ENDTFD")
        } else if g.secure() && !self.ld.released {
            Some("a section pushed before RELEASE_CPU_RESET")
        } else if ext && self.prph_at(prph::LMPM_CHICK) & prph::LMPM_CHICK_EXTENDED_ADDR_SPACE == 0
        {
            Some("an extended-address section without LMPM_CHICK")
        } else {
            None
        };
        if let Some(e) = err {
            self.refuse(e);
            return;
        }
        self.ld.paused = false;
        let c1 = self.reg(SRVC[2]);
        let addr = u64::from(self.reg(SRVC[1])) | (u64::from(c1 >> 28) << 32);
        let mut b = vec![0u8; (c1 & 0x0fff_ffff) as usize];
        cx.read(BusAddr(addr), &mut b);
        self.ld.chunks.push((dst, b));
        self.stats.chunks += 1;
        self.raise(1 << 27, 0, 1 << 16);
        self.ict_write(cx, 1 << 27);
    }

    /// The image being loaded: the op mode's initialization image where it
    /// is that one.
    fn image(&self) -> &[(Part, u32, Vec<u8>)] {
        match &self.cfg.op_mode {
            Some(m) if self.brain.init => &m.init,
            _ => &self.cfg.sections,
        }
    }

    /// Are `part`'s sections all in device memory, intact?
    fn check_loaded(&self, part: Part) -> Result<(), &'static str> {
        for (_, off, body) in self.image().iter().filter(|s| s.0 == part) {
            let mut got = vec![0u8; body.len()];
            let mut covered = 0;
            for (dst, data) in &self.ld.chunks {
                if *dst >= *off && (*dst - *off) as usize + data.len() <= body.len() {
                    let at = (*dst - *off) as usize;
                    got[at..at + data.len()].copy_from_slice(data);
                    covered += data.len();
                }
            }
            if covered != body.len() {
                return Err("a section missing from device memory");
            }
            if &got != body {
                return Err("section contents differ");
            }
        }
        Ok(())
    }

    fn count(&self, part: Part) -> u32 {
        self.image().iter().filter(|s| s.0 == part).count() as u32
    }

    /// `FH_UCODE_LOAD_STATUS` (8000, 9000): one more bit per section, then
    /// `0xFFFF` when CPU1 is in and `0xFFFFFFFF` when CPU2 is.
    fn load_status(&mut self, cx: &mut Ctx, v: u32) {
        let g = self.cfg.generation;
        if !g.secure() {
            self.refuse("FH_UCODE_LOAD_STATUS on a 7000");
            return;
        }
        if !self.mac_access() {
            self.refuse("FH_UCODE_LOAD_STATUS without NIC access");
            return;
        }
        if self.ld.failed {
            return;
        }
        let old = self.ld.status;
        let mask = |n: u32| (1u32 << n) - 1;
        if v == 0xFFFF && !self.ld.cpu1_done {
            self.brain.init = self.cfg.op_mode.is_some();
            self.brain.init &=
                old == mask(self.count(Part::Lmac)) && self.check_loaded(Part::Lmac).is_ok();
            if old != mask(self.count(Part::Lmac)) {
                self.refuse("CPU1 done with the wrong sections reported");
                return;
            }
            if let Err(e) = self.check_loaded(Part::Lmac) {
                self.refuse(e);
                return;
            }
            self.ld.cpu1_done = true;
            self.ld.status = v;
        } else if v == 0xFFFF_FFFF {
            if !self.ld.cpu1_done || old != 0xFFFF | (mask(self.count(Part::Umac)) << 16) {
                self.refuse("CPU2 done with the wrong sections reported");
                return;
            }
            if let Err(e) = self.check_loaded(Part::Umac) {
                self.refuse(e);
                return;
            }
            self.ld.status = v;
            self.release_cpu(cx);
        } else {
            let shift = if self.ld.cpu1_done { 16 } else { 0 };
            let next = (((old >> shift) & 0xFFFF) << 1) | 1;
            if v != old | (next << shift) {
                self.refuse("FH_UCODE_LOAD_STATUS out of order");
                return;
            }
            self.ld.status = v;
        }
    }

    /// The CPU leaves reset: the 7000's `CSR_RESET = 0`, or the secure
    /// loader's last status bit.
    pub(crate) fn release_cpu(&mut self, cx: &mut Ctx) {
        if self.ld.failed {
            return;
        }
        if self.cfg.generation == Gen::G7000 {
            let r = self.check_loaded(Part::Lmac).and_then(|()| {
                if self.count(Part::Umac) == 0 {
                    return Ok(());
                }
                if self.prph_at(prph::LMPM_SECURE_UCODE_LOAD_CPU2_HDR_ADDR)
                    != prph::LMPM_SECURE_CPU2_HDR_MEM_SPACE
                {
                    return Err("CPU2 loaded without its header address");
                }
                self.check_loaded(Part::Umac)
            });
            if let Err(e) = r {
                self.refuse(e);
                return;
            }
        }
        self.start_cpu(cx);
        if self.boot.is_some() {
            // The firmware publishes its scheduler context, uncleared.
            let a = self.pa(prph::SCD_SRAM_BASE_ADDR);
            self.prph.insert(a, SCD_SRAM);
            for a in (SCD_SRAM + prph::SCD_CONTEXT_MEM_LOWER_BOUND..SCD_SRAM + 0x81c).step_by(4) {
                self.sram.insert(a, SCD_GARBAGE);
            }
        }
    }

    /// The rings the host configured, as the firmware finds them.
    pub(crate) fn boot_gen1(&self) -> Result<Boot, &'static str> {
        let g = self.cfg.generation;
        if self.reg(FH_KW_MEM_ADDR_REG.offset) == 0 {
            return Err("no keep-warm buffer");
        }
        if self.cmdq_ring() == 0 {
            return Err("no command queue TFD ring");
        }
        let (free, used, status, size) = if g.legacy_rx() {
            let c = self.reg(FH_MEM_RCSR_CHNL0_CONFIG_REG.offset);
            if c & (1 << 31) == 0 {
                return Err("RX DMA off");
            }
            (
                u64::from(self.reg(FH_RSCSR_CHNL0_RBDCB_BASE_REG.offset)) << 8,
                0,
                u64::from(self.reg(FH_RSCSR_CHNL0_STTS_WPTR_REG.offset)) << 4,
                1 << ((c >> 20) & 0xf),
            )
        } else {
            let c = self.prph_at(prph::RFH_RXF_DMA_CFG);
            if c & (1 << 31) == 0 || self.prph_at(prph::RFH_RXF_RXQ_ACTIVE) != 0x0001_0001 {
                return Err("RFH off");
            }
            (
                self.prph64(prph::RFH_Q0_FRBDCB_BA_LSB),
                self.prph64(prph::RFH_Q0_URBDCB_BA_LSB),
                self.prph64(prph::RFH_Q0_URBD_STTS_WPTR_LSB),
                1 << ((c >> 20) & 0xf),
            )
        };
        Ok(Boot {
            free,
            used,
            status,
            rxq_size: size,
            cmdq: self.cmdq_ring(),
            cmdq_size: 256,
        })
    }

    /// The command queue's TFD ring (`FH_MEM_CBBC_QUEUE(0)`).
    pub(crate) fn cmdq_ring(&self) -> u64 {
        fh_mem_cbbc_queue(0).map_or(0, |r| u64::from(self.reg(r.offset)) << 8)
    }

    /// Will the scheduler serve queue `q`?
    pub(crate) fn scd_ready(&self, q: u16) -> Result<(), &'static str> {
        let st = self.prph_at(prph::scd_queue_status_bits(u32::from(q)));
        if st & (1 << prph::SCD_QUEUE_STTS_REG_POS_ACTIVE) == 0 {
            return Err("queue not active in the scheduler");
        }
        if self.prph_at(prph::SCD_TXFACT) == 0 {
            return Err("TX FIFOs off");
        }
        if self.prph_at(prph::SCD_DRAM_BASE_ADDR) == 0 {
            return Err("no byte-count tables");
        }
        let fifo = (st & 7) as usize;
        if self.reg(FH_TCSR_CHNL_TX_CONFIG_REG.offset + fifo * 0x20) & (1 << 31) == 0 {
            return Err("the queue's TX DMA channel is off");
        }
        if q == 0 {
            if fifo != 7 {
                return Err("command queue not on the command FIFO");
            }
            if self.prph_at(prph::SCD_EN_CTRL) & 1 == 0 {
                return Err("scheduler not enabled for the command queue");
            }
            let base = self.prph_at(prph::SCD_SRAM_BASE_ADDR);
            let ctx = base + prph::scd_context_queue_offset(0);
            if self.sram.get(&(ctx + 4)).copied() != Some(0x0040_0040) {
                return Err("command queue window and frame limit not set");
            }
            if (base + prph::SCD_CONTEXT_MEM_LOWER_BOUND..base + 0x81c)
                .step_by(4)
                .any(|a| self.sram.get(&a) == Some(&SCD_GARBAGE))
            {
                return Err("scheduler context not cleared");
            }
        }
        Ok(())
    }

    /// The firmware's answer to the gen1-specific commands.
    pub(crate) fn gen1_command(&mut self, cx: &mut Ctx, id: CmdId, payload: &[u8]) -> Vec<u8> {
        if id.group == group::LEGACY && id.opcode == op::SCD_QUEUE_CFG {
            return self.scd_queue_cfg(payload);
        }
        if id.group == group::LONG && id.opcode == 0x4f {
            self.paging(cx, payload);
        }
        self.op_command(cx, id, payload)
            .unwrap_or_else(|| vec![0; 4])
    }

    /// `SCD_QUEUE_CFG` (`struct iwl_scd_txq_cfg_cmd`): the scheduler takes
    /// the hardware queue whose TFD ring and write pointer the host set.
    fn scd_queue_cfg(&mut self, p: &[u8]) -> Vec<u8> {
        if p.len() != 12 {
            self.stats
                .violations
                .push("SCD_QUEUE_CFG of the wrong size");
            return vec![0; 4];
        }
        let (sta, tid, q, action, fifo) = (p[1], p[2], u16::from(p[3]), p[4], p[6]);
        let ssn = u16::from_le_bytes([p[8], p[9]]);
        if action == 1 {
            let ring = fh_mem_cbbc_queue(q).map_or(0, |r| u64::from(self.reg(r.offset)) << 8);
            if q == 0 || q >= 31 {
                self.stats
                    .violations
                    .push("SCD_QUEUE_CFG for a reserved queue");
            } else if ring == 0 {
                self.stats
                    .violations
                    .push("SCD_QUEUE_CFG for a queue without a TFD ring");
            } else if self.wrptrs.get(&q) != Some(&u32::from(ssn & 0xff)) {
                self.stats
                    .violations
                    .push("SCD_QUEUE_CFG with the write pointer not at the SSN");
            } else {
                self.txqs.insert(
                    q,
                    TxQ {
                        tfdq: ring,
                        size: 256,
                        read: u32::from(ssn & 0xff),
                    },
                );
                let a = self.pa(prph::scd_queue_status_bits(u32::from(q)));
                self.prph.insert(
                    a,
                    (1 << prph::SCD_QUEUE_STTS_REG_POS_ACTIVE) | u32::from(fifo & 7),
                );
                self.stats.scd_queues.push(q);
            }
        } else {
            self.txqs.remove(&q);
            self.stats.scd_queues.retain(|k| *k != q);
        }
        vec![0, sta, tid, q as u8]
    }

    /// `FW_PAGING_BLOCK_CMD`: the CSS and paging image must be in the
    /// blocks it names.
    fn paging(&mut self, cx: &mut Ctx, p: &[u8]) {
        let le = |o: usize| u32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]]);
        let paging: Vec<&Vec<u8>> = self
            .cfg
            .sections
            .iter()
            .filter(|s| s.0 == Part::Paging)
            .map(|s| &s.2)
            .collect();
        if p.len() != 144 || paging.len() != 2 {
            self.stats.violations.push("FW_PAGING_BLOCK_CMD unexpected");
            return;
        }
        let (flags, size, n) = (le(0), le(4), le(8));
        let (css, img) = (paging[0], paging[1]);
        let last = flags & 0xff;
        let ok = flags & 0x300 == 0x300
            && size == 15
            && (1..=32).contains(&n)
            && img.len() == (n as usize - 1) * 32768 + last as usize * 4096
            && {
                let mut b = vec![0u8; css.len()];
                cx.read(BusAddr(u64::from(le(12)) << 12), &mut b);
                &b == css
            }
            && (1..=n as usize).all(|i| {
                let from = (i - 1) * 32768;
                let len = (img.len() - from).min(32768);
                let mut b = vec![0u8; len];
                cx.read(BusAddr(u64::from(le(12 + 4 * i)) << 12), &mut b);
                b == img[from..from + len]
            });
        if ok {
            self.stats.paging_blocks = Some(n);
        } else {
            self.stats
                .violations
                .push("paging blocks differ from the image");
        }
    }

    /// A gen1 frame as the scheduler sees it: the byte-count entry (and its
    /// mirror) must hold the frame's dwords with the station, and the TX
    /// command must point at its scratch area in the first TB.
    pub(crate) fn check_tx_gen1(
        &self,
        cx: &Ctx,
        qid: u16,
        ptr: u32,
        ring: u64,
        cmd: &[u8],
    ) -> Result<(), &'static str> {
        let tx = &cmd[4..];
        if tx.len() < 56 {
            return Err("TX command shorter than iwl_tx_cmd_v6");
        }
        let len = u32::from(u16::from_le_bytes([tx[0], tx[1]]));
        let extra = match tx[17] & 7 {
            1 | 2 => 8,
            3 => 4,
            _ => 0,
        };
        let want = ((len + 8 + extra).div_ceil(4) as u16) | (u16::from(tx[16]) << 12);
        let tbl = (u64::from(self.prph_at(prph::SCD_DRAM_BASE_ADDR)) << 10) + u64::from(qid) * 640;
        let rd = |i: u32| {
            let mut b = [0u8; 2];
            cx.read(BusAddr(tbl + u64::from(i) * 2), &mut b);
            u16::from_le_bytes(b)
        };
        if rd(ptr) != want {
            return Err("byte-count entry wrong");
        }
        if ptr < 64 && rd(256 + ptr) != want {
            return Err("byte-count mirror wrong");
        }
        let mut t = [0u8; 10];
        cx.read(BusAddr(ring + u64::from(ptr) * 128), &mut t);
        let tb0 =
            u64::from(u32::from_le_bytes([t[4], t[5], t[6], t[7]])) | (u64::from(t[8] & 0xf) << 32);
        let scratch = u64::from(u32::from_le_bytes([tx[44], tx[45], tx[46], tx[47]]))
            | (u64::from(tx[48] & 0xf) << 32);
        if scratch != tb0 + 12 {
            return Err("TX command scratch pointer not in the first TB");
        }
        Ok(())
    }
}

/// The synthetic firmware for `cfg`'s generation: [`synthetic_firmware`]
/// from 22000 on; before, files laid out as Linux's are:
///
/// * 7000: one CPU, three sections (one in the extended address space);
/// * 8000: CPU1 (with a section of 140 000 bytes, two service-channel
///   chunks) and CPU2;
/// * 9000: CPU1, CPU2, and a paging CSS + 9-page paging image.
#[must_use]
pub fn firmware_for(cfg: &ModelConfig) -> SyntheticFw {
    use iwlwifi::wire::tlv::{
        CPU1_CPU2_SEPARATOR_SECTION, PAGING_SEPARATOR_SECTION, ty, write_file,
    };
    let g = cfg.generation;
    if !g.gen1() {
        return synthetic_firmware(cfg.alive_v8);
    }
    let pattern = |seed: u8, len: usize| -> Vec<u8> {
        (0..len)
            .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed) ^ (i >> 8) as u8)
            .collect()
    };
    let dual = g != Gen::G7000;
    let paged = g == Gen::G9000 || cfg.op_mode.is_some();
    let mut sections: Vec<(Part, u32, Vec<u8>)> = vec![
        (
            Part::Lmac,
            0x0000_0000,
            pattern(1, if g == Gen::G8000 { 140_000 } else { 3000 }),
        ),
        (Part::Lmac, 0x0004_1000, pattern(2, 2000)),
        (Part::Lmac, 0x0080_0000, pattern(3, 100)),
    ];
    if dual {
        sections.push((Part::Umac, 0x0040_0000, pattern(4, 5000)));
    }
    if paged {
        sections.push((Part::Paging, 0xAA00_0000, pattern(5, 256)));
        sections.push((Part::Paging, 0xAA00_1000, pattern(6, 9 * 4096)));
    }
    let sec = |offset: u32, body: &[u8]| -> Vec<u8> {
        let mut v = offset.to_le_bytes().to_vec();
        v.extend_from_slice(body);
        v
    };
    let image = |sections: &[(Part, u32, Vec<u8>)]| {
        let mut secs = Vec::new();
        let mut last = Part::Lmac;
        for (p, off, body) in sections {
            if *p != last {
                let s = if *p == Part::Umac {
                    CPU1_CPU2_SEPARATOR_SECTION
                } else {
                    PAGING_SEPARATOR_SECTION
                };
                secs.push(sec(s, &[]));
                last = *p;
            }
            secs.push(sec(*off, body));
        }
        secs
    };
    let secs = image(&sections);
    let mut tlvs: Vec<(u32, &[u8])> = secs.iter().map(|s| (ty::SEC_RT, s.as_slice())).collect();
    let init = if cfg.op_mode.is_some() {
        vec![
            (Part::Lmac, 0, pattern(7, 4000)),
            (Part::Lmac, 0x0004_1000, pattern(9, 500)),
            (Part::Lmac, 0x0080_0000, pattern(10, 60)),
            (Part::Umac, 0x0040_0000, pattern(8, 900)),
        ]
    } else {
        Vec::new()
    };
    let init_secs = image(&init);
    tlvs.extend(init_secs.iter().map(|s| (ty::SEC_INIT, s.as_slice())));
    let words = op_mode_words();
    if cfg.op_mode.is_some() {
        tlvs.extend(words.iter().map(|(t, b)| (*t, b.as_slice())));
    }
    let cpus = [2u8, 0, 0, 0];
    if dual {
        tlvs.push((ty::NUM_OF_CPU, &cpus));
    }
    let paging_size = (9u32 * 4096).to_le_bytes();
    if paged {
        tlvs.push((ty::PAGING, &paging_size));
    }
    let mut file = vec![0u8; 512 * 1024];
    let n = write_file(&mut file, 0x2200_0000, 12, &tlvs).unwrap_or(0);
    file.truncate(n);
    SyntheticFw {
        file,
        sections,
        iml: Vec::new(),
        init,
    }
}

/// What the file of an 8265 says of its firmware beyond the images: the
/// radio's configuration, the calibrations, and the bits Intel's own
/// `iwlwifi-8265-36.ucode` has set among those the op mode looks at.
fn op_mode_words() -> Vec<(u32, Vec<u8>)> {
    use iwlwifi::wire::tlv::ty;
    let bits = |ty: u32, list: &[u32]| {
        (0..3u32)
            .map(|w| {
                let v = list
                    .iter()
                    .filter(|b| **b / 32 == w)
                    .fold(0u32, |m, b| m | 1 << (b % 32));
                (ty, [w.to_le_bytes(), v.to_le_bytes()].concat())
            })
            .collect::<Vec<_>>()
    };
    let mut v = vec![
        (ty::PHY_SKU, 0x0033_0018u32.to_le_bytes().to_vec()),
        (ty::N_SCAN_CHANNELS, vec![52, 0, 0, 0]),
        (ty::FLAGS, (1u32 << 25).to_le_bytes().to_vec()),
    ];
    for (image, flow, event) in [(0u32, 0x088e_10dbu32, 0x0b02_909bu32), (1, 0x1b8e_00db, 0)] {
        v.push((
            ty::DEF_CALIB,
            [image, flow, event]
                .iter()
                .flat_map(|w| w.to_le_bytes())
                .collect(),
        ));
    }
    v.extend(bits(ty::API_CHANGES_SET, &[9, 30, 32, 35, 38]));
    v.extend(bits(ty::ENABLED_CAPABILITIES, &[1, 2, 8, 12, 67, 75, 76]));
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::{Device, Width};

    fn w(m: &mut IwlModel, cx: &mut Ctx, o: usize, v: u32) {
        m.mmio_write(cx, o, Width::W32, u64::from(v));
    }
    fn prph_w(m: &mut IwlModel, cx: &mut Ctx, a: u32, v: u32) {
        w(m, cx, 0x444, (a & 0xf_ffff) | (3 << 24));
        w(m, cx, 0x44c, v);
    }
    /// Owned, active, MAC access held.
    fn awake(cfg: ModelConfig) -> (IwlModel, Ctx) {
        let fw = firmware_for(&cfg);
        let mut m = IwlModel::new(cfg.expecting(&fw));
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        w(&mut m, &mut cx, 0, 1 << 22);
        w(&mut m, &mut cx, 0x24, (1 << 2) | (1 << 3));
        (m, cx)
    }
    /// One service-channel transfer of `data` to `dst`, as Linux programs it.
    fn chunk(m: &mut IwlModel, cx: &mut Ctx, dst: u32, data: &[u8], pause: bool) {
        let a = cx.bus().alloc(data.len().max(1), 4096);
        cx.write(a, data);
        if pause {
            w(m, cx, SRVC_CONFIG, 0);
        }
        w(m, cx, SRVC[0], dst);
        w(m, cx, SRVC[1], a.0 as u32);
        w(m, cx, SRVC[2], data.len() as u32);
        w(m, cx, SRVC[3], (1 << 20) | (1 << 12) | 3);
        w(m, cx, SRVC_CONFIG, 0x8010_0000);
    }
    fn section(m: &IwlModel, i: usize) -> (u32, Vec<u8>) {
        let s = &m.config().sections[i];
        (s.1, s.2.clone())
    }

    #[test]
    fn a_secure_rom_wants_release_cpu_reset_first() {
        let (mut m, mut cx) = awake(ModelConfig::ac9260());
        let (dst, body) = section(&m, 0);
        chunk(&mut m, &mut cx, dst, &body[..64], true);
        assert_eq!(
            m.stats().violations,
            ["a section pushed before RELEASE_CPU_RESET"]
        );
        assert_eq!(m.stats().chunks, 0);
    }

    #[test]
    fn the_service_channel_wants_a_pause_and_access() {
        let (mut m, mut cx) = awake(ModelConfig::ac7260());
        let (dst, body) = section(&m, 0);
        chunk(&mut m, &mut cx, dst, &body[..64], false);
        assert_eq!(
            m.stats().violations,
            ["service channel enabled without a pause"]
        );
        let (mut m, mut cx) = awake(ModelConfig::ac7260());
        w(&mut m, &mut cx, 0x24, 1 << 2);
        chunk(&mut m, &mut cx, dst, &body[..64], true);
        assert_eq!(
            m.stats().violations,
            ["service channel enabled without NIC access"]
        );
        // The extended address space needs LMPM_CHICK.
        let (mut m, mut cx) = awake(ModelConfig::ac7260());
        let (dst, body) = section(&m, 1);
        chunk(&mut m, &mut cx, dst, &body, true);
        assert_eq!(
            m.stats().violations,
            ["an extended-address section without LMPM_CHICK"]
        );
    }

    #[test]
    fn load_status_bits_come_in_order_and_complete() {
        let (mut m, mut cx) = awake(ModelConfig::ac9260());
        prph_w(
            &mut m,
            &mut cx,
            prph::RELEASE_CPU_RESET,
            prph::RELEASE_CPU_RESET_BIT,
        );
        let (dst, body) = section(&m, 0);
        chunk(&mut m, &mut cx, dst, &body, true);
        assert_eq!(m.stats().chunks, 1);
        w(&mut m, &mut cx, FH_UCODE_LOAD_STATUS.offset, 0x3);
        assert_eq!(m.stats().violations, ["FH_UCODE_LOAD_STATUS out of order"]);
        // CPU1 declared done after one of its three sections.
        let (mut m, mut cx) = awake(ModelConfig::ac9260());
        prph_w(
            &mut m,
            &mut cx,
            prph::RELEASE_CPU_RESET,
            prph::RELEASE_CPU_RESET_BIT,
        );
        chunk(&mut m, &mut cx, dst, &body, true);
        w(&mut m, &mut cx, FH_UCODE_LOAD_STATUS.offset, 0x1);
        w(&mut m, &mut cx, FH_UCODE_LOAD_STATUS.offset, 0xFFFF);
        assert_eq!(
            m.stats().violations,
            ["CPU1 done with the wrong sections reported"]
        );
        assert_eq!(m.stats().boots, 0);
    }

    #[test]
    fn a_7000_released_with_a_section_missing_does_not_boot() {
        let (mut m, mut cx) = awake(ModelConfig::ac7260());
        let (dst, body) = section(&m, 0);
        chunk(&mut m, &mut cx, dst, &body, true);
        w(&mut m, &mut cx, 0x20, 0);
        assert_eq!(
            m.stats().boot_error,
            Some("a section missing from device memory")
        );
        assert_eq!(m.stats().boots, 0);
        // The single-queue RX refuses a write index before its configuration.
        w(&mut m, &mut cx, FH_RSCSR_CHNL0_WPTR.offset, 8);
        assert!(
            m.stats()
                .violations
                .contains(&"RX write index before the RX DMA is configured")
        );
    }
}
