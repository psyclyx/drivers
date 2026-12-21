//! Configuration image for a single COREX set. Sources are Samsung's
//! `lme_hw_s_common`, `lme_hw_s_cache`, `lme_hw_s_mvct` and DMA helpers.
use crate::{
    Bank, Config, Plane, Result,
    ctrl::checked,
    job::Program,
    regs::{self as r, dma as d},
};
use hw::{Mmio, Reg};

/// Six five-bit client numbers per arbitration register.
pub(crate) const fn slots(ids: [u32; 6]) -> u32 {
    ids[0] | (ids[1] << 5) | (ids[2] << 10) | (ids[3] << 15) | (ids[4] << 20) | (ids[5] << 25)
}
struct Client<'a, M> {
    regs: &'a M,
    base: Reg<u32>,
}
impl<M: Mmio> Client<'_, M> {
    fn reg(&self, field: Reg<u32>) -> Reg<u32> {
        Reg::new(self.base.offset + field.offset)
    }
    fn write(&self, field: Reg<u32>, value: u32) {
        self.regs.write(self.reg(field), value);
    }
    fn check(&self, field: Reg<u32>, value: u32) -> Result<()> {
        checked(self.regs, self.reg(field), value)
    }
    fn raster(&self, plane: Plane, burst: u32, history: bool) {
        self.write(d::BURST, burst);
        self.write(d::ROW, plane.pitch);
        self.write(d::LINES, plane.rows);
        self.write(d::STRIDE, plane.pitch);
        self.write(d::DIRECTION, u32::from(history));
        self.write(d::ALIGN, 0);
    }
    fn mixer(&self) {
        self.write(d::MIX, 0);
        self.write(d::MIX.at(1, 4), 1);
    }
    fn history(&self, addresses: [u32; 2], plane: Plane, input: bool) -> Result<()> {
        self.raster(plane, if input { 2 } else { 3 }, true);
        if input {
            self.write(d::FORMAT_WIDTH, plane.pitch);
            for (i, gap) in [20, 1, 20, 0, 1].into_iter().enumerate() {
                self.write(d::GAPS.at(i, 4), gap);
            }
            self.write(d::OUTSTANDING, 2);
        } else {
            self.write(d::FIFO_DEPTH, 0x20);
            self.write(d::OUTSTANDING, 3);
        }
        self.write(d::PACKING, 8);
        self.write(d::PADDING, 0);
        self.mixer();
        self.write(d::FLUSH, 0);
        self.check(d::ADDRESS, addresses[0])?;
        self.check(d::SECOND, addresses[1])?;
        self.check(d::ROTATE, 0x103)?;
        self.check(d::ENABLE, 1)
    }
    fn output(&self, address: Option<u32>, plane: Plane, sad: bool) -> Result<()> {
        let Some(address) = address else {
            return self.check(d::ENABLE, 0);
        };
        self.raster(plane, 4, false);
        self.write(d::PACKING, 16);
        // Four pad and shift bits. Motion lanes use signed extension.
        self.write(d::PADDING, if sad { 0x404 } else { 0x424 });
        if !sad {
            self.mixer();
        }
        self.write(d::OUTSTANDING, 3);
        self.write(d::FIFO_DEPTH, 0x20);
        self.write(d::SELF_FLUSH, 0);
        self.check(d::ADDRESS, address)?;
        self.check(d::ENABLE, 1)
    }
}
impl Program {
    fn common(m: &impl Mmio, cfg: Config) -> Result<()> {
        let bank = cfg.bank;
        let write = |field, value| m.write(bank.reg(field), value);
        write(r::GAP, 0);
        write(r::CORRUPTION, 7);
        write(r::READ_LENGTH, 11);
        write(r::WRITE_LENGTH, 16);
        write(r::READ_SLOTS, slots([1, 0, 0, 0, 0, 0]));
        let arbitration = [[0, 1, 0, 0, 0, 1], [0, 1, 0, 1, 0, 1], [0, 1, 0, 1, 2, 0]];
        for (i, set) in arbitration.into_iter().enumerate() {
            write(r::WRITE_SLOTS.at(i, 4), slots(set));
        }
        write(r::WRITE_FIFO, 0x60);
        write(r::WRITE_FIFO.at(1, 4), 0x60);
        write(r::WRITE_LIMIT, 0x60);
        write(r::LEVEL, 3);
        checked(m, bank.reg(r::MASK), 0xffff)?;
        m.write(r::SEQUENCE, 0);
        write(r::SEED, u32::from(cfg.crc_seed));
        write(r::SEED.at(1, 8), u32::from(cfg.crc_seed));
        Ok(())
    }
    fn pipeline(&self, m: &impl Mmio, bank: Bank) -> Result<()> {
        let write = |field, value| m.write(bank.reg(field), value);
        // Enable cache accounting, prefetch and 8-cell cache offset.
        write(r::CACHE, 0x11c);
        for i in 0..2 {
            write(r::IMAGE.at(i, 12), self.size());
            write(r::PITCH.at(i, 12), self.layout.luma.pitch);
            write(r::ORIGIN.at(i, 4), 0);
            write(r::PIXEL.at(i, 4), 64);
            checked(m, bank.reg(r::INPUT.at(i, 12)), self.input[i])?;
        }
        let tuning = self.job.tuning;
        write(
            r::MV_MODE,
            1 | (u32::from(self.job.first) << 1) | (u32::from(tuning.forward_only) << 2),
        );
        write(r::METRIC, u32::from(tuning.metrics.0));
        write(r::WEIGHT, tuning.weight());
        write(r::SEARCH, tuning.radius());
        write(r::PREFETCH, self.prefetch());
        checked(m, bank.reg(r::SIZE), self.size())?;
        if self.job.first {
            m.write(r::ROTATION_RESET, 0);
        }
        Ok(())
    }
    pub(crate) fn program(&self, m: &impl Mmio, cfg: Config) -> Result<()> {
        Self::common(m, cfg)?;
        self.pipeline(m, cfg.bank)?;
        let client = |base| Client {
            regs: m,
            base: cfg.bank.reg(base),
        };
        let cache = client(r::CACHE_IN);
        cache.write(d::FIFO_DEPTH, 0x7d);
        cache.write(d::ALIGN, 0);
        cache.write(d::BURST, 15);
        cache.check(d::ENABLE, 1)?;
        client(r::HISTORY_IN).history(self.read, self.layout.history, true)?;
        client(r::MV_OUT).output(Some(self.vectors), self.layout.vectors, false)?;
        client(r::SAD_OUT).output(self.sad, self.layout.sad, true)?;
        client(r::HISTORY_OUT).history(self.write, self.layout.history, false)
    }
}
