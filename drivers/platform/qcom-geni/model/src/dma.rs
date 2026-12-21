//! GENI direct-mode DMA, with DMA endpoints reaching the same wire
//! targets as FIFO commands. Length writes arm individual directions.
use super::{Fault, GeniModel};
use hw::{BusAddr, Reg};
use qcom_geni::regs::{
    GENI_SER_M_CLK_CFG, SE_DMA_DEBUG_REG0, SE_DMA_RX_ATTR, SE_DMA_RX_FSM_RST, SE_DMA_RX_IRQ_CLR,
    SE_DMA_RX_IRQ_EN, SE_DMA_RX_IRQ_EN_CLR, SE_DMA_RX_IRQ_EN_SET, SE_DMA_RX_IRQ_STAT,
    SE_DMA_RX_LEN, SE_DMA_RX_LEN_IN, SE_DMA_RX_PTR_H, SE_DMA_RX_PTR_L, SE_DMA_TX_ATTR,
    SE_DMA_TX_FSM_RST, SE_DMA_TX_IRQ_CLR, SE_DMA_TX_IRQ_EN, SE_DMA_TX_IRQ_EN_CLR,
    SE_DMA_TX_IRQ_EN_SET, SE_DMA_TX_IRQ_STAT, SE_DMA_TX_LEN, SE_DMA_TX_LEN_IN, SE_DMA_TX_PTR_H,
    SE_DMA_TX_PTR_L, SE_GENI_DMA_MODE_EN, SE_GENI_M_CMD0, SE_GENI_M_IRQ_STATUS, SE_GENI_STATUS,
    SE_GSI_EVENT_EN, SE_SPI_DEMUX_SEL, SE_SPI_RX_TRANS_LEN, SE_SPI_TX_TRANS_LEN,
};
use sim::Ctx;
impl GeniModel {
    pub(super) fn dma_write(&mut self, cx: &mut Ctx, off: usize, v: u32) -> bool {
        for (bit, irq, clear, enable, set, mask, reset) in [
            (
                1,
                SE_DMA_TX_IRQ_STAT,
                SE_DMA_TX_IRQ_CLR,
                SE_DMA_TX_IRQ_EN,
                SE_DMA_TX_IRQ_EN_SET,
                SE_DMA_TX_IRQ_EN_CLR,
                SE_DMA_TX_FSM_RST,
            ),
            (
                2,
                SE_DMA_RX_IRQ_STAT,
                SE_DMA_RX_IRQ_CLR,
                SE_DMA_RX_IRQ_EN,
                SE_DMA_RX_IRQ_EN_SET,
                SE_DMA_RX_IRQ_EN_CLR,
                SE_DMA_RX_FSM_RST,
            ),
        ] {
            if off == clear.offset {
                self.set(irq, self.get(irq) & !v);
                return true;
            }
            if off == set.offset {
                self.set(enable, self.get(enable) | v);
                return true;
            }
            if off == mask.offset {
                self.set(enable, self.get(enable) & !v);
                return true;
            }
            if off == reset.offset && v & 1 != 0 {
                if matches!(self.fault, Some(Fault::DmaReset)) {
                    self.fault = None;
                    return true;
                }
                self.set(SE_DMA_DEBUG_REG0, self.get(SE_DMA_DEBUG_REG0) & !bit);
                self.set(irq, 8);
                return true;
            }
        }
        if self.get(SE_GENI_DMA_MODE_EN) & 1 == 0 || self.get(SE_GSI_EVENT_EN) != 0 {
            return false;
        }
        if off == SE_GENI_M_CMD0.offset {
            self.set(SE_GENI_M_CMD0, v);
            self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) | 1);
            self.set(SE_DMA_TX_LEN_IN, 0);
            if self.config.protocol != 2 {
                self.set(SE_DMA_RX_LEN_IN, 0);
            }
            return true;
        }
        let bit = if off == SE_DMA_TX_LEN.offset {
            1
        } else if off == SE_DMA_RX_LEN.offset {
            2
        } else {
            return false;
        };
        self.words[off / 4] = v;
        self.set(SE_DMA_DEBUG_REG0, self.get(SE_DMA_DEBUG_REG0) | bit);
        if self.config.protocol == 2 {
            if bit == 1 {
                self.serial_tx(cx);
            } else {
                self.set(SE_DMA_RX_LEN_IN, 0);
            }
            return true;
        }
        let cmd = self.get(SE_GENI_M_CMD0);
        let op = cmd >> 27;
        if self.get(SE_DMA_DEBUG_REG0) & 3 == op {
            self.dma_execute(cx, cmd, op);
        }
        true
    }
    pub(super) fn dma_addr(&self, lo: Reg<u32>, hi: Reg<u32>) -> BusAddr {
        BusAddr(u64::from(self.get(lo)) | u64::from(self.get(hi)) << 32)
    }
    fn dma_execute(&mut self, cx: &mut Ctx, cmd: u32, op: u32) {
        if self.config.gsi_only
            || self.get(SE_GENI_STATUS) & 1 == 0
            || self.get(GENI_SER_M_CLK_CFG) & 1 == 0
            || (op & 1 != 0
                && (self.get(SE_DMA_TX_ATTR) != 1
                    || self.get(SE_DMA_TX_LEN) != self.get(SE_SPI_TX_TRANS_LEN)))
            || (op & 2 != 0
                && (self.get(SE_DMA_RX_ATTR) != 0
                    || self.get(SE_DMA_RX_LEN) != self.get(SE_SPI_RX_TRANS_LEN)))
        {
            self.finish(4);
            return;
        }
        if matches!(self.fault, Some(Fault::DmaReset)) {
            return;
        }
        let short = match self.fault.take() {
            Some(Fault::Short) => true,
            Some(Fault::Stall) => return,
            Some(Fault::Bus) => {
                self.set(
                    if op & 1 == 1 {
                        SE_DMA_TX_IRQ_STAT
                    } else {
                        SE_DMA_RX_IRQ_STAT
                    },
                    4,
                );
                return;
            }
            Some(Fault::Arbitration) => {
                self.finish((1 << 13) | 8);
                return;
            }
            other => {
                self.fault = other;
                false
            }
        };
        let mut tx = vec![
            0;
            if op & 1 != 0 {
                self.get(SE_DMA_TX_LEN) as usize
            } else {
                0
            }
        ];
        let mut rx = vec![
            0;
            if op & 2 != 0 {
                self.get(SE_DMA_RX_LEN) as usize
            } else {
                0
            }
        ];
        if !tx.is_empty() {
            cx.read(self.dma_addr(SE_DMA_TX_PTR_L, SE_DMA_TX_PTR_H), &mut tx);
        }
        let hold = cmd & 4 != 0;
        match (self.config.protocol, op) {
            (1, 3) if tx.len() == rx.len() => {
                self.spi.select(self.get(SE_SPI_DEMUX_SEL) as u8);
                for (output, &input) in rx.iter_mut().zip(&tx) {
                    *output = self.spi.exchange(input);
                }
                if !hold {
                    self.spi.deselect();
                }
            }
            (3, 1 | 2) => {
                let address = i2c::Addr::new(((cmd >> 9) & 127) as u8);
                if !self.i2c.start(address, op == 2) || !tx.iter().all(|&v| self.i2c.write(v)) {
                    self.finish((1 << 10) | 8);
                    return;
                }
                for byte in &mut rx {
                    *byte = self.i2c.read();
                }
                if !hold {
                    self.i2c.stop();
                }
            }
            _ => {
                self.finish(4);
                return;
            }
        }
        if !rx.is_empty() {
            let n = rx.len() - usize::from(short);
            cx.write(self.dma_addr(SE_DMA_RX_PTR_L, SE_DMA_RX_PTR_H), &rx[..n]);
            self.set(SE_DMA_RX_LEN_IN, n as u32);
            self.set(SE_DMA_RX_IRQ_STAT, 3);
        }
        if !tx.is_empty() {
            let n = tx.len() - usize::from(short && rx.is_empty());
            self.set(SE_DMA_TX_LEN_IN, n as u32);
            self.set(SE_DMA_TX_IRQ_STAT, 3);
        }
        self.set(SE_DMA_DEBUG_REG0, 0);
        self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) & !1);
        self.set(SE_GENI_M_IRQ_STATUS, 1);
    }
}
