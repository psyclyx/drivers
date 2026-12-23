//! High speed UART. The main command runs one TX at a time. The
//! secondary command persists across multiple RX mappings.
use super::{Fault, GeniModel};
use qcom_geni::regs::{
    GENI_SER_M_CLK_CFG, GENI_SER_S_CLK_CFG, SE_DMA_DEBUG_REG0, SE_DMA_RX_ATTR, SE_DMA_RX_IRQ_EN,
    SE_DMA_RX_IRQ_STAT, SE_DMA_RX_LEN, SE_DMA_RX_LEN_IN, SE_DMA_RX_PTR_H, SE_DMA_RX_PTR_L,
    SE_DMA_TX_ATTR, SE_DMA_TX_IRQ_EN, SE_DMA_TX_IRQ_STAT, SE_DMA_TX_LEN, SE_DMA_TX_LEN_IN,
    SE_DMA_TX_PTR_H, SE_DMA_TX_PTR_L, SE_GENI_CFG_REG80, SE_GENI_DMA_MODE_EN, SE_GENI_M_CMD0,
    SE_GENI_RX_PACKING_CFG0, SE_GENI_RX_PACKING_CFG1, SE_GENI_STATUS, SE_GENI_TX_PACKING_CFG0,
    SE_GENI_TX_PACKING_CFG1, SE_IRQ_EN, SE_UART_TX_TRANS_LEN,
};
use sim::Ctx;

impl GeniModel {
    pub(super) fn dma_irq(&self) -> bool {
        let enabled = self.get(SE_IRQ_EN);
        (enabled & 1 != 0 && self.get(SE_DMA_RX_IRQ_STAT) & self.get(SE_DMA_RX_IRQ_EN) != 0)
            || (enabled & 2 != 0 && self.get(SE_DMA_TX_IRQ_STAT) & self.get(SE_DMA_TX_IRQ_EN) != 0)
    }
    pub(super) fn ready_to_listen(&self, command: u32) -> bool {
        command == 0x0800_0080
            && self.get(SE_DMA_DEBUG_REG0) & 2 != 0
            && self.get(GENI_SER_S_CLK_CFG) & 1 != 0
            && self.get(SE_DMA_RX_ATTR) == 0
            && self.get(SE_GENI_RX_PACKING_CFG0) == 0x4380e
            && self.get(SE_GENI_RX_PACKING_CFG1) == 0xc3e0e
            && self.get(SE_GENI_CFG_REG80) == 0x431c
    }
    pub(super) fn cancel_rx(&mut self) {
        if self.config.protocol == 2 && self.get(SE_GENI_DMA_MODE_EN) & 1 != 0 {
            let irq = self.get(SE_DMA_RX_IRQ_STAT) | 0x4000;
            self.set(
                SE_DMA_RX_IRQ_STAT,
                if self.get(SE_DMA_RX_LEN_IN) > 0 {
                    irq | 2
                } else {
                    irq
                },
            );
            self.set(SE_DMA_DEBUG_REG0, self.get(SE_DMA_DEBUG_REG0) & !2);
        }
    }
    /// Feed one UART burst to the selected transfer engine.
    pub fn receive_burst(&mut self, cx: &mut Ctx, data: &[u8]) -> usize {
        if self.get(SE_GENI_DMA_MODE_EN) & 1 != 0 {
            self.receive_dma(cx, data, true, 0)
        } else if self.presence.is_present() && self.get(SE_GENI_STATUS) & 0x1000 != 0 {
            // The peer waits while RFR is inactive.
            let words = usize::from(self.config.depth);
            let room = if self.single() { words } else { words * 4 };
            let n = data.len().min(room.saturating_sub(self.rx.len()));
            self.receive(&data[..n]);
            n
        } else {
            0
        }
    }
    /// Push a burst into the active UART mapping. Set `end` for a stale
    /// timeout. Inject additional DMA error bits with `status`. The
    /// return count excludes data held back by flow control.
    pub fn receive_dma(&mut self, cx: &mut Ctx, data: &[u8], end: bool, status: u32) -> usize {
        assert_eq!(self.config.protocol, 2);
        if !self.presence.is_present()
            || self.get(SE_GENI_DMA_MODE_EN) & 1 == 0
            || self.get(SE_GENI_STATUS) & 0x1000 == 0
            || self.get(SE_DMA_DEBUG_REG0) & 2 == 0
        {
            return 0;
        }
        let off = self.get(SE_DMA_RX_LEN_IN) as usize;
        let len = self.get(SE_DMA_RX_LEN) as usize;
        let n = data.len().min(len.saturating_sub(off));
        let addr = self.dma_addr(SE_DMA_RX_PTR_L, SE_DMA_RX_PTR_H);
        if n != 0 && cx.try_write(addr.offset(off as u64), &data[..n]).is_err() {
            self.set(SE_DMA_RX_IRQ_STAT, 4);
            return 0;
        }
        let used = (off + n) as u32;
        let full = off + n == len;
        let irq = status | u32::from(full) | u32::from(end) << 1;
        let count = if matches!(self.fault, Some(Fault::Short)) && irq != 0 {
            self.fault = None;
            len as u32 + 1
        } else {
            used
        };
        self.set(SE_DMA_RX_LEN_IN, count);
        if irq != 0 {
            self.set(SE_DMA_DEBUG_REG0, self.get(SE_DMA_DEBUG_REG0) & !2);
            self.set(SE_DMA_RX_IRQ_STAT, self.get(SE_DMA_RX_IRQ_STAT) | irq);
        }
        n
    }
    pub(super) fn serial_tx(&mut self, cx: &mut Ctx) {
        let len = self.get(SE_DMA_TX_LEN);
        if self.get(SE_GENI_STATUS) & 1 == 0
            || self.get(SE_GENI_M_CMD0) != 1 << 27
            || self.get(GENI_SER_M_CLK_CFG) & 1 == 0
            || self.get(SE_DMA_TX_ATTR) != 1
            || len == 0
            || len > 0xff_ffff
            || self.get(SE_UART_TX_TRANS_LEN) != len
            || self.get(SE_GENI_TX_PACKING_CFG0) != 0x4380e
            || self.get(SE_GENI_TX_PACKING_CFG1) != 0xc3e0e
        {
            self.finish(4);
            return;
        }
        if matches!(self.fault, Some(Fault::DmaReset)) {
            return;
        }
        let short = match self.fault.take() {
            Some(Fault::Stall) => return,
            Some(Fault::Short) => true,
            Some(Fault::Bus) => {
                self.set(SE_DMA_TX_IRQ_STAT, 4);
                return;
            }
            other => {
                self.fault = other;
                false
            }
        };
        let n = len - u32::from(short);
        let mut bytes = vec![0; n as usize];
        if cx
            .try_read(self.dma_addr(SE_DMA_TX_PTR_L, SE_DMA_TX_PTR_H), &mut bytes)
            .is_err()
        {
            self.set(SE_DMA_TX_IRQ_STAT, 4);
            return;
        }
        self.tx.extend(bytes);
        self.set(SE_DMA_TX_LEN_IN, n);
        self.set(SE_DMA_TX_IRQ_STAT, 3);
        self.set(SE_DMA_DEBUG_REG0, self.get(SE_DMA_DEBUG_REG0) & !1);
        self.finish(1);
    }
    /// Release a delayed high-speed UART transmitter.
    pub fn finish_tx(&mut self, cx: &mut Ctx) {
        assert_eq!(self.config.protocol, 2);
        if self.presence.is_present()
            && self.get(SE_DMA_DEBUG_REG0) & 1 != 0
            && self.get(SE_GENI_STATUS) & 1 != 0
            && self.get(SE_GENI_DMA_MODE_EN) & 1 != 0
        {
            self.serial_tx(cx);
        }
    }
}
