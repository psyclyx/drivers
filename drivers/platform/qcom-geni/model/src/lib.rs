//! QUPv3 serial engine with independently decoded commands and wire targets.
#![forbid(unsafe_code)]
mod dma;
mod serial;
use hw::Reg;
use qcom_geni::regs::{
    GENI_FORCE_DEFAULT_REG, GENI_FW_REVISION_RO, GENI_IF_FIFO_DISABLE_RO, GENI_OUTPUT_CTRL,
    GENI_SER_M_CLK_CFG, SE_GENI_CLK_SEL, SE_GENI_DMA_MODE_EN, SE_GENI_IOS, SE_GENI_M_CMD_CTRL_REG,
    SE_GENI_M_CMD0, SE_GENI_M_IRQ_CLEAR, SE_GENI_M_IRQ_EN, SE_GENI_M_IRQ_STATUS, SE_GENI_RX_FIFO,
    SE_GENI_RX_FIFO_STATUS, SE_GENI_RX_PACKING_CFG0, SE_GENI_RX_PACKING_CFG1,
    SE_GENI_S_CMD_CTRL_REG, SE_GENI_S_CMD0, SE_GENI_S_IRQ_CLEAR, SE_GENI_S_IRQ_EN,
    SE_GENI_S_IRQ_STATUS, SE_GENI_STATUS, SE_GENI_TX_FIFO, SE_GENI_TX_PACKING_CFG0, SE_HW_PARAM_0,
    SE_HW_PARAM_1, SE_HW_PARAM_2, SE_IRQ_EN, SE_SPI_DEMUX_SEL, SE_SPI_RX_TRANS_LEN,
    SE_SPI_TX_TRANS_LEN, SE_SPI_WORD_LEN,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;

/// Loaded SE firmware and FIFO dimensions.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// GENI protocol ID.
    pub protocol: u8,
    /// Symmetric FIFO depth.
    pub depth: u8,
    /// Disable the CPU FIFO interface.
    pub gsi_only: bool,
    /// Hardware I²C sequencer, on SM8850.
    pub hardware_i2c: bool,
    /// An I²C hub engine: no geometry registers and no clock index.
    pub hub: bool,
}
impl ModelConfig {
    /// One preloaded child.
    pub const fn new(protocol: u8) -> Self {
        Self {
            protocol,
            depth: 16,
            gsi_only: false,
            hardware_i2c: false,
            hub: false,
        }
    }
}

/// One-shot device faults.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// No progress on the next main command.
    Stall,
    /// Raise arbitration loss.
    Arbitration,
    /// Ignore CANCEL until ABORT.
    Cancel,
    /// DMA bus fault.
    Bus,
    /// Stall DMA and lose its first reset interrupt.
    DmaReset,
    /// Report an early completion.
    Short,
}

/// Serial-engine peripheral.
pub struct GeniModel {
    config: ModelConfig,
    presence: Presence,
    words: [u32; 1024],
    rx: VecDeque<u8>,
    remaining: usize,
    stretching: bool,
    fault: Option<Fault>,
    stalled: bool,
    violations: usize,
    /// Bytes which reached TXD.
    pub tx: Vec<u8>,
    /// SPI devices.
    pub spi: spi_model::TargetBus,
    /// I²C targets.
    pub i2c: i2c_model::TargetBus,
}

impl GeniModel {
    /// Powered, with clocks running.
    pub fn new(config: ModelConfig) -> Self {
        let mut m = Self {
            config,
            presence: Presence::new(4096),
            words: [0; 1024],
            rx: VecDeque::new(),
            remaining: 0,
            stretching: false,
            stalled: false,
            violations: 0,
            fault: None,
            tx: Vec::new(),
            spi: spi_model::TargetBus::default(),
            i2c: i2c_model::TargetBus::new(),
        };
        m.set(GENI_FW_REVISION_RO, u32::from(config.protocol) << 8 | 0x42);
        m.set(GENI_IF_FIFO_DISABLE_RO, u32::from(config.gsi_only));
        if !config.hub {
            let geometry = 32 << 24 | u32::from(config.depth) << 16;
            m.set(SE_HW_PARAM_0, geometry);
            m.set(SE_HW_PARAM_1, geometry);
            m.set(SE_HW_PARAM_2, u32::from(config.hardware_i2c) << 15);
        }
        m.set(SE_GENI_IOS, 3);
        m
    }
    /// A target holds SDA low, or lets go.
    pub fn hold_sda(&mut self, held: bool) {
        self.set(SE_GENI_IOS, if held { 2 } else { 3 });
    }
    /// Commands the hardware must not receive in its state: CANCEL with
    /// a line held, or a clock index on the hub.
    pub const fn violations(&self) -> usize {
        self.violations
    }
    /// Configuration at power-on.
    pub const fn config(&self) -> &ModelConfig {
        &self.config
    }
    /// Remove from the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Arm the next fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Insert incoming UART characters, then signal stale data.
    pub fn receive(&mut self, data: &[u8]) {
        self.receive_with_status(data, 0);
    }
    /// Insert incoming characters and latch secondary IRQ status,
    /// including parity, framing, break or RX overrun.
    pub fn receive_with_status(&mut self, data: &[u8], status: u32) {
        assert_eq!(self.config.protocol, 2);
        assert_eq!(
            self.get(SE_GENI_DMA_MODE_EN) & 1,
            0,
            "use receive_dma with the simulated bus"
        );
        if self.get(SE_GENI_STATUS) & 0x1000 == 0 {
            return;
        }
        self.rx.extend(data);
        self.set(
            SE_GENI_S_IRQ_STATUS,
            self.get(SE_GENI_S_IRQ_STATUS) | (1 << 27) | status,
        );
        self.set(
            SE_GENI_M_IRQ_STATUS,
            self.get(SE_GENI_M_IRQ_STATUS) | (1 << 31),
        );
    }
    /// The UART puts one character into each word of the RX FIFO.
    fn single(&self) -> bool {
        self.config.protocol == 2 && self.get(SE_GENI_RX_PACKING_CFG0) == 0xf
    }
    fn get(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.words[r.offset / 4] = v;
    }
    fn finish(&mut self, status: u32) {
        self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) & !1);
        self.set(SE_GENI_M_IRQ_STATUS, status);
        self.spi.deselect();
        if self.config.protocol == 3 && (!self.stretching || status != 1) {
            self.i2c.stop();
        }
        self.remaining = 0;
        self.stalled = false;
    }
    fn start(&mut self, cmd: u32) {
        self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) | 1);
        if self.get(SE_GENI_DMA_MODE_EN) != 0
            || self.get(GENI_OUTPUT_CTRL) != 127
            || self.get(GENI_SER_M_CLK_CFG) & 1 == 0
        {
            self.finish(4);
            return;
        }
        match self.fault.take() {
            Some(Fault::Arbitration) => {
                self.finish(1 << 13 | 8);
                return;
            }
            Some(Fault::Stall) => {
                self.stalled = true;
                return;
            }
            Some(Fault::Short) => {
                self.finish(1);
                return;
            }
            other => self.fault = other,
        }
        let tx = self.get(SE_SPI_TX_TRANS_LEN) as usize;
        let rx = self.get(SE_SPI_RX_TRANS_LEN) as usize;
        if self.config.protocol != 2
            && (self.get(SE_GENI_TX_PACKING_CFG0) != 0x7_f8fe
                || self.get(SE_GENI_RX_PACKING_CFG1) != 0xf_fefe)
        {
            self.finish(4);
            return;
        }
        match (self.config.protocol, cmd >> 27) {
            (1, 3) if rx == tx && self.get(SE_SPI_WORD_LEN) == 4 => {
                self.spi.select(self.get(SE_SPI_DEMUX_SEL) as u8);
                self.remaining = rx;
            }
            (2, 1) => self.remaining = rx,
            (3, op @ (1 | 2)) => {
                self.stretching = cmd & 4 != 0;
                let addr = i2c::Addr::new(((cmd >> 9) & 0x7f) as u8);
                if !self.i2c.start(addr, op == 2) {
                    self.finish(1 << 10 | 8);
                    return;
                }
                self.remaining = if op == 2 { rx } else { tx };
                if op == 2 {
                    self.fill_rx();
                }
            }
            _ => self.finish(4),
        }
    }
    fn fill_rx(&mut self) {
        while self.remaining != 0 && self.rx.len() < usize::from(self.config.depth) * 4 {
            self.rx.push_back(self.i2c.read());
            self.remaining -= 1;
        }
        if self.remaining == 0 {
            self.finish(1);
        }
    }
    fn output(&mut self, v: u32) {
        if self.stalled {
            return;
        }
        // UART TX programs one vector ending at the first character.
        let bytes = if self.get(SE_GENI_TX_PACKING_CFG0) == 0xf {
            1
        } else {
            4
        };
        for byte in v.to_le_bytes().into_iter().take(self.remaining.min(bytes)) {
            match self.config.protocol {
                1 => self.rx.push_back(self.spi.exchange(byte)),
                2 => self.tx.push(byte),
                _ => {
                    if !self.i2c.write(byte) {
                        self.finish(1 << 10 | 8);
                        return;
                    }
                }
            }
            self.remaining -= 1;
        }
        if self.remaining == 0 {
            self.finish(1);
        }
    }
}

impl DwordRegs for GeniModel {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        if offset == SE_GENI_RX_FIFO_STATUS.offset {
            let bytes = self.rx.len() as u32;
            if self.single() {
                let last = if bytes > 0 { 1 << 31 | 1 << 28 } else { 0 };
                return bytes | last;
            }
            let last = if bytes > 0 && (self.remaining == 0 || self.config.protocol == 2) {
                1 << 31 | (bytes % 4) << 28
            } else {
                0
            };
            return bytes.div_ceil(4) | last;
        }
        if offset == SE_GENI_RX_FIFO.offset {
            let mut bytes = [0; 4];
            let used = if self.single() { 1 } else { 4 };
            for b in &mut bytes[..used] {
                *b = self.rx.pop_front().unwrap_or(0);
            }
            if self.config.protocol == 3 && self.remaining > 0 {
                self.fill_rx();
            }
            return u32::from_le_bytes(bytes);
        }
        self.words[offset / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        if self.dma_write(cx, offset, v) {
            return;
        }
        if offset == SE_GENI_IOS.offset {
            return;
        }
        let stuck = self.config.hardware_i2c || self.config.hub;
        if (offset == SE_GENI_M_CMD_CTRL_REG.offset && stuck && self.get(SE_GENI_IOS) != 3)
            || (offset == SE_GENI_CLK_SEL.offset && self.config.hub)
        {
            self.violations += 1;
            return;
        }
        self.words[offset / 4] = v;
        if offset == SE_GENI_M_CMD0.offset {
            self.start(v);
        } else if offset == SE_GENI_S_CMD0.offset {
            if self.config.protocol == 2
                && self.get(SE_GENI_DMA_MODE_EN) & 1 != 0
                && !self.ready_to_listen(v)
            {
                self.set(SE_GENI_S_IRQ_STATUS, 4);
                return;
            }
            self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) | 0x1000);
        } else if offset == SE_GENI_M_IRQ_CLEAR.offset {
            self.set(SE_GENI_M_IRQ_STATUS, self.get(SE_GENI_M_IRQ_STATUS) & !v);
        } else if offset == SE_GENI_S_IRQ_CLEAR.offset {
            self.set(SE_GENI_S_IRQ_STATUS, self.get(SE_GENI_S_IRQ_STATUS) & !v);
        } else if offset == SE_GENI_TX_FIFO.offset {
            self.output(v);
        } else if offset == SE_GENI_M_CMD_CTRL_REG.offset || offset == SE_GENI_S_CMD_CTRL_REG.offset
        {
            if v == 4 && matches!(self.fault, Some(Fault::Cancel)) {
                self.fault = None;
                return;
            }
            if offset == SE_GENI_M_CMD_CTRL_REG.offset {
                self.finish(v << 3);
            } else {
                self.cancel_rx();
                // Seen on SM4350: what is still in the FIFO is gone when the
                // receiver runs again.
                self.rx.clear();
                self.set(SE_GENI_STATUS, self.get(SE_GENI_STATUS) & !0x1000);
            }
        } else if offset == GENI_FORCE_DEFAULT_REG.offset {
            self.spi.deselect();
            self.rx.clear();
        }
    }
}
impl Device for GeniModel {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        if self.presence.is_present() {
            return self.i2c.tick(cx.now());
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && ((self.get(SE_IRQ_EN) & 0xc != 0
                && ((self.get(SE_GENI_M_IRQ_STATUS) & self.get(SE_GENI_M_IRQ_EN))
                    | (self.get(SE_GENI_S_IRQ_STATUS) & self.get(SE_GENI_S_IRQ_EN)))
                    != 0)
                || self.dma_irq())
    }
}
