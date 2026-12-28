//! linux: include/linux/msm-geni-se.h, spi-msm-geni.c,
//! i2c-msm-geni.c and msm_geni_serial.c. Offsets in the protocol space
//! (0x200..0x300) are aliases selected by loaded SE firmware.
hw::regs! {
    /// QUPv3 serial engine, including the integrated DMA interface
    pub map GENI {
        /// Default line states.
        GENI_FORCE_DEFAULT_REG: u32 = 0x20, unordered;
        /// Output mux.
        GENI_OUTPUT_CTRL: u32 = 0x24, unordered;
        /// Internal clock gates.
        GENI_CGC_CTRL: u32 = 0x28, unordered;
        /// Sequencers active.
        SE_GENI_STATUS: u32 = 0x40, unordered;
        /// Main clock.
        GENI_SER_M_CLK_CFG: u32 = 0x48, unordered;
        /// Secondary clock.
        GENI_SER_S_CLK_CFG: u32 = 0x4c, unordered;
        /// GSI only.
        GENI_IF_FIFO_DISABLE_RO: u32 = 0x64, unordered;
        /// Protocol and firmware version.
        GENI_FW_REVISION_RO: u32 = 0x68, unordered;
        /// DFS index.
        SE_GENI_CLK_SEL: u32 = 0x7c, unordered;
        /// Clock phase.
        SE_SPI_CPHA: u32 = 0x224, unordered;
        /// Internal loopback.
        SE_SPI_LOOPBACK: u32 = 0x22c, unordered;
        /// Clock polarity.
        SE_SPI_CPOL: u32 = 0x230, unordered;
        /// UART high-speed packing parameters.
        SE_GENI_CFG_REG80: u32 = 0x240, unordered;
        /// CS polarity.
        SE_SPI_DEMUX_OUTPUT_INV: u32 = 0x24c, unordered;
        /// CS line.
        SE_SPI_DEMUX_SEL: u32 = 0x250, unordered;
        /// Byte granularity.
        SE_GENI_BYTE_GRAN: u32 = 0x254, unordered;
        /// SE DMA enable.
        SE_GENI_DMA_MODE_EN: u32 = 0x258, unordered;
        /// CS toggle.
        SE_SPI_TRANS_CFG: u32 = 0x25c, unordered;
        /// TX vectors 0 and 1.
        SE_GENI_TX_PACKING_CFG0: u32 = 0x260, unordered;
        /// TX vectors 2 and 3.
        SE_GENI_TX_PACKING_CFG1: u32 = 0x264, unordered;
        /// SPI bits per word minus four.
        SE_SPI_WORD_LEN: u32 = 0x268, unordered;
        /// SPI and I²C TX length.
        SE_SPI_TX_TRANS_LEN: u32 = 0x26c, unordered;
        /// SPI and I²C RX length.
        SE_SPI_RX_TRANS_LEN: u32 = 0x270, unordered;
        /// SPI delays.
        SE_SPI_PRE_POST_CMD_DLY: u32 = 0x274, unordered;
        /// Inter-word and CS delays.
        SE_SPI_DELAY_COUNTERS: u32 = 0x278, unordered;
        /// UART receive format.
        SE_UART_RX_TRANS_CFG: u32 = 0x280, unordered;
        /// RX vectors 0 and 1.
        SE_GENI_RX_PACKING_CFG0: u32 = 0x284, unordered;
        /// RX vectors 2 and 3.
        SE_GENI_RX_PACKING_CFG1: u32 = 0x288, unordered;
        /// UART receive bits.
        SE_UART_RX_WORD_LEN: u32 = 0x28c, unordered;
        /// UART idle threshold.
        SE_UART_RX_STALE_CNT: u32 = 0x294, unordered;
        /// TX parity.
        SE_UART_TX_PARITY_CFG: u32 = 0x2a4, unordered;
        /// RX parity.
        SE_UART_RX_PARITY_CFG: u32 = 0x2a8, unordered;
        /// Software override of ready-for-receive.
        SE_UART_MANUAL_RFR: u32 = 0x2ac, unordered;
        /// Main command.
        SE_GENI_M_CMD0: u32 = 0x600, unordered;
        /// Main cancel and abort.
        SE_GENI_M_CMD_CTRL_REG: u32 = 0x604, unordered;
        /// Main IRQ status.
        SE_GENI_M_IRQ_STATUS: u32 = 0x610, unordered;
        /// Main IRQ mask.
        SE_GENI_M_IRQ_EN: u32 = 0x614, unordered;
        /// Main W1C.
        SE_GENI_M_IRQ_CLEAR: u32 = 0x618, unordered;
        /// Secondary command.
        SE_GENI_S_CMD0: u32 = 0x630, unordered;
        /// Secondary cancel and abort.
        SE_GENI_S_CMD_CTRL_REG: u32 = 0x634, unordered;
        /// Secondary IRQ status.
        SE_GENI_S_IRQ_STATUS: u32 = 0x640, unordered;
        /// Secondary IRQ mask.
        SE_GENI_S_IRQ_EN: u32 = 0x644, unordered;
        /// Secondary W1C.
        SE_GENI_S_IRQ_CLEAR: u32 = 0x648, unordered;
        /// Write FIFO.
        SE_GENI_TX_FIFO: u32 = 0x700, unordered;
        /// Read FIFO.
        SE_GENI_RX_FIFO: u32 = 0x780, unordered;
        /// TX occupancy.
        SE_GENI_TX_FIFO_STATUS: u32 = 0x800, unordered;
        /// RX occupancy and last byte count.
        SE_GENI_RX_FIFO_STATUS: u32 = 0x804, unordered;
        /// Input line levels.
        SE_GENI_IOS: u32 = 0x908, unordered;
        /// TX watermark.
        SE_GENI_TX_WATERMARK_REG: u32 = 0x80c, unordered;
        /// RX watermark.
        SE_GENI_RX_WATERMARK_REG: u32 = 0x810, unordered;
        /// Automatic flow control.
        SE_GENI_RX_RFR_WATERMARK_REG: u32 = 0x814, unordered;
        /// TX DMA. Buffer address low.
        SE_DMA_TX_PTR_L: u32 = 0xc30, unordered;
        /// TX DMA. Buffer address high.
        SE_DMA_TX_PTR_H: u32 = 0xc34, unordered;
        /// TX DMA. Transfer attributes.
        SE_DMA_TX_ATTR: u32 = 0xc38, unordered;
        /// TX DMA. Start with this byte count.
        SE_DMA_TX_LEN: u32 = 0xc3c;
        /// TX DMA. Interrupt sources.
        SE_DMA_TX_IRQ_STAT: u32 = 0xc40, unordered;
        /// TX DMA. Acknowledge interrupts.
        SE_DMA_TX_IRQ_CLR: u32 = 0xc44, unordered;
        /// TX DMA. Current interrupt enables.
        SE_DMA_TX_IRQ_EN: u32 = 0xc48, unordered;
        /// TX DMA. Enable interrupts.
        SE_DMA_TX_IRQ_EN_SET: u32 = 0xc4c, unordered;
        /// TX DMA. Mask interrupts.
        SE_DMA_TX_IRQ_EN_CLR: u32 = 0xc50, unordered;
        /// TX DMA. Transferred bytes.
        SE_DMA_TX_LEN_IN: u32 = 0xc54, unordered;
        /// TX DMA. Reset state machine.
        SE_DMA_TX_FSM_RST: u32 = 0xc58, unordered;
        /// TX DMA. Maximum burst length.
        SE_DMA_TX_MAX_BURST: u32 = 0xc5c, unordered;
        /// RX DMA. Buffer address low.
        SE_DMA_RX_PTR_L: u32 = 0xd30, unordered;
        /// RX DMA. Buffer address high.
        SE_DMA_RX_PTR_H: u32 = 0xd34, unordered;
        /// RX DMA. Transfer attributes.
        SE_DMA_RX_ATTR: u32 = 0xd38, unordered;
        /// RX DMA. Start with this byte count.
        SE_DMA_RX_LEN: u32 = 0xd3c;
        /// RX DMA. Interrupt sources.
        SE_DMA_RX_IRQ_STAT: u32 = 0xd40, unordered;
        /// RX DMA. Acknowledge interrupts.
        SE_DMA_RX_IRQ_CLR: u32 = 0xd44, unordered;
        /// RX DMA. Current interrupt enables.
        SE_DMA_RX_IRQ_EN: u32 = 0xd48, unordered;
        /// RX DMA. Enable interrupts.
        SE_DMA_RX_IRQ_EN_SET: u32 = 0xd4c, unordered;
        /// RX DMA. Mask interrupts.
        SE_DMA_RX_IRQ_EN_CLR: u32 = 0xd50, unordered;
        /// RX DMA. Transferred bytes.
        SE_DMA_RX_LEN_IN: u32 = 0xd54, unordered;
        /// RX DMA. Reset state machine.
        SE_DMA_RX_FSM_RST: u32 = 0xd58, unordered;
        /// RX DMA. Maximum burst length.
        SE_DMA_RX_MAX_BURST: u32 = 0xd5c, unordered;
        /// RX DMA. Flush received bytes.
        SE_DMA_RX_FLUSH: u32 = 0xd60, unordered;
        /// GSI event enables.
        SE_GSI_EVENT_EN: u32 = 0xe18, unordered;
        /// Top-level interrupt enables.
        SE_IRQ_EN: u32 = 0xe1c, unordered;
        /// TX FIFO geometry.
        SE_HW_PARAM_0: u32 = 0xe24, unordered;
        /// RX FIFO geometry.
        SE_HW_PARAM_1: u32 = 0xe28, unordered;
        /// Sequencer implementation.
        SE_HW_PARAM_2: u32 = 0xe2c, unordered;
        /// AHB clock gates.
        SE_DMA_GENERAL_CFG: u32 = 0xe30, unordered;
        /// Active DMA state machines.
        SE_DMA_DEBUG_REG0: u32 = 0xe40, unordered;
    }
}
/// I²C SCL timing counters.
pub const SE_I2C_SCL_COUNTERS: hw::Reg<u32> = SE_SPI_DELAY_COUNTERS;
/// UART CTS and parity.
pub const SE_UART_TX_TRANS_CFG: hw::Reg<u32> = SE_SPI_TRANS_CFG;
/// UART character size.
pub const SE_UART_TX_WORD_LEN: hw::Reg<u32> = SE_SPI_WORD_LEN;
/// UART stop bit field.
pub const SE_UART_TX_STOP_BIT_LEN: hw::Reg<u32> = SE_SPI_TX_TRANS_LEN;
/// UART TX byte count.
pub const SE_UART_TX_TRANS_LEN: hw::Reg<u32> = SE_SPI_RX_TRANS_LEN;
