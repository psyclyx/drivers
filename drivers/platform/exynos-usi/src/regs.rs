//! linux: Google soc/gs/drivers/{i2c/busses/i2c-exynos5.c,
//! spi/spi-s3c64xx.c, tty/serial/exynos_tty.c}, include/linux/serial_s3c.h.
hw::regs! {
    /// Common USIv2 registers
    pub map USI {
        /// Active-high port reset.
        USI_CON: u32 = 0xc4, unordered;
        /// Hardware clock gating.
        USI_OPTION: u32 = 0xc8, unordered;
    }
}
hw::regs! {
    /// HSI2C automatic mode
    pub map HSI2C {
        /// Direction, role and software reset.
        HSI2C_CTL: u32 = 0x00, unordered;
        /// FIFO thresholds.
        HSI2C_FIFO_CTL: u32 = 0x04, unordered;
        /// Trailing byte count.
        HSI2C_TRAILING_CTL: u32 = 0x08, unordered;
        /// Interrupt enables.
        HSI2C_INT_ENABLE: u32 = 0x20, unordered;
        /// Transfer status and W1C.
        HSI2C_INT_STATUS: u32 = 0x24, unordered;
        /// FIFO levels.
        HSI2C_FIFO_STATUS: u32 = 0x30, unordered;
        /// TX byte.
        HSI2C_TX_DATA: u32 = 0x34, unordered;
        /// RX byte.
        HSI2C_RX_DATA: u32 = 0x38, unordered;
        /// Automatic mode and filter.
        HSI2C_CONF: u32 = 0x40, unordered;
        /// Automatic transfer.
        HSI2C_AUTO_CONF: u32 = 0x44, unordered;
        /// Timeout enable.
        HSI2C_TIMEOUT: u32 = 0x48, unordered;
        /// Bus state.
        HSI2C_TRANS_STATUS: u32 = 0x50, unordered;
        /// Start hold time.
        HSI2C_TIMING_FS1: u32 = 0x60, unordered;
        /// SCL high and low.
        HSI2C_TIMING_FS2: u32 = 0x64, unordered;
        /// Divider.
        HSI2C_TIMING_FS3: u32 = 0x68, unordered;
        /// Target and master ID.
        HSI2C_ADDR: u32 = 0x70, unordered;
    }
}
hw::regs! {
    /// S3C64XX SPI controller
    pub map SPI {
        /// Channels and polarity.
        S3C64XX_SPI_CH_CFG: u32 = 0x00;
        /// Bus width, DMA and trailing count.
        S3C64XX_SPI_MODE_CFG: u32 = 0x08, unordered;
        /// Manual CS.
        S3C64XX_SPI_SLAVE_SEL: u32 = 0x0c, unordered;
        /// Interrupt enables.
        S3C64XX_SPI_INT_EN: u32 = 0x10, unordered;
        /// Levels and errors.
        S3C64XX_SPI_STATUS: u32 = 0x14, unordered;
        /// TX byte.
        S3C64XX_SPI_TX_DATA: u32 = 0x18, unordered;
        /// RX byte.
        S3C64XX_SPI_RX_DATA: u32 = 0x1c, unordered;
        /// Packet length and enable.
        S3C64XX_SPI_PACKET_CNT: u32 = 0x20, unordered;
        /// Error acknowledgement.
        S3C64XX_SPI_PENDING_CLR: u32 = 0x24, unordered;
        /// Byte lanes.
        S3C64XX_SPI_SWAP_CFG: u32 = 0x28, unordered;
        /// Feedback delay.
        S3C64XX_SPI_FB_CLK: u32 = 0x2c, unordered;
    }
}
hw::regs! {
    /// Exynos UART, reg-io-width 4
    pub map UART {
        /// Line control.
        S3C2410_ULCON: u32 = 0x00, unordered;
        /// TX and RX modes.
        S3C2410_UCON: u32 = 0x04, unordered;
        /// FIFO control.
        S3C2410_UFCON: u32 = 0x08, unordered;
        /// Modem control.
        S3C2410_UMCON: u32 = 0x0c, unordered;
        /// TX and RX status.
        S3C2410_UTRSTAT: u32 = 0x10, unordered;
        /// Line errors.
        S3C2410_UERSTAT: u32 = 0x14, unordered;
        /// FIFO levels.
        S3C2410_UFSTAT: u32 = 0x18, unordered;
        /// TX byte.
        S3C2410_UTXH: u32 = 0x20, unordered;
        /// RX byte.
        S3C2410_URXH: u32 = 0x24, unordered;
        /// Baud rate divisor.
        S3C2410_UBRDIV: u32 = 0x28, unordered;
        /// Fractional divisor.
        S3C2443_DIVSLOT: u32 = 0x2c, unordered;
        /// Pending interrupt.
        S3C64XX_UINTP: u32 = 0x30, unordered;
        /// Interrupt mask.
        S3C64XX_UINTM: u32 = 0x38, unordered;
    }
}

/// Issue receive requests.
pub const S3C64XX_SPI_MODE_RXDMA_ON: u32 = 1 << 2;
/// Issue transmit requests.
pub const S3C64XX_SPI_MODE_TXDMA_ON: u32 = 1 << 1;
/// Four beats per request.
pub const S3C64XX_SPI_MODE_4BURST: u32 = 1;
/// Transmit channel.
pub const S3C64XX_SPI_CH_TXCH_ON: u32 = 1;
/// Receive channel.
pub const S3C64XX_SPI_CH_RXCH_ON: u32 = 1 << 1;
/// Last transmit bit shifted out.
pub const S3C64XX_SPI_ST_TX_DONE: u32 = 1 << 25;
/// Limit transfer to a packet.
pub const S3C64XX_SPI_PACKET_CNT_EN: u32 = 1 << 16;
/// Channel overrun or underrun.
pub const S3C64XX_SPI_FIFO_ERRORS: u32 = 0x3c;
