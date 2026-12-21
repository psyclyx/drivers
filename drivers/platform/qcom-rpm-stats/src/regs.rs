//! Register windows from soc_sleep_stats.c, rpm_master_stat.c and boot_stats.c.
hw::regs! {
    /// Firmware pointers.
    pub map DIRECTORY {
        /// RPMh sleep record offset.
        RPMH_OFFSET: u32 = 0x04, unordered;
        /// RPM sleep record offset.
        RPM_OFFSET: u32 = 0x14, unordered;
    }
}
hw::regs! {
    /// Mapped sleep records.
    pub map RECORDS {
        /// Sequence of two or three sleep counter blocks.
        ENTRY: u32 = 0x00, region, unordered;
    }
}
hw::regs! {
    /// Per-master message RAM.
    pub map MASTERS {
        /// Application or subsystem status records at a firmware stride.
        MASTER: u32 = 0x00, region, unordered;
    }
}
hw::regs! {
    /// Bootloader time markers.
    pub map IMEM {
        /// Boot start.
        BOOTLOADER_START: u32 = 0x00, unordered;
        /// Boot end.
        BOOTLOADER_END: u32 = 0x04, unordered;
        /// Display event.
        BOOTLOADER_DISPLAY: u32 = 0x08, unordered;
        /// Kernel loading time.
        BOOTLOADER_LOAD_KERNEL: u32 = 0x0c, unordered;
        /// Kernel load start event.
        BOOTLOADER_LOAD_KERNEL_START: u32 = 0x10, unordered;
        /// Kernel load end event.
        BOOTLOADER_LOAD_KERNEL_END: u32 = 0x14, unordered;
    }
}
hw::regs! {
    /// Sleep clock.
    pub map MPM2 {
        /// Sleep clock ticks.
        SCLK: u32 = 0x00, unordered;
    }
}
