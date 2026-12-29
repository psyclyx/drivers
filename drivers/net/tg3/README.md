# halos-tg3

A pure, verified, `no_std` driver for the Broadcom Tigon3 Ethernet family
(BCM5701/5702/5703/5704 and the 5700 B-step, the 5701 A0 with its fix
firmware, 5705, 5714/5715/5780, 5750/5751/5752/5721, 5754/5755/5787,
5906, 5784/5764, 5761/5723, the 5785 and 57780 with their external PHYs,
5717/5718, 5719, 5720, 57765/57766/57785, 5762/5725/5727), on copper, TBI
fiber and MII SerDes ports, with standard and jumbo frames and firmware
TSO on the 5703/5704/5705. It is the
hardware knowledge of Linux `drivers/net/ethernet/broadcom/tg3.c` and
`tg3.h`: chip identification and the family flag ladder, the bootcode
handshake, the chip reset and its per-family quirks, NVRAM, the APE
management-processor locks and events, the copper PHY and autonegotiation
(with EEE), the TBI SerDes (hardware and software 1000BASE-X
autonegotiation) and the MII SerDes, the status block with tagged interrupts, the host send ring, the
standard and jumbo producer rings and the receive return ring, the TSO and checksum descriptor
encodings with the DMA hardware-bug tests, and the statistics registers,
expressed over plain data with every effect behind a trait the caller
implements. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the BCM5720, BCM5761, BCM5751, BCM5704S, BCM5714S and
BCM5906 models under `wasmtime`
(`drivers/net/tg3/model/examples/tg3_wasm_demo.rs`).

**QEMU emulates no Tigon3**, so there is no `boot-qemu` scenario: this
driver is tested against its model only (`drivers/net/tg3/model`). It has
not run on silicon.

## Scope

| Implemented | Where |
|-------------|-------|
| Register maps with Linux names: BAR0 (`TG3`: the configuration-space mirror, mailboxes at their low dword, MAC, every block `*_MODE`, host coalescing, buffer manager, DMA engines, GRC, NVRAM, OTP, CPMU, the PCIe port, the SRAM window; the interrupt mailboxes and `MISC_HOST_CTRL` `unordered`) and BAR2 (`TG3_APE`); NIC SRAM offsets, the bootcode magic values, `MiCom`/`NvramCmd` bitfields; the model imports them | `regs.rs` |
| `tg3_detect_asic_rev()` (the revision from `MISC_HOST_CTRL` or the product-id register `TG3PCI_PRODID/GEN2/GEN15_ASICREV` by device id, the 5752 A0 and 5717 C0 fix-ups) and the flag ladder as **one row per ASIC** (22 rows: `5705_PLUS` .. `5717_PLUS`, `CPMU_PRESENT`, TSO flavour, MSI/1-shot MSI, ring sizes, the std-ring post erratum, BD cache, buffer-manager watermarks, send/return RCB counts, NVRAM decoder, APE lock layout, whether brought up) resolved once with the revision exceptions (5719 A0 TSO and jumbo BD flag, 5750 C2 TSO bug, 5750 AX/BX MSI, 5717/5720 A0 statistics attention, 57765 A0, 5784/5761 AX clocks, 5762 A0 DSP, EEE capability) into a `Chip` | `chip.rs` |
| `tg3_pci_tbl` (96 rows, `PCI_DEVICE_SUB` rows first; `quirks_for(PciKey)`), `tg3_10_100_only_device()`, `subsys_id_to_phy_id` | `quirks.rs` |
| Send BD (`tg3_tx_set_bd()`), `tg3_start_xmit()`'s TSO encodings for `HW_TSO_1/2/3` (and the `TSO_BUG` refusal), checksum, VLAN, `TXD_FLAG_JMB_PKT`; `tg3_tx_frag_set()`'s hardware-bug tests (`SHORT_DMA_BUG`, 4 GiB crossing, the 5762 TSO window) and `dma_limit` splitting (5719 4 KiB, 57766 2 KiB) | `wire/tx.rs` |
| Receive BD in its posted and returned forms (`tg3_rx_prodring_alloc()`/`tg3_alloc_rx_data()`, `tg3_rx()`'s cookie, error, checksum and VLAN decisions) | `wire/rx.rs` |
| The host status block (`struct tg3_hw_status`) | `wire/status.rs` |
| `tg3_periodic_fetch_stats()`'s register list and `TG3_STAT_ADD32` | `wire/stats.rs` |
| NVRAM part decoders for every family (`tg3_get_nvram_info()`, `_5752_`, `_5755_`, `_5787_`, `_5761_`, `_5906_`, `_57780_`, `_5717_`, `_5720_` with the 5762 rows), `tg3_nvram_get_pagesize()`, the Atmel page translation (`tg3_nvram_phys_addr()`/`_logical_addr()`), image magic, `tg3_get_nvram_size()`'s size word, the MAC offsets and the three address sources | `wire/nvram.rs` |
| The old families: PCI-X (the capability Linux requires, `PCIX_MODE`, the function number from `PCI_X_STATUS`, relaxed ordering off and 2 KiB reads on 5703/5704), the 5703 latency timer, the 5704 A0 `RETRY_SAME_DMA` and BX `MSI_DATA` fixes, the MBUF/descriptor pools, the statistics block DMA (`HOSTCC_STATS_BLK_*`, the SRAM clear, `HOSTCC_STAT_COAL_TICKS` while the link is up), the mini ring off, the NIC ring addresses, `RCVLSC`/`DMAC`/`MBFREE` started and stopped, `MAC_MODE_LINK_POLARITY`, the 5703/5704 extra address slots, the 5700 BX doubled send mailbox, the 5701 write read-back (`tg3_write_flush_reg32()`), the PCI-X 5700/5701 configuration-space register and SRAM access ([`bus::Indirect`]), the 5701 serial EEPROM; the 5780 class (40-bit DMA, `MEMARB` kept, MSI restored after reset, jumbo standard buffers); the 5906 (VCPU halt/`DRV_RESET`, `VCPU_STATUS_INIT_DONE`, mailboxes behind `GRCMBOX_BASE`, the EPHY, the FET PHY's shadow registers, `ISO_PKT_TX`) | `chip.rs`, `ctrl.rs`, `bus.rs`, `regs.rs` |
| SerDes: `tg3_setup_fiber_phy()` with `tg3_setup_fiber_hw_autoneg()` (5704S, `SG_DIG_*`, `MAC_SERDES_CFG` workaround, parallel detection) and `tg3_setup_fiber_by_hand()`/`fiber_autoneg()`/`tg3_fiber_aneg_smachine()` (as a pure state machine), `tg3_init_bcm8002()`, `tg3_setup_fiber_mii_phy()` (5714S/5780S and 5717-class fiber ports, the 5719/5720 SGMII status, the 5714 `MAC_TX_STATUS` link), `tg3_serdes_parallel_detect()`, the timer's TBI and `USE_LINKCHG_REG` polling (`Controller::poll_link`), 1000BASE-X PAUSE | `serdes.rs`, `wire/serdes.rs` |
| PHY additions: `tg3_phy_reset_5703_4_5()` (the DSP test pattern, also on the 5705), the ADC and 5704 A0 bugs, the BCM5401 DSP init and link wait, the 5701 A0/B0 CRC workaround, the 5700/5701 LED mode, MI interrupts, the 5717-class SerDes early return | `phy.rs`, `ctrl.rs` |
| Jumbo frames: the jumbo ring of extended BDs (`RCVDBDI_JUMBO_BD` with `USE_EXT_RECV`, its NIC address where Linux sets it, its thresholds, jumbo buffer-manager watermarks), `RxQueue::with_jumbo`/`post_jumbo`/`fill_jumbo`, `Rx::Frame::ring`; the 5780 class's 9046-byte standard buffers | `rx.rs`, `wire/rx.rs`, `ctrl.rs` |
| Ring index arithmetic (window checks for the chip-reported consumer, handle completion, return-ring pending) | `ring.rs` |
| Send ring: a 512-BD `hw::DescRing` published through `MAILBOX_SNDHOST_PROD_IDX_0`, completion from the status block's `tx_consumer`, `tg3_tx_avail()` and the stop/wake thresholds | `tx.rs` |
| Standard producer ring (a `DescRing` whose head the return cookies advance, the 8-buffer post erratum) and the receive return ring, the two mailboxes | `rx.rs` |
| The status block value: tag, fence, indices; `tg3_poll_link()`'s acknowledge; `tg3_has_work()` | `status.rs` |
| The interrupt context: `tg3_interrupt_tagged()`/`tg3_interrupt()` (`PCISTATE_INT_NOT_ACTIVE`, the mailbox mask), `tg3_msi()`/`tg3_msi_1shot()`, `tg3_int_reenable()`, `tg3_disable_ints()` | `irq.rs` |
| `tw32_f()`, `tw32_wait_f()`, the NIC SRAM window (`tg3_read_mem()`/`tg3_write_mem()`) | `ctx.rs` |
| APE: `tg3_ape_lock_init()`, `tg3_ape_lock()`/`unlock()` (both register layouts, per-function bits, revoke on timeout), `tg3_ape_event_lock()`, `tg3_ape_send_event()`, `tg3_ape_driver_state_change()` (start, unload, WoL), the heartbeat | `ape.rs` |
| Bootcode: `tg3_write_sig_pre_reset()`/`_post_reset()`/`_legacy()`, `tg3_poll_fw()` (absent firmware reported once, as Linux), `tg3_stop_fw()`, `tg3_generate_fw_event()`, `tg3_wait_for_event_ack()` | `fw.rs` |
| NVRAM: arbitration, access enable, `tg3_nvram_exec_cmd()`, `tg3_nvram_read()`, the serial EEPROM fallback, `tg3_nvram_init()` with sizing | `nvram.rs` |
| PHY: MDIO through `MAC_MI_COM` under the APE PHY lock, the `AUX_CTRL`/DSP/shadow/clause-45 ports, `tg3_bmcr_reset()`, `tg3_phy_reset()` (5784 10 Mb/s RX-only fix, AX gigabit clock, OTP trims, APD, BER/jitter DSP fixes, extended packet length, FIFO elasticity, 5762 A0, auto-MDIX, wire speed), `tg3_phy_autoneg_cfg()` with EEE advertisement and the per-ASIC DSP taps, `tg3_phy_copper_begin()` (autonegotiation or forced speed through loopback), `tg3_phy_copper_an_config_ok()`, `tg3_setup_eee()`, `tg3_aux_stat_to_speed_duplex()`, the PHY id composition and known ids | `phy.rs` |
| `tg3_reset_hw()`'s mode words as pure functions (`rdmac_mode`, `WDMAC_MODE`, `tx_mode`, `rx_mode`, `MAC_TX_LENGTHS`, `TG3PCI_DMA_RW_CTRL` and `tg3_test_dma()`'s word, `grc_local_ctrl`, the coalesce mode, receive-rule count), `tg3_setup_rxbd_thresholds()`, `tg3_init_coal()`, the multicast hash | `mac.rs` |
| Control path: `Controller::new` (reads only), `init_pci` (configuration space), `probe` (`tg3_get_invariants()`'s register half, `tg3_get_eeprom_hw_cfg()`, APE windows, `tg3_pwrsrc_switch_to_vmain()`, the PHY flags of the family, `tg3_switch_clocks()`, `tg3_read_otp_phycfg()`, `tg3_mdio_init()`'s PHY address, NVRAM, tagged status, `tg3_phy_probe()`, the probe-time halt, DMA control), `read_mac_addr`/`set_mac_addr` (`tg3_get_device_address()`, `__tg3_set_mac_addr()`), `reset` (`tg3_halt()`, `tg3_abort_hw()`, `tg3_stop_block()`, `tg3_chip_reset()` with every quirk for the brought-up families), `up` (`tg3_start()`: APE start, `tg3_init_hw()`, `tg3_reset_hw()`, `tg3_rings_reset()`, `tg3_enable_ints()`), `check_link` (`tg3_setup_phy()`/`tg3_setup_copper_phy()`, flow control, EEE adjust, the `CLKREQ` bug, ASPM threshold), `down`, `recover` (`tg3_reset_task()`), `process_error` (`tg3_process_error()`), `fetch_stats`, `tick` (`tg3_timer()`: statistics, EEE LPI, APE heartbeat), receive filter, coalescing; `Timeouts` as `hw::Bound`s | `ctrl.rs` |
| The external PHYs of the 5785/57780 (`TG3_FLAG_USE_PHYLIB`): `tg3_mdio_init()` (wake, id, the phylib driver Linux binds, interface/`PHY_BRCM_*`/FET), `tg3_mdio_config_5785()` (`MAC_PHYCFG1/2`, `MAC_EXT_RGMII_MODE`, the `NIC_SRAM_DATA_CFG_4` RGMII straps), `tg3_phy_init()`, the drivers' `config_init`: `bcm54xx_config_init()` (BCM50610/50610M/57780: interrupt masks, RGMII mode, `bcm54xx_adjust_rxrefclk()`, clock delays, `bcm54xx_phydsp_config()` with the BCM50610 A0 workaround, LEDs, jumbo), `brcm_fet_config_init()` (BCMAC131), `rtl8211c_config_init()`, `rtl8211_config_aneg()`; generic clause 22 (`genphy_read_abilities()`, `genphy_config_aneg()`, `genphy_setup_forced()`, `genphy_read_status()`, `phy_resolve_aneg_linkmode()`), and `tg3_adjust_link()`; the 57780's PCIe fix-ups at reset | `phylib.rs`, `wire/phylib.rs`, `ctrl.rs` |
| On-chip CPU firmware from the caller's bytes: `struct tg3_firmware_hdr` and `tg3_request_firmware()`'s check as a pure codec (plus a scratch-bounds check Linux lacks), `tg3_halt_cpu()`, `tg3_load_firmware_cpu()`, `tg3_pause_cpu_and_set_pc()`, `tg3_load_5701_a0_firmware_fix()`, `tg3_load_tso_firmware()` (TX CPU on 5703/5704, RX CPU from the MBUF pool on the 5705 with the pool moved past it), the firmware-TSO BD encodings, `TSO_CAPABLE`'s effect on the 5705's DMA modes and `RCVLPC_STATSENAB_LNGBRST_RFIX` | `cpu.rs`, `wire/fw.rs`, `wire/tx.rs`, `ctrl.rs` |
| Errors as an `hw::errors!` vocabulary (`Wait`, `Invalid`, `Unsupported`, `Fault`) | `error.rs` |

### Linux files covered

* `tg3.h`: the register map, NIC SRAM layout, APE registers, BD and status
  block formats, `enum TG3_FLAGS` (as `Class`, `Chip` columns and
  `Detected`), `TG3_PHYFLG_*`, PHY ids.
* `tg3.c`: `tg3_pci_tbl`, `tg3_detect_asic_rev`, `tg3_get_invariants`,
  `tg3_get_eeprom_hw_cfg`, `tg3_phy_probe`, `tg3_mdio_init` (PHY address),
  `tg3_get_device_address`, `tg3_init_bufmgr_config`, `tg3_test_dma` (the
  control word), `tg3_init_coal`; `tg3_ape_*`; `tg3_write_sig_*`,
  `tg3_poll_fw`, `tg3_stop_fw`, `tg3_generate_fw_event`,
  `tg3_wait_for_event_ack`; `tg3_nvram_*`, `tg3_get_*_nvram_info`,
  `tg3_get_nvram_size`, `tg3_get_eeprom_size`; `__tg3_readphy`,
  `__tg3_writephy`, `tg3_phy_cl45_*`, `tg3_phydsp_*`, `tg3_phy_auxctl_*`,
  `tg3_phy_toggle_auxctl_smdsp`, `tg3_phy_shdw_write`, `tg3_bmcr_reset`,
  `tg3_phy_reset`, `tg3_phy_toggle_apd`, `tg3_phy_toggle_automdix`,
  `tg3_phy_set_wirespeed`, `tg3_phy_apply_otp`, `tg3_read_otp_phycfg`,
  `tg3_phy_autoneg_cfg`, `tg3_phy_copper_begin`,
  `tg3_phy_copper_an_config_ok`, `tg3_setup_eee`, `tg3_phy_eee_adjust`,
  `tg3_phy_eee_enable`, `tg3_setup_copper_phy`, `tg3_setup_flow_control`,
  `tg3_setup_phy` (copper); `tg3_switch_clocks`, `tg3_pwrsrc_switch_to_vmain`,
  `tg3_set_function_status`; `tg3_halt`, `tg3_abort_hw`, `tg3_stop_block`,
  `tg3_chip_reset`, `tg3_override_clk`/`tg3_restore_clk`,
  `tg3_save/restore_pci_state`; `tg3_start`, `tg3_init_hw`, `tg3_reset_hw`,
  `tg3_rings_reset`, `tg3_set_bdinfo`, `tg3_tx/rx_ret_rcbs_*`,
  `tg3_setup_rxbd_thresholds`, `__tg3_set_coalesce`, `__tg3_set_mac_addr`,
  `__tg3_set_rx_mode`, `tg3_enable_ints`, `tg3_disable_ints`,
  `tg3_int_reenable`, `tg3_has_work`; `tg3_interrupt(_tagged)`, `tg3_msi`,
  `tg3_msi_1shot`; `tg3_start_xmit`, `tg3_tx_set_bd`, `tg3_tx_frag_set`,
  the `tg3_4g_*` tests, `tg3_tx`, `tg3_tx_avail`, `tg3_rx`,
  `tg3_alloc_rx_data`, `tg3_recycle_rx`, `tg3_rx_prodring_alloc`,
  `tg3_poll_link`, `tg3_process_error`; `tg3_periodic_fetch_stats`,
  `tg3_timer` (statistics, EEE, APE heartbeat); `tg3_stop`,
  `tg3_reset_task`, `tg3_power_down_prepare` (the APE state only).
* `tg3.c` (phylib and firmware): `tg3_mdio_init`, `tg3_mdio_start`,
  `tg3_mdio_config_5785`, `tg3_phy_init`, `tg3_phy_start`,
  `tg3_adjust_link`, `tg3_pause_cpu`, `tg3_rxcpu_pause`, `tg3_halt_cpu`,
  `tg3_resume_cpu`, `tg3_fw_data_len`, `tg3_load_firmware_cpu`,
  `tg3_pause_cpu_and_set_pc`, `tg3_load_5701_a0_firmware_fix`,
  `tg3_load_tso_firmware`, `tg3_request_firmware`.
* `drivers/net/phy/broadcom.c`, `bcm-phy-lib.c`, `include/linux/brcmphy.h`:
  `bcm54xx_config_init`, `bcm54xx_adjust_rxrefclk`,
  `bcm54xx_config_clock_delay`, `bcm54xx_phydsp_config`,
  `bcm50610_a0_workaround`, `brcm_fet_config_init`, `bcm_phy_config_intr`,
  `brcm_fet_config_intr`, `bcm_phy_enable_jumbo`, the shadow/expansion
  accessors. `drivers/net/phy/realtek/realtek_main.c`:
  `rtl8211c_config_init`, `rtl8211_config_aneg`. `phy_device.c`:
  `genphy_*` above, `phy_resolve_aneg_linkmode`.

## Layout and ownership

```
src/
  lib.rs      public API; Layers, Who owns what, Concurrency, Waiting, Lifecycle, Wiring
  regs.rs     the TG3 and TG3_APE maps, bit masks, NIC SRAM layout
  wire/       tx, rx, status, stats, nvram: pure codecs and decisions
  chip.rs     revision decode and the per-ASIC info table
  quirks.rs   tg3_pci_tbl, subsys_id_to_phy_id
  ring.rs     index arithmetic
  tx.rs rx.rs status.rs irq.rs   data path and interrupt context
  ctx.rs ape.rs fw.rs nvram.rs phy.rs serdes.rs mac.rs ctrl.rs   control path
  phylib.rs   the 5785/57780's external PHYs (phylib's part)
  cpu.rs      the on-chip CPUs and firmware loads
  bus.rs      the PCI-X 5700/5701 register-access handle
  error.rs proofs.rs
tests/        bringup, datapath, faults, properties, families, serdes, jumbo, phylib, firmware, audit (+ common)
benches/      datapath (NopHal + ArrayMmio + HostDma)
model/        halos-tg3-model: BCM5720 (copper or fiber) / 5761 / 5751 / 5701 / 5701 A0 / 5703S / 5704 / 5704S / 5705 / 5714S / 5785 / 57780 / 5906
```

| Value | Context | Holds |
|-------|---------|-------|
| `Controller<M, F>` | control | BAR0/BAR2 handles, `Config`, `Chip`, `Detected`, `Phy` (and the 5785/57780's `ExtPhy`), the caller's firmware image `F`, `Modes` (register shadows), `Link`, station address, `State` |
| `StatusBlock<D>` | poll | the status block's memory |
| `TxQueue<D, M>` | transmit | the send ring and a BAR0 handle (its mailbox) |
| `RxQueue<D, M>` | receive | the standard and return rings and a BAR0 handle (two mailboxes) |
| `IrqHandle<M>` | interrupt | a BAR0 handle, `misc_host_ctrl`, tagged, 1-shot MSI |
| `Stats` | caller | the 64-bit totals `fetch_stats`/`tick` add into |

The queues get the status block's indices as plain data from whoever owns
the `StatusBlock` (`Status { tag, tx_consumer, rx_producer, .. }`), so the
three data-path values share nothing. Queues expose `state()` (indices);
`TxQueue::from_parts` rebuilds one from its buffer and state
(`DescRing::restore`); `into_buffer(s)` gives every `DmaBuffer` back.

Decisions recorded here because they differ from Linux's shape:

* **Attach reads the revision through BAR0's mirror** of
  `TG3PCI_MISC_HOST_CTRL` and the product-id register (Linux uses
  configuration-space reads; the registers are the same), so `new` needs
  no `PciConfig` and writes nothing. Linux's probe-time configuration
  writes are `init_pci`.
* **`take_irq` always reads `PCISTATE`.** Linux reads it only when the
  status tag has not moved; the interrupt handle owns no host memory, so it
  pays one uncached read per INTx interrupt. MSI parts use `take_msi`,
  which reads nothing (as `tg3_msi()`).
* **The receive path returns buffers by bus address.** Linux keeps
  `rx_std_buffers[]`; the driver reads the address back from the standard
  BD it wrote (synced for the CPU), and checks the cookie names the head of
  the standard ring (the chip consumes and returns in order on one return
  ring); a cookie that does not is `Rx::Foreign`, never a wrong buffer.
* **Linux's abort failures are ignored** in `reset`/`up` (`tg3_halt()`
  ignores `tg3_abort_hw()`), as are the APE PHY/GPIO lock results, the PHY
  reset in `tg3_reset_hw()`, the APE driver-state event, and an NVRAM lock
  never granted at init; each goes through `hw::ignore` and so is an
  `Event::Ignored` an observer sees. A vanished device is never ignored.
* **Each public control operation ends with a presence check**
  (`MISC_HOST_CTRL` all ones is `Gone`): a sequence that read garbage from
  a device leaving part-way never returns `Ok`.
* **`up` and `recover` fence at entry**: the caller's freshly zeroed or
  refilled rings are visible before the first register write (found by the
  fence audit; see below).
* **Firmware is the caller's bytes** (`Controller::with_firmware`, the file
  `firmware_needed()` names), held by the controller as `F: AsRef<[u8]>`
  and given back by `into_parts`; the crate contains no image. It is
  checked as `tg3_request_firmware()` does and, beyond Linux, refused when
  a word would land past the CPU's scratch (or, on the 5705, leave no MBUF
  pool). A 5701 A0 without a usable image fails `up` before any access
  (Linux fails `tg3_open()`); a 5703/5704/5705 without one runs without
  TSO (`Controller::tso()`), reported as an ignored `FirmwareStep`.
* **`TSO_CAPABLE` is a run-time decision** (`Controller::tso()`): the chip
  row keeps `Tso::Firmware`; the mode words are computed from the chip with
  the decision applied.
* **phylib is not ported, its effect is**: the PHY driver Linux would
  bind is a value (`wire::phylib::Driver`), its `config_init` a sequence
  here; the state machine is the caller's timer (`poll_link`, once a
  second, as phylib's `PHY_POLL`), which runs `genphy_read_status()` and
  `tg3_adjust_link()` on a change. `tg3_mdio_init()`'s bus scan runs at its
  place in probe (before the 10/100 decision, which a FET sets).
  Linux's quirks are kept: the switch in `tg3_mdio_init()` is on the bound
  *driver's* id, so an RTL8211C (`0x001cc913`, its own driver) gets no
  RGMII/LED setup while the RTL8211 driver (`PHY_ID_RTL8211C`'s value)
  does, and no driver carries `PHY_ID_RTL8201E`; `BRCM_PHY_REV()` is the
  driver's revision (0), so every BCM50610 takes the A0 workaround and the
  rev-3 CLK125 branch never runs; `tg3_phy_reset()` at open resets the
  external PHY after its `config_init`, as Linux does.
* `tg3_mdio_start()` (MDIO auto-polling off) now runs at probe for every
  part, as `tg3_mdio_init()` does.
* `00:10:18:00:00:00` (`tg3_is_default_mac_address()`) is returned like any
  other address; Linux then asks the platform, which is the caller's.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `ring` index arithmetic | T3 | Kani: `advance` accepts exactly the window and releases the distance (sizes 2..4096, all head/tail/new); `released` is "outside the window"; a frame is not done while in flight and is done once the consumer passes it; the return-ring pending count; proptests against a list model |
| `wire::tx` | T3 | Kani: BD round trip (all fields); the `dma_limit` split covers every segment up to 64 KiB with chunks in `9..=limit`, and sums exactly; `HW_TSO_3`'s header length survives the BD and the flags fit 16 bits; `HW_TSO_1/2` keep the MSS and `TSO_BUG` refuses exactly headers past 80 bytes; proptests and Linux examples |
| `wire::rx`, `wire::status`, `wire::stats` | T3 | Kani: return BD round trip and the verdict's invariants; the posted BD's cookie names its slot; status block round trip; `TG3_STAT_ADD32`'s carry is 64-bit wrapping addition (all inputs); proptests |
| `wire::nvram` | T3 | Kani: the AT45DB0x1B page translation inverts for every address below 4 MiB; MAC word round trips; proptests over every strap of every decoder; examples against `tg3.h`'s vendor codes |
| `phy` composition and decode | T3 | Kani: the PHY id composition is injective; `AUX_STAT` decode is total for a FET and exact otherwise |
| `chip` resolution | T3 | Kani: for every ASIC row and every revision of it, the std-ring post limit, ring sizes, jumbo flags and the BD replenish threshold are consistent; unit tests of the detection and every revision exception |
| `wire::serdes` (1000BASE-X) | T3 | Kani: one step of `tg3_fiber_aneg_smachine()` from any state and input reports done only from its terminal states, a reported link is a complete negotiation, an `ACK` first appears only entering ACK detection; the 1000BASE-X PAUSE resolution equals the IEEE table for every pair of advertisements; proptests: any valid partner word negotiates to link and decodes back, the resolution agrees with copper |
| Jumbo BD, family columns, 5700 polarity | T3 | Kani: the extended BD carries address, size, flags and a cookie naming its slot (extra address list zero); for every ASIC row and revision PCI-X, MBUF pools, 40-bit DMA, `GRCMBOX` mailboxes and the jumbo ring and its thresholds are consistent; `tg3_5700_link_polarity()` |
| `wire::fw` (firmware image), firmware TSO encodings | T3 | Kani: an image is accepted only if its `len` covers the payload, and then every word lands inside the 16 KiB scratch; the 5705's MBUF pool starts after the firmware on a 128-byte line, is never empty and ends where Linux's does; firmware TSO refuses IPv6 and (TSO_BUG) headers past 80 bytes, puts the option dwords in MSS 15:11 (5705) or `base_flags` 15:12 (5703/5704) within 16 bits; proptests of the parse against a header model |
| `wire::phylib` | T3 | Kani: `phy_resolve_aneg_linkmode()` picks a common mode no common mode beats; `tg3_mdio_init()`'s decisions are consistent for every PHY id (FETs on MII with auto power-down, RGMII only for the BCM50610(M)/RTL8211, LED modes only for the PHYs `tg3_mdio_config_5785()` names, Broadcom bindings ignore the revision); `tg3_adjust_link()`'s `MAC_MODE` changes only port and duplex, exactly as the link says; `tg3_mdio_config_5785()` on MII touches only the timeout bits; proptests (resolution against an ordered list, advertisement round trip, binding) and Linux examples |
| phylib parts, firmware loads | T2 | scenarios on the 5785 (BCM50610M over RGMII, BCMAC131 FET over MII, RTL8211, RTL8211C, the RGMII straps, forced 100 Mb/s, link loss and return through the timer), the 57780 (BCM57780, its PCIe fix-ups, recovery), no PHY on the bus; the 5701 A0 refused without its fix (before any access) or with a bogus image, running with it (both scratches checked word for word, traffic, reloaded by recovery); TSO firmware on a 5704's TX CPU and a 5705's RX CPU (pool moved, BD encodings, frames sent), none without an image, with ASF, with a wrong or oversized image (frames dropped by the model) |
| `bus::Indirect` | T1 | unit tests of the decision and the routing |
| `mac` mode words, `quirks` | T1 | unit tests against values worked from `tg3.c`, the multicast hash against `lib/crc32` |
| Data path (`TxQueue`, `RxQueue`, `StatusBlock`, `IrqHandle`) | T2 | scenarios against the model on three chips: single and multi-BD frames, offload flags in the BD, refusals that write nothing, ring full and drain, receive and repost, VLAN stripping, CRC errors, the MAC filter and multicast hash, the tagged interrupt protocol (mask, re-enable with the tag, a stale tag re-interrupts); proptests (random transmit batches and completions against a list model; random receive/repost schedules) |
| Control path | T2 | bring-up on three chips (attach writes nothing; probe reads bootcode config, NVRAM, PHY; tagged status reaches configuration space; the MAC from NVRAM and from the SRAM mailbox; halt posts `MAGIC1` before the reset and waits for the bootcode; gigabit link with GMII port mode; link loss and return through `SD_STATUS_LINK_CHG`); the APE on 5720 and 5761 (host segment, init count, start/unload, every lock released); ASF's pause and `DRV_STATE` handshake; faults: no bootcode (reported once, carries on), stuck MDIO (timeout naming `MiCom`, state `Failed`), NVRAM lock never granted (ignored, address from SRAM), buffer manager never enabled (`up` fails, `recover` succeeds), a block that will not stop (ignored by halt, bounded), an APE holding its locks, chip error through `SD_STATUS_ERROR` → `process_error`, a vanished device in the interrupt path |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean over bring-up, two rounds of traffic, a recovery and close, on the three chips, the 5720/5761 with the APE, the 5704, 5704S, 5714S, 5906, 5701, 5703S (software autonegotiation), a 5720 fiber port, the jumbo ring on a 5720 and a 5704, the 5785 (BCM50610M and BCMAC131), the 57780, and the firmware loads (5701 A0 fix, 5704 and 5705 TSO); surprise removal (BAR0, BAR2 and configuration space leaving together) at **every** access index of attach + probe + MAC + open + link check: 3931 (5720), 3056 (5761), 3093 (5751), 4439 (5720 + APE), 3219 (5761 + APE), 7929 (5704), 7883 (5704S), 3001 (5714S), 643 (5906), 6613 (5701), 3045 (5720 fiber), 3933 (5720 jumbo), 7932 (5704 jumbo), 3105 (5785 BCM50610M), 3001 (5785 BCMAC131), 3067 (57780), 23336 (5701 A0 + fix), 16263 (5704 + TSO firmware), 5651 (5705 + TSO firmware) runs (one thread per variant), each `Gone` or `Ok` with no read lost, none hung |
| Everything | T0 | `forbid(unsafe_code)`, clippy clean, builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the model and demo build for `wasm32-wasip1` and run under wasmtime |

Counts: 64 unit tests (22 of them proptests), 75 integration tests (3
proptests; `phylib` and `firmware` new) and 3 model tests; **30 Kani harnesses**
(`scripts/kani.sh -p tg3`). Miri: the unit tests pass under
`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-tg3 --lib`
(isolation off for proptest's failure persistence).

### What the audits and proofs found

* **Model enforcement, 5701:** `Hw::rmw()` wrote without the read-back
  the 5701 needs (`MEMARB_MODE`, `BUFMGR_MB_POOL_ADDR` lost as
  back-to-back writes); `rmw` now goes through the flushing write.
* **Removal sweep:** a function leaving during `init_pci()`'s PCI-X
  capability walk reported `NoPcix`; it is now `Gone`.
* **Linux difference fixed:** the 5705 did not take
  `tg3_phy_reset_5703_4_5()`, and the jumbo BD threshold was a constant
  rather than `tg3_setup_rxbd_thresholds()`'s.

* **Fence audit:** `recover` after the caller reset and refilled the
  receive rings wrote `TG3PCI_MEM_WIN_BASE_ADDR` (the first `tg3_write_mem()`
  of the halt) with the zeroed return ring and the new standard BDs not yet
  ordered. `up` and `recover` now issue `Fence::DmaWrite` at entry; the
  audit is the regression test.
* **Kani:** Linux's NVRAM address translation uses the AT45DB0x1B's 9-bit
  page position for every Atmel part the 5752/5755/5787 decoders mark
  buffered flash, including 528-byte pages, whose offsets need 10 bits: for
  those, `tg3_nvram_phys_addr()` is not invertible (an offset past 511
  lands in the next page). The translation is kept as Linux has it; the
  harness proves the 264-byte case.

### Control-future sizes

Measured by `faults.rs::control_futures_are_send` (x86_64, `NopHal`,
`PresetMmio`, `HostDma`): `probe` 1408 bytes, `read_mac_addr` 592,
`reset` 784, `check_link` 1656, `tick` 848, `poll_link` 1728, `down` 816,
`up` 2168, `recover` 2120. All are `Send` over `Sync` effects.

## Performance

Data-path methods are `#[inline]`, allocation-free and never wait: a
transmit is one BD write per segment (more only under `dma_limit`), one
fence and one mailbox store; completion is window arithmetic on an index
from the status block; a receive is a fence, one 32-byte BD read, an
8-byte address read and the verdict; a pass ends with one fence and at
most two mailbox stores. The status snapshot is an 80-byte sync, a tag
load, a fence and four loads. `benches/datapath.rs` (`tx_transmit`,
`status_read`, `rx_receive_post`) compiles in the gate; no numbers have
been measured.

## Integrating

See the "Wiring it into a kernel" sketch in `lib.rs`. In short: `Config::for_pci(PciKey::read_from(&pci))`,
`Controller::new(bar0, Some(bar2), cfg)`, `init_pci`, `probe`,
`read_mac_addr` + `set_mac_addr`, then per open a `StatusBlock`,
`ctrl.tx_queue(..)`, `ctrl.rx_queue(..)` filled with `rx_pending` buffers
of `RX_STD_MAP_SZ` bytes, and `up`. The poll loop reads the status block,
completes and receives with its indices, hands `SD_STATUS_ERROR` and
`SD_STATUS_LINK_CHG` to the control context, and re-enables the interrupt
with the snapshot's tag. Call `tick` once a second.

## Known gaps

* **phylib parts:** PHY interrupts (phylib runs these PHYs polled; so
  does this driver), EEE advertisement over clause 45
  (`genphy_c45_an_config_eee_aneg()`), master/slave reporting, the
  BCM50610 rev-3 CLK125 branch Linux never reaches, `PHY_ERROR` on a
  master/slave failure (reported as link down), Wake-on-LAN/suspend
  (`bcm54xx_suspend()`), and the 5785 FET loopback of the self-test.
  Modelled PHYs answer the generic clause-22 registers, the Broadcom shadow
  and expansion registers and the FET shadow bank.
* **Old-family gaps:** the 5700/5701 probe-time DMA test
  (`tg3_test_dma()`'s write/read through the NIC's DMA descriptors, which
  picks a 16-byte write boundary on a corrupting bridge) is not run: the
  computed `DMA_RW_CTRL` is used. Host-bridge quirks Linux finds by
  scanning the PCI bus (`ICH_WORKAROUND`, `5701_DMA_BUG`,
  `MBOX_WRITE_REORDER`, the ServerWorks EPB 40-bit limit) are the
  caller's: it knows its bridges. The 5700 and BCM5401/BCM8002 paths are unit-tested only (no
  model); the PCI-X target-bug write routing (`bus::Mode::regs`) is
  tested on a log, not a modelled 5700 BX.
* **SerDes gaps:** the status-block `LINK_CHG` rewrite Linux does inside
  `tg3_setup_fiber_phy()` is the poll owner's (it acks the change);
  SGMII (copper behind a 5719/5720 SerDes) is decoded but not modelled.
* **One vector**: no MSI-X multi-vector, RSS or TSS (the extra vectors'
  mailboxes are zeroed as Linux does); MSI and INTx only.
* **Firmware downloads**: the 57766 EEE patch (Linux's fragmented image
  format; a 57766 without NVRAM runs without it, as Linux does when the
  download fails). The model checks a loaded image word for word and its
  start address, not what the code would do; it does not segment TSO
  frames (it records them, and drops them when no TSO firmware runs).
* **Non-tagged status** (the 5788 board): `StatusBlock::clear_updated` and
  `IrqHandle::enable(0)` follow `tg3_poll()`, but `tg3_int_reenable()`'s
  "work pending, kick `HOSTCC_MODE_NOW`" is the caller's.
* Not ported: PTP/hardware timestamps, Wake-on-LAN power-down beyond the
  APE state (`tg3_power_down_prepare()`), `tg3_phy_pull_config()` (link
  flap avoidance with ASF keeps Linux's EEE reset path only), the APE
  scratchpad/hwmon, VPD and firmware version strings, NVRAM writes, ethtool
  self-tests and loopback, `tg3_chk_missed_msi()`, the transmit-reorder
  recovery (`TX_RECOVERY_PENDING`), the ASF heartbeat.
* The DMA hardware-bug workaround (`tigon3_dma_hwbug_workaround()`, a copy
  into one fresh buffer) is the caller's: `TxError::HwBug` says when.
* The model: one link partner (all modes, PAUSE, optional EEE; a clause-37
  partner on TBI ports that always negotiates), no TSO
  segmentation or transmit checksum computation, statistics for frames and
  octets only, the APE answers events after 20 µs.
