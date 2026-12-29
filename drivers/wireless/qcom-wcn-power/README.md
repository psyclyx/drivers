# halos-qcom-wcn-power

## Scope and Linux files

Power control of a Qualcomm WCN786x (Peach) WLAN and Bluetooth combo
chip, as wired in the OnePlus 15. Model-only: nothing here has run on
the phone. This is a new crate. `qcom-icnss` controls an integrated WLAN
subsystem over QMI and has no enable lines, and the UART power pulses in
`hci-uart` belong to the WCN3990.

Sources are in the OnePlus SM8850 vendor tree, under
`qcom/opensource`:

| File | Used for |
| --- | --- |
| `wlan/platform/cnss2/power.c` | `cnss_vreg_on_single`, `cnss_vreg_off_single`, `cnss_vreg_unvote_single`, `cnss_select_pinctrl_state`, `cnss_power_on_device_host`, `cnss_power_off_device_host`, `cnss_aop_update_mode`, `cnss_aop_pdc_reconfig`, `cnss_aop_set_vreg_param`, `cnss_aop_ol_cpr_cfg_setup` |
| `wlan/platform/cnss2/pci.c` | power cycles in `cnss_qca6290_powerup`, `cnss_pci_assert_host_sol`, `cnss_setup_bus_bandwidth` |
| `wlan/platform/cnss2/main.c` | `cnss_dev_sol_handler` |
| `bt-kernel/pwr/btpower.c` | `platform_vregs_info_peach`, `vreg_configure`, `vreg_disable`, `platform_regulators_pwr`, `bt_configure_gpios`, `bt_aop_pdc_reconfig` |

`canoe` holds the values of the phone's device tree (project 24831,
nodes `qcom,cnss-peach@b0000000` and `wcn786x`).

## Layout and ownership

- `board` is the platform interface: supply consumers, lines, AOP
  channel, clock and interconnect. The phone's BT_EN sits on a PMIC, so
  line access is async.
- `aop` formats requests for the always-on processor and turns the
  firmware's PMU voltages into regulator settings.
- `ctrl` owns the order and records each vote before requesting it.

One `Controller` owns both radios. BT_EN may only rise 100 ms after both
enables went low, and the last WLAN recovery attempt lowers BT_EN. Put
the controller behind an async lock. The caller owns regulators, pin mux
and wake routing, the interrupt of the device sign-of-life line, the
PCIe link and the firmware.

Differences from the kernel, all on purpose:

- A failed start lowers the enable line before withdrawing supplies.
  The kernel leaves it to the next attempt.
- Off withdraws a consumer's whole request. The kernel keeps a voltage
  ceiling on the disabled supply.
- A WLAN power cycle that lowers BT_EN is reported as
  `State::Reset` on the Bluetooth side. The kernel does not tell.
- Failed withdrawals stay on record and can be repeated.

As in the kernel, supplies are withdrawn even if the enable line could
not be lowered.

## Lifecycle

| Stage | API |
| --- | --- |
| configure | `configure` once per boot, `reclaim` for a radio left on |
| start | `wlan_on`, then release PERST. `bluetooth_on`, then open the UART |
| run | `wlan_ready` on firmware ready, `trim`, `bandwidth` |
| idle | `bluetooth_retain` |
| recover | `retrain` after a link failure, `host_sol` with the link down |
| stop | `wlan_off`, `bluetooth_off` |

After any error or a dropped future recover the platform providers and
call the matching `off`. It is idempotent and repeats only what is still
held.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Voltage corrections, plan bounds | T1/T3 | One property, three Kani harnesses |
| Sequences on the phone's values | T2 | Order, delays, retention, retries, sign of life, AOP texts, interconnect votes, refusal at every start step |
| Any order of operations | T2 | Property over 1 to 23 calls with an optional refusal. Checks supply-before-enable and the discharge time |
| Removal and cancellation | T2 | Both at each of 94 platform operations. All votes recovered |
| Lines on a TLMM controller | T2 | Fence and sync audits, removal at all 84 register accesses |

19 tests. `qcom_wcn_power_wasm_demo` starts both radios, recovers a link
and stops. The criterion target builds. No measurements.

Debug x86-64 futures on the model take 616 bytes for `wlan_on` and
`bluetooth_on`, 576 for `wlan_off`, 568 for `bluetooth_off`, 672 for
`retrain`, 1128 for `trim`, 384 for the two relaxations and at most 256
for the rest. The controller takes 280 bytes.

## Integrating

Implement `Board` with one regulator consumer per plan index and radio.
`regulator::demand::Consumer` providers take the requests unchanged. Map
the lines to the pin controllers, and send AOP texts padded to 64 bytes.
Then follow the lifecycle table. `ath11k` drives the chip once the link
is up. It expects a freshly powered chip on Peach and issues no software
reset.

## Known gaps

- `ath11k` does not decode the `ol_cpr_cfg` part of the WLFW capability
  reply, so the caller has to supply the pins for `trim`.
- Lost-phone beacon mode (the `fmd` SDAM cells, the wlan-aon supply and
  bt_rf_clk1), the UWB client and its access arbitration, and rfkill are
  left out. The phone's `wcn786x` node lists no UWB supplies.
- QCC2072 (Fig) power control with its direct CX line and SDAM state is
  left out, as are SCMI-managed power, M.2 delays, the XO clock line and
  the QCA6490 enable interlock. The phone uses none of them.
- `cnss-direct-link` and `cnss-vendor-wlan-wonder` hold an IOMMU map for
  an audio path and a software policy. No power sequence belongs to
  them.
- The model checks supply order and the discharge rule. It does not
  simulate regulators, the AOP or the radio.
