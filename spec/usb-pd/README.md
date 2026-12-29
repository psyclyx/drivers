# halos-usb-pd

USB Power Delivery over a 30-byte controller window. Headers, control
and data packets, SOP destinations, per-destination message IDs, PD 3
chunking, SPR fixed, battery, variable and PPS supplies and requests.
Uses the USB Power Delivery specification and Linux
`include/linux/usb/pd.h`. See also `drivers/usb/pd/policy_engine.c`
in the Qualcomm tree.

Use `caps::Caps` to validate local tables and omit APDOs for PD 2.0.
A local list begins with a fixed vSafe5V object. `caps::first` only
checks that prefix in a received list so unknown APDOs do not change
the indices of other offers. `caps::Rdo` validates partner requests,
including the optional unchunked and EPR capability flags. Operating
values must fit the advertised limits. A mismatch can declare a higher
need. The caller still applies cable, thermal and source power limits.

`status` handles alerts, status, PPS telemetry and the Source PDP from
Source Capabilities Extended. `vdm` covers structured identity and
marked cable current, SVID and mode discovery, entry, exit, attention
and vendor commands. Refer to Linux `usb/pd_vdo.h`, `pd_ext_sdb.h` and
`pd_ado.h`. Power sequencing and timers live in `halos-charger`. This
codec excludes giveback requests, EPR contracts and unchunked messages
larger than a controller window.

Fifteen T1 property and boundary tests cover wire bytes, chunk assembly,
ID filtering, offer order, requests, partner status and marked cables.
Six T3 Kani harnesses cover header and VDM encoding, ID advancement,
PDO round trips, operating current bounds and PPS telemetry.
