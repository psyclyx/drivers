# pure-dsc

VESA DSC 1.1 and 1.2 RGB888 parameter sets at 8 compressed bits per
pixel. Computes rate-control delays, slice geometry, chunk size and
scaling intervals, with separate pre-SCR and 1.2 RGB range tables.
See Linux `drivers/gpu/drm/display/drm_dsc_helper.c` and
`include/drm/display/drm_dsc.h`.

T1 compares both slice sizes in the GS CM4 driver, arbitrary dimensions,
mux alignment, signed range encodings, reserved fields and payload
round trips. Three T3 Kani harnesses cover geometry, chunk size and signed fields.
No chroma subsampling, partial slices, pixel encoder or decoder.
