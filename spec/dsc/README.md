# halos-dsc

VESA DSC 1.1 and 1.2 RGB parameter sets at 8 compressed bits per pixel,
for 8 bits per component and for 10 with `Profile::Deep`. Computes rate-control delays, slice geometry, chunk size and
scaling intervals, with separate pre-SCR and 1.2 RGB range tables.
See Linux `drivers/gpu/drm/display/drm_dsc_helper.c` and
`include/drm/display/drm_dsc.h`.

T1 compares both slice sizes in the GS CM4 driver, arbitrary dimensions,
mux alignment, the ten-bit panels of the OnePlus 15 (`sde_dsc_helper.c` in
its display driver), signed range encodings, reserved fields and payload
round trips. Three T3 Kani harnesses cover geometry, chunk size and signed fields.
No chroma subsampling, partial slices, pixel encoder or decoder.
