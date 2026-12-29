# halos-scanout

Shared framebuffer and display-layer inputs for DMA engines and mixers.
Uses DRM pixel and rectangle conventions from `fb` with YUV sampling,
per-plane DMA ranges, color interpretation, scaling and reflections.
The caller owns the display memory through retirement. `Plane::prepare`
and `complete` adapt noncoherent DMA buffers. Drivers accept segment
descriptors and issue fences at hardware ownership transitions.

Property tests compare byte bounds and scaling against direct arithmetic.
Kani checks address wrapping, chroma alignment and rotated dimensions.
Compressed storage and hardware-specific limits belong to the consuming driver.
