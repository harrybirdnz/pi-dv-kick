# pi-dv-kick

LD_PRELOAD shim that unwedges the vc4 HVS channel stall behind the
LibreELEC "dv" build's Dolby Vision P7 FEL seek deadlock
(https://github.com/dangerouslaser/libreelec-rpi-dv/issues/2).

Intercepts `drmModeAtomicCommit` and:
1. watches for a blocking commit stuck > 3 s, and
2. arms a CRTC off/on kick after any `DRM_MODE_ATOMIC_ALLOW_MODESET`
   commit (the DV tunnel re-Configure stages one per flush).

The kick resets the HVS channel, which provably re-arms it
(LACT advances, flips resume). Proof-of-concept for the Kodi patch.
