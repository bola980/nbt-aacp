# car-test-aio (single-flash car test, on test/next 77e3480)

All features default OFF; flip one at a time in Advanced, reconnect AA
(rotary-only forces reconnect itself; invert and mic read at session start).

- Rotary-Only Input (No Touch): descriptor omits TouchScreen. OFF = byte-identical descriptor.
- Invert AA rotary direction: flips only AA ROTARY_CONTROLLER delta. OFF = unchanged.
  CarPlay and native iDrive unaffected (no NBT_KNOB_INVERT).
- Noise-reduced AA microphone: natp MIC_Prepro + DSP, opt-in. OFF = upstream raw path.
- 6WB HUD: upstream test/next 82/02 path, existing "Show navigation in the
  6WB Head-Up Display" checkbox (hud.on). OFF = no HUD mirror sends.

No fork SLI scanner, no fork cluster/HUD layers in this branch.
