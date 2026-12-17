# Build 3: 6WB HUD on F16 (test/next as-is)

Base: upstream `test/next` 77e3480, no code changes. The verified mechanism
already exists upstream; nothing needed porting and no HUD code was guessed.

## Enablement (car)
1. Settings > Advanced: tick **"Show navigation in the 6WB Head-Up Display *"**
   (writes the `hud.on` flag; `*` = takes effect after a reboot).
2. Reboot the head unit.
3. Start Android Auto navigation. `nbt_cluster` mirrors guidance to the HUD
   terminal 82/02 (superfun2k26's mirror, car-confirmed on F11 6WB+HUD;
   discussion 47 F11/F10 reports). Default mode: cluster and HUD both.
4. Optional `hud.on` first line: `<device hex> <instance hex> <bitmaps 0|1> [both|hud|auto]`,
   default `0101 02 0`. `hud` = HUD only, `auto` = follow the HUD power state.

Note: the fork build's HUD toggle only refreshed the 6WB cluster because the
PR #73 base lacks this 82/02 model. On this branch the same menu row drives
the upstream mirror. If the HUD stays blank here, capture
`/fs/ram3/nbt-cluster.log` (HUD terminal answers/errors are logged) before
changing anything.
