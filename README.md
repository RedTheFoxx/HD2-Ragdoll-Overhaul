# HD2 Ragdoll Overhaul (v4.6.0)

32-bit C++ ASI plugin and reverse-engineering documentation for **Hidden & Dangerous 2: Sabre Squadron** (GOG *Courage Under Fire* client, `HD2_SabreSquadron.exe`), replacing the native 100 ms / 16-particle ragdoll pipeline with a continuous 120 Hz **17-rigid-body XPBD solver**, procedural **Euphoria-style biomechanical fall choreographies**, and `.4ds`-calibrated uniform self-collision.

> Intended for single-player use only — remove the ASI plugin before launching multiplayer.

## Key Features (v4.6.0)

- **Saved ragdoll poses** — Mode 3 converts bone rotations into native segment coordinates and synchronizes interpolation snapshots. When loading older saves, it corrects recognized XPBD poses in memory. The save format and game writer remain unchanged.

- **Obstacle response**. Contact frees a blocked limb while the other joints continue to track their procedural targets. Core impacts and lost footing end the opening. Ground motors yield to obstructions. Nearby sleeping XPBD bodies provide stationary support until the game releases them.
- **Procedural falls (Mode 3)**. Eligible characters start from their current pose. ProceduralPercent selects a short direction-dependent animation before XPBD takes over. The remaining falls use immediate physics. Vehicle handling stays with the game. Mode 3 ignores HybridPercent.
- **Dying movements on the ground (ReactionMode 3)**. Supported bodies make up to three slow, unmistakable contractions with passive muscular release: hit-zone-aware wound clutching (`CLUTCH`), stronger torso rolling (`ROLL`), fetal curling (`CURL`), leg drawing (`DRAW`), arm clenching (`CLENCH`), flexion (`FLEX`), and extension (`EXTEND`). No kicking or convulsions, and nothing replays on wake.
- **Passive soft-tissue joint elasticity**. All 16 joints include outer-range ligament/tendon/skin elastic recoil (strongest on the shoulders, elbows, and wrists, with coupled shoulder abduction/extension limits), keeping limbs heavy and natural in mid-range while rebounding off extreme angles instead of pinning dead.
- **17-Body / 16-Joint 6-DOF XPBD Solver**: Simulates pelvis, abdomen, thorax, neck, head, arms, forearms, hands, thighs, shins, and feet (~84 kg anatomical mass distribution and principal inertia tensors) at fixed `120 Hz` substeps with quaternion interpolation and native `I3D_frame` 23-bone hierarchical skinning (`S_matrix`, no `t=0` pop).
- **Uniform-Calibrated Self-Collision (104 pairs)**: Separates `.4ds`-measured uniform thickness `selfRadius` (jackets, winter greatcoats, trousers, boots) from the 30 floor/wall contact probes (zero hovering), adds wool-on-wool cloth static friction, tightened compliance (`alphaTilde = 3.0e-5 / h^2`), and gradual `selfSlack` release for close starting poses (e.g. hands gripping a rifle).
- **Procedural Active Fall Choreographies & Reflexes**: Hit-zone specific collapses (`ARCH_DROP` on headshots, directional `ARCH_STAGGER` capture-point steps, `ARCH_KNEE`, `ARCH_SPIN`, `ARCH_FOLD`, `ARCH_BLAST`), catch-fall ground bracing, viscoelastic ledge/wall hand grips, local Coulomb ground friction, native thud sound triggers (`0x7CE260`) & native blood pool decals on settle (`0x7B3C20` with synced `P[0..2]` surface normals), water buoyancy + dry-exit recovery, energy-based sleeping, and late wake-on-shot/blast support (`lastWakeAge` / `wokenFromSleep`).

## Repository Structure

```text
.
├── plugin/
│   ├── src/              # C++17 32-bit ASI plugin headers & hooks
│   │   ├── math3d.h
│   │   ├── rigid_skeleton.h
│   │   ├── euphoria.h
│   │   ├── procedural_fall.h
│   │   ├── ground_motion.h
│   │   ├── obstacles.h
│   │   ├── xpbd_solver.h
│   │   ├── skinning_bridge.h
│   │   ├── motion.h      # Legacy Verlet v3 modifier
│   │   ├── dynamics.h    # Legacy Euphoria forces
│   │   └── plugin.cpp    # Detours, INI loader, 13 callsite hooks
│   ├── config/           # Default HD2.RagdollOverhaul.ini
│   ├── tests/            # Unicorn x86 emulation + C++ numerical/collision suites
│   ├── build.sh          # Cross-compiles 32-bit Windows PE DLL/ASI via ziglang cc
│   ├── test.sh           # Runs integration.py + stress.cpp + stress_rb.cpp
│   ├── installer.sh      # Local GOG/Lutris install, upgrade, profile & uninstall helper
│   └── README.md         # Detailed French documentation for the plugin & INI options
├── controles/            # Clean Python Unicorn/DTA inspection scripts & extracted proof logs
└── Ragdolls-HD2.md       # Technical reverse-engineering report of HD2's native ragdoll engine
```

## Build & Verification

Requires [`uv`](https://docs.astral.sh/uv/) (automatically provisions Python 3.12, `ziglang==0.14.1`, `pefile`, and `unicorn`) and a C++17 host compiler:

```bash
cd plugin
bash build.sh    # Builds dist/scripts/HD2.RagdollOverhaul.asi (-target x86-windows-gnu -Wall -Wextra -Werror)
bash test.sh     # Runs 22 Unicorn x86 tests (needs GOG HD2 exe/LS3DF.dll) + stress + stress_rb
```

To run only the standalone C++ physics and anatomical regression suites without game binaries:

```bash
c++ -std=c++17 -Wall -Wextra -Werror -O2 plugin/tests/stress.cpp -o /tmp/stress && /tmp/stress
c++ -std=c++17 -Wall -Wextra -Werror -O2 plugin/tests/stress_rb.cpp -o /tmp/stress_rb && /tmp/stress_rb
```

## Installation

1. Copy `dist/scripts/HD2.RagdollOverhaul.asi` and either `dist/scripts/HD2.RagdollOverhaul.ini` (`naturel`) or `dist/profiles/expressif.ini` into your game's `scripts/` folder alongside the ASI loader (`d3d8.dll`), or run:
   ```bash
   HD2_DIR="/path/to/Hidden and Dangerous 2" bash plugin/installer.sh install expressif
   ```
2. Check `scripts/HD2.RagdollOverhaul.log` after running a mission for `HD2 Ragdoll Overhaul 4.6.0 | mode=3`, `SHA256 OK`, and `ready: 13 calls`.

## License

Licensed under the [MIT License](LICENSE).
