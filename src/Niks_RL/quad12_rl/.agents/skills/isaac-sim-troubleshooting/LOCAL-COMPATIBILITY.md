# Local compatibility profile: Isaac Sim 4.5.0

The upstream skill is pinned to IsaacSim commit `7c206f75bdadd9e05fc457f19863ca4c3f0cb693` (main, fetched 2026-12-21; repository state identifies Isaac Sim 6.1.0). Installed runtime is Isaac Sim **4.5.0**, Kit/PhysX generation 106.5, on Ubuntu 22.04. Treat the upstream file as a diagnostic index, not a 4.5 procedure.

## Apply safely on 4.5

- Use the installed `/home/nikunj/isaac-sim` and `/home/nikunj/IsaacLab` paths and their logs. Do not assume `$ISAAC_SIM_DIR` shell contracts, a locally built Sim tree, Kit 110 APIs, or Isaac Sim 6 fixes exist here.
- Classify the stall first: process startup, extension loading, first shader/MDL compile, USD/stage loading, physics initialization/step, rendering, or shutdown. Read the matching Kit log and distinguish a first-run compile from a continuing deadlock using progress and process/resource evidence.
- For GPU OOM, inspect `nvidia-smi`/available VRAM and the first allocation failure; later illegal-access/PhysX errors may be fallout. Reduce environment count/render load or use CPU physics only when appropriate. This laptop's RTX 3050 has 4 GB VRAM; that is observed machine context, not a universal threshold.
- Verify a suspected fix using the smallest reproducible stage/task, exact command, and before/after log. Do not delete caches, change drivers/BIOS, kill broad process patterns, or edit user configuration without explicit instruction.
- Consult Isaac Sim 4.5 documentation/source and local installed APIs before recommending flags or extension names. If 4.5 evidence is unavailable, state uncertainty instead of copying a 6.x command.

Upstream license is Apache-2.0; see upstream skill metadata/source. This companion is a project compatibility note, not an upstream rewrite.
