# flex-contact-bench — deformable / flexible-body contact benchmark (MuJoCo flex, Newton VBD)

**What this is** — a small CPU-runnable benchmark companion to
[`nist-atb1-contact-bench`](https://github.com/chenzx1300/nist-atb1-contact-bench)
(rigid peg-in-hole). Here the question is the same, on **flexible bodies**:
for seal / clip insertion into tight features, how much penetration does the
*contact model* allow — soft penalty contact vs. barrier / IPC-style contact —
and does changing the solver help?

Three sub-benchmarks:

| id | task | engine | contact models compared |
|---|---|---|---|
| **F1** | MuJoCo official `model/flex/rj45.xml` (3D flex latch into socket, flex particle radius 60 µm) | MuJoCo 4.1 (CPU) | default flex soft contact vs `<flag ipc="enable"/>` (2D IPC: augmented Lagrangian + CCD) |
| **F2** | self-built `soft_seal_insert` — 2D flex weatherstrip strip (12×4, 1 mm thick, E = 2 MPa) pressed into a U-groove by a moving platen | MuJoCo 4.1 (CPU) | default flex contact vs `ipc` (only static groove walls are covered; the moving platen is not) |
| **F3** | Newton VBD pinned cloth (16×16) hit by a 20 kg sphere at 8 m/s | Newton VBD (CPU, `v1.10.0.dev0`) | Newton quadratic penalty vs Newton's own log barrier (`r/2`) vs our **d̂ penetration barrier** (`rigid_soft_contact_barrier_dhat`) |

## TL;DR (all numbers from `benchmarks/flex/v1/results/*.json`)

**F1 — rj45 latch**

| metric | default flex contact | `ipc` mode |
|---|---|---|
| final insertion | 15.88 mm (seated) | 15.94 mm (seated) |
| **max penetration** | **582.04 µm** | **0.0 µm** |
| contact force reading | 35.05 N peak (ncon 76 / nefc 304) | 0 (ncon 0 / nefc 0); use `flexvert_lambda` peak 5.3417, 12 active verts (sum of per-vertex peaks 34.98 N ≈ 35 N) |
| ms / step | 0.52 | 0.515 |

**F2 — weatherstrip into U-groove (split by contact partner)**

| contact partner | default | `ipc` |
|---|---|---|
| flex vs **static** groove wall / floor | 737.0 µm | **0.0 µm** |
| flex vs **moving** platen | 498.1 µm | 495.9 µm |

So the total drops 737 → 496 µm only because of the static half; MuJoCo 4.1 `ipc`
explicitly does not cover soft-vs-moving-rigid contact (docs: moving bodies stay on
the ordinary constraint rows) — consistent with the measurement. Full split:
`results/soft_seal_insert_v0.json`.

**F3 — Newton VBD d̂ barrier** (geometric penetration = max over frames of max(0, R − |p − c|); `ke = 1e3`, `dt = 1 ms`, 80 frames)

| d̂ | 0 (quadratic penalty) | 20 mm | 15 | 12 | 10 | 9 | 8 | 7 | 6 |
|---|---|---|---|---|---|---|---|---|---|
| max penetration | 7926 µm | 6969 | 4820 | 3392 | 2347 | 1813 | **1263** | NaN | NaN |

- barrier law: `E(pen) = -κ pen² ln(1 − pen/d̂)`, `κ = k / (2 (ln2 + 0.5))` so it matches the quadratic at `pen = d̂/2`. Numerically (Newton's own kernel, `k = 1e5`, `d̂ = 0.1 mm`): pen 1 / 10 / 50 / 90 / 99 µm → force 0.0013 / 0.135 / 5.0 / 51.3 / 448.9 N (quadratic would be 0.1 / 1 / 5 / 9 / 9.9 N).
- **stability rule found:** `d̂` must exceed the per-step displacement (8 m/s × 1 ms = 8 mm) → `d̂ ≤ 7 mm` gives NaN through the hard truncation. The sphere is caught (`z ≈ −0.19 m`) for every non-NaN `d̂`; frame time stays ~11 ms.
- Newton's stock log barrier only starts at `τ = r/2` (with particle radius 3 mm → 1.5 mm), i.e. switched off at µm–mm scale; our `d̂` parameter defaults to `0.0` = off, so the patch is bit-identical to upstream unless enabled.
- The patch (3 files, +42/−1): `benchmarks/flex/v1/research/newton_dhat_barrier.patch`, explanation in `newton_dhat_barrier.patch.md`. Not yet upstreamed.

## Survey: is there a public benchmark for this?

`benchmarks/flex/v1/research/FLEX_SEAL_BENCH_SWEEP.md` (Chinese, 104 URLs) —
**there is no open simulation benchmark for weatherstrip / O-ring / gasket press-fit**
(GitHub, Hugging Face, arXiv searched). Closest things that can be borrowed:
CASE 2024 `gasket-assembly` (real UR5, 100 trials, CAD + data, Apache-2.0, no sim),
`WireCraft` / `WireFishing-M` / `VABAR` (cable insertion), NIST ATB2/ATB3 (belt/harness),
`NewtonVBD_WeatherStrip` (community Newton asset: closed-loop door seal, 64-segment rod,
lift/stretch/drop only). For rigid–soft contact with a 0-penetration guarantee on CPU the
survey points at **Newton VBD DAT (`rigid_soft_enable_dat`)**; IPC stacks (libuipc,
Genesis IPC coupler, AL-IPC) are GPU-only.

## Repository layout

```
benchmarks/flex/v1/
  sim/mj_flex/rj45.xml, rj45_v41.xml, rj45_ipc.xml, scene.xml, asset/*.obj
  sim/mj_flex/rj45_bench.py       F1 benchmark  -> results/mj_flex_rj45_ipc.json
  sim/mj_flex/rj45_lambda_units.py  flexvert_lambda accounting -> results/mj_flex_rj45_lambda_units.json
  sim/mj_flex/rj45_video.py       F1 side-by-side video (docs/videos/rj45_default_vs_ipc.mp4)
  sim/mj_flex/seal_bench.py       F2 benchmark  -> results/soft_seal_insert_v0.json
  sim/mj_flex/seal_impact.py      F2 impact probe
  sim/mj_flex/seal_video.py       F2 video (docs/videos/seal_default_vs_ipc.mp4)
  sim/newton_dhat_cloth_sphere.py F3 scene (pinned cloth vs 20 kg sphere), CLI --dhat --dat
  sim/run_dhat_sweep.py           F3 sweep      -> results/newton_dhat_sweep.json
  sim/newton_barrier_dhat_demo.py barrier law + cloth example -> results/newton_dhat_barrier_results.json (and *_demo.json)
  sim/newton_barrier_law_check.py evaluate the contact law
  sim/newton_soft_rigid_probe.py  upstream Newton soft-rigid probe (needs NEWTON_ROOT)
  results/*.json                  every number quoted above
  research/                       Newton patch + probes + benchmark survey (+ raw/ snapshots)
docs/                             static HTML report site (serve with: python3 -m http.server 8765 --directory docs)
```

## Quickstart

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install mujoco numpy pillow            # MuJoCo 4.1+ (ipc flag is 4.1 experimental; per-flex flex_ipc is 4.2)

# F1 rj45: soft flex contact vs 2D IPC
python benchmarks/flex/v1/sim/mj_flex/rj45_bench.py        # rewrites results/mj_flex_rj45_ipc.json
# F2 weatherstrip into U-groove
python benchmarks/flex/v1/sim/mj_flex/seal_bench.py       # rewrites results/soft_seal_insert_v0.json
# F3 Newton (needs the patched Newton branch):
git clone https://github.com/newton-physics/newton.git && git -C newton checkout 26f4fbc
git -C newton apply "$PWD/benchmarks/flex/v1/research/newton_dhat_barrier.patch"
pip install -e "./newton[sim]" warp-lang
python benchmarks/flex/v1/sim/run_dhat_sweep.py     # writes results/newton_dhat_sweep.json
```

CPU only: rendering used `MUJOCO_GL=egl`; the Newton VBD scene cannot be rendered on CPU
(no video, table only). `newton_soft_rigid_probe.py` reads `NEWTON_ROOT` (default `<repo>/newton`).

## Limitations (read before citing)

- **No ground truth**: no real-machine or FEM force–displacement curve for the 60 µm/1 mm
  features here; every statement is a *relative* comparison of contact models.
- **F2's platen** is a moving rigid body, so `ipc` does not apply to it (MuJoCo doc);
  the remaining 496 µm is that contact, not an IPC failure.
- The rj45 and seal models are **proxies** (official MuJoCo flex model + self-built strip),
  not a car-door weatherstrip CAD.
- `flexvert_lambda` is used as a **force proxy** (units not documented by MuJoCo; matched
  order-of-magnitude against `mj_contactForce` only).
- The `d̂` truncation is hard (`h ≤ 0 → 1e-9 d̂`) → NaN below `d̂ = 8 mm` here.
- The explicit barrier prototype from the rigid repo is **not** included: it diverges with a
  compliant holder (quantified in the rigid repo reports).

## Related

- Rigid peg-in-hole (NIST ATB1) benchmark: <https://github.com/chenzx1300/nist-atb1-contact-bench>
- Report site (this repo): <https://chenzx1300.github.io/flex-contact-bench/> — start at
  `flex_seal_research.html`, `flex_step3_report.html`, `flexible_body_report.html`,
  `from_scratch_summary.html`.

## License / third-party

Apache-2.0 (see `LICENSE`). MuJoCo `model/flex/rj45.xml` and its `.obj` assets are from
DeepMind's MuJoCo (Apache-2.0); Newton is Apache-2.0 (patch only, source not vendored).
See `THIRD_PARTY.md`.
