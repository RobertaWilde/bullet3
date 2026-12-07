# Ray Layer Filtering and Penetration Rules

`btRayLayerPenetrationQuery` (in `src/BulletCollision/CollisionDispatch/btRayLayerPenetration.h`)
adds game-style ray shooting rules on top of Bullet's normal ray pipeline:

- **Layer filtering by mask** — an object is eligible when
  `(object->getBroadphaseProxy()->m_collisionFilterGroup & record.m_layerMask) != 0`.
  Object layer bits are the same collision-filter group bits used everywhere in
  Bullet (for example `1 << 2` for a teammate layer). A mask of `0` selects
  nothing and the query returns before any broadphase traversal.
- **Penetration budget** — `m_penetrationBudget` is the maximum number of
  surfaces/objects the ray may pass through. `0` (the default) makes the first
  eligible hit terminal, matching the classic closest-hit behaviour.
- **Energy decay** — after every penetration the carried energy is
  multiplied by `m_energyDecay`; a hit is terminal once the incoming energy is
  `<= m_minEnergy`, even if budget remains.
- **Hard blocker layers** — `m_blockingLayerMask` lists layers (walls,
  decorations) whose hits always stop the ray regardless of budget/energy.
- **Ordered hit sequence** — `m_hitSequence` is ordered by increasing ray
  fraction. Each `btRayLayerHit` stores the object, world-space point/normal,
  fraction, layer bits, sequence/penetration ordinals, energy at/after the
  impact and whether the ray continued.

The required **「射线 - 层掩码 - 穿透预算 - 命中序列」 record** is
`btRayLayerPenetrationRecord`:

| Concept | Field(s) |
| --- | --- |
| 射线 (ray) | `m_rayFromWorld`, `m_rayToWorld` |
| 层掩码 (layer mask) | `m_layerMask` (optional `m_blockingLayerMask`) |
| 穿透预算 (penetration budget) | `m_penetrationBudget` (plus `m_initialEnergy`, `m_energyDecay`, `m_minEnergy`) |
| 命中序列 (hit sequence) | `m_hitSequence` (plus `m_stopReason`, `m_penetrationsUsed`, `m_finalEnergy`, `m_candidateCount`) |

## Usage

```cpp
#include "btBulletCollisionCommon.h"
#include "BulletCollision/CollisionDispatch/btRayLayerPenetration.h"

const unsigned int LAYER_COVER  = 1u << 1;  // destructible cover
const unsigned int LAYER_TEAM   = 1u << 2;  // teammates: excluded from the mask
const unsigned int LAYER_DECOR  = 1u << 4;  // walls / decorations: hard blockers

btRayLayerPenetrationRecord record;
record.m_rayFromWorld = muzzle;
record.m_rayToWorld   = muzzle + aimDir * range;
record.m_layerMask          = LAYER_COVER | LAYER_DECOR; // teammates never hit
record.m_penetrationBudget  = 2;                         // pass through at most 2 surfaces
record.m_energyDecay        = btScalar(0.55);             // energy * 0.55 per penetration
record.m_minEnergy          = btScalar(0.1);
record.m_blockingLayerMask  = LAYER_DECOR;                // decorations stop the bullet

btRayLayerPenetrationQuery::execute(collisionWorld, record);

for (int i = 0; i < record.getHitCount(); ++i) {
    const btRayLayerHit& hit = record.getHit(i);
    // hit.m_collisionObject, hit.m_hitPointWorld, hit.m_hitNormalWorld,
    // hit.m_energyAtHit, hit.m_penetrated ...
}
switch (record.m_stopReason) {
    case BT_RAY_LAYER_STOP_BUDGET:           /* budget exhausted */ break;
    case BT_RAY_LAYER_STOP_ENERGY:           /* energy spent */    break;
    case BT_RAY_LAYER_STOP_BLOCKING_LAYER:   /* decoration/wall */ break;
    case BT_RAY_LAYER_REACHED_END:           /* reached m_rayTo */ break;
    case BT_RAY_LAYER_STOP_MASK_EMPTY:       /* mask == 0 */      break;
    case BT_RAY_LAYER_STOP_NO_HIT:           /* no eligible hit */ break;
}
```

A record is reusable for a batch of rays: `execute()` resets the outputs while
retaining the sequence/candidate array capacity, so a 10,000-ray loop is
allocation-free after warm-up.

## Boundary handling

- **Budget 0** — the nearest eligible hit is the only sequence entry and is
  terminal (`BT_RAY_LAYER_STOP_BUDGET`).
- **Same layer multiple times** — every collider on the layer is its own
  candidate/sequence entry; each penetration consumes one budget token, so
  three objects on one layer with budget 2 produce three entries with the last
  terminal.
- **Ray origin inside an object** — Bullet's convex ray caster does not report
  a surface for a start-inside ray. The query runs a precise containment test
  for spheres, boxes, capsules, cylinders, multi-spheres and compounds and
  emits a deterministic fraction-0 `m_originInside` entry. Triangle meshes
  instead report their exit surface through Bullet's BVH ray cast.
- **Layer mask 0** — `m_hitSequence` stays empty, `m_stopReason` is
  `BT_RAY_LAYER_STOP_MASK_EMPTY` and no broadphase ray traversal runs.

## Tests and performance

`test/collision/RayLayerPenetrationTest.cpp` (CTest target
`RayLayerPenetration_PASS`, executable `Test_RayLayerPenetration`) covers all
four boundaries, the energy/blocker rules, mesh and compound-adjacent paths, a
10,000-ray invariant batch and the performance gate. In the default
single-precision Release build the best-of-31 time for 10,000 rays over the
shooting-range scene is about 2.4 ms (gate: 5 ms). The gate uses a relaxed
threshold for double-precision and debug/sanitizer builds.

Build and run:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_UNIT_TESTS=ON \
      -DBUILD_BULLET3=OFF -DBUILD_PYBULLET=OFF -DBUILD_EXTRAS=OFF
cmake --build build -j16 --target Test_RayLayerPenetration
ctest --test-dir build -R RayLayer --output-on-failure
```
