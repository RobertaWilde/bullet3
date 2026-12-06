# Cloth Constraint Stability Solver

`btClothStabilitySolver` adds grouped, order-shuffled cloth link solving, a
particle/constraint/group/residual table, and per-iteration energy and residual
statistics to the CPU `btSoftBody` position solver.

## Integration

The solver is owned by every `btSoftBody` and is enabled by default through
`btSoftBody::Config::m_useClothStabilitySolver`. The position sequence still
runs anchors, rigid contacts and soft contacts first; `ePSolver::Linear` now
calls `btClothStabilitySolver::solveIteration()` instead of the original
single-pass `btSoftBody::PSolve_Links()` loop.

Set `cloth->setClothStabilitySolverEnabled(false)` to restore the original
link projection path.

```cpp
cloth->m_cfg.piterations = 10;
cloth->setClothStabilitySolverEnabled(true);

btClothStabilitySettings settings;
settings.m_seed = 243703u;
settings.m_shuffleGroupOrder = 1;
settings.m_shuffleConstraintOrder = 1;
settings.m_overlongRatio = btScalar(3.0);
settings.m_windJumpThreshold = btScalar(5.0);
cloth->getClothStabilitySolver()->setSettings(settings);

cloth->solveConstraints();

const btClothStepStatistics& step =
	cloth->getClothStabilitySolver()->getStepStatistics();

for (int i = 0; i < cloth->getClothStabilitySolver()->getTable().size(); ++i)
{
	const btClothConstraintRow& row =
		cloth->getClothStabilitySolver()->getTable()[i];
	// row.m_particleIndex
	// row.m_constraintIndex
	// row.m_group
	// row.m_residualError
	// row.m_flags
}
```

## Diagnostic Table

Each link produces two `btClothConstraintRow` records, one for each endpoint:

| Field | Meaning |
| --- | --- |
| `m_particleIndex` | `btSoftBody::m_nodes` particle index |
| `m_constraintIndex` | `btSoftBody::m_links` constraint index |
| `m_group` | Conflict-color group containing the link |
| `m_residualError` | Signed current length minus rest length |
| `m_flags` | Fixed particle, fixed constraint, cycle, overlong or compressed flag |

After every solver iteration, the table residuals and group statistics are
refreshed. `btClothStepStatistics::m_iterations` contains one
`btClothIterationStatistics` report per position iteration, including maximum,
mean and RMS residual, kinetic energy, elastic energy, total energy, energy
delta, elapsed time and per-group statistics.

## Stability Strategy

- Builds a particle-to-link incidence graph and uses greedy conflict coloring.
  Links in the same group do not share a particle, so group batches are
  dependency-safe.
- Shuffles group order and the order inside each group with a deterministic
  LCG. The seed is reproducible and changes the sweep sequence between
  iterations/steps.
- Uses mass-weighted length projection with explicit fixed-particle handling.
  Zero inverse-mass endpoints receive no displacement.
- Detects constraint-graph cycles with a disjoint-set union and marks cycle
  closure constraints. Cyclic rings do not require an acyclic ordering.
- Detects overlong links and applies bounded correction. Stretched corrections
  are limited by a fraction of the current length and an optional rest-length
  cap to prevent strong-wind teleports.
- Compares successive wind vectors. A jump at or above
  `m_windJumpThreshold` records a `btClothWindEvent` and marks the step as a
  sudden-wind step.
- Monitors kinetic energy from node velocities and elastic energy from link
  residuals and material stiffness.

## Verification

The GoogleTest target covers the required boundary cases:

- `ClothStability.TableContainsParticleConstraintGroupAndResidual`
- `ClothStability.CyclicConstraintRingIsColoredAndConverges`
- `ClothStability.FixedParticleIsNotMovedAndIsMarked`
- `ClothStability.OverlongConstraintRemainsStableAndReducesResidual`
- `ClothStability.SuddenWindChangeIsRecordedAndSolverStaysFinite`
- `ClothStability.SuddenWindBeforeFirstStepIsRecorded`
- `ClothStability.BtSoftBodySolveConstraintsUsesDiagnosticSolver`
- `ClothStability.TenThousandParticlesTenIterationsUnderEightMilliseconds`

Build and run:

```bash
cmake -S . -B build-cloth \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_BULLET2_DEMOS=OFF \
  -DBUILD_EXTRAS=OFF \
  -DBUILD_UNIT_TESTS=ON \
  -DBUILD_OPENGL3_DEMOS=OFF
cmake --build build-cloth --target Test_btClothStability btClothStabilityBenchmark -j16
ctest --test-dir build-cloth -R Test_btClothStability --output-on-failure
./build-cloth/test/BulletSoftBody/btClothStabilityBenchmark
```

The benchmark creates a `100 x 100` patch with 10,000 particles, 29,601 links
and 59,202 table rows across 8 conflict groups. On an AMD Ryzen 7 9700X with
GCC 15 and Release `-O3`, ten iterations including table and statistics updates
take approximately 5.2–5.5 ms best-of-run, below the 8 ms requirement. The
GoogleTest performance case and standalone benchmark both enforce the 8 ms
limit; the standalone benchmark exits non-zero if the best measured time
exceeds it.
