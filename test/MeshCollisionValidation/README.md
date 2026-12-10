# Mesh Collision Build Validator

This directory contains the regression tests and performance check for the
Bullet mesh collision validation component:

- `src/BulletCollision/CollisionShapes/btMeshCollisionValidator.h`
- `src/BulletCollision/CollisionShapes/btMeshCollisionValidator.cpp`
- `src/BulletCollision/CollisionShapes/btMeshCollisionBuildGuard.h`
- `src/BulletCollision/CollisionShapes/btMeshCollisionBuildGuard.cpp`

The validator is a non-owning, read-only pre-build gate for indexed triangle
meshes. It checks structural buffer bounds before any Bullet collision build
reads an index or vertex, and returns a machine-readable report instead of
triggering an out-of-bounds read.

## Classification

| Input condition | Status / flag | Report counters |
| --- | --- | --- |
| Complete legal mesh | `BT_MESH_VALIDATION_VALID`, `issueFlags == 0` | checked triangles/vertices |
| Index triplet extends past the readable index buffer | `BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER` | `truncatedIndexCount` |
| Decoded index is negative or `>= numVertices` | `BT_MESH_ISSUE_INDEX_OUT_OF_RANGE` | `outOfRangeIndexCount` |
| Zero-area or tolerance-degenerate triangle | `BT_MESH_ISSUE_DEGENERATE_TRIANGLE` | `degenerateTriangleCount` |
| Two vertex records have exactly equal coordinates | `BT_MESH_ISSUE_DUPLICATE_VERTEX` | `duplicateVertexCount` |
| `NaN` or infinite coordinate | `BT_MESH_ISSUE_NON_FINITE_VERTEX` | `nonFiniteVertexCount` |
| Count exceeds configured absolute limits | `BT_MESH_VALIDATION_LIMIT_EXCEEDED`, `BT_MESH_ISSUE_TOO_LARGE` | checked counts |
| Bounded duplicate table cannot cover the mesh | `BT_MESH_VALIDATION_LIMIT_EXCEEDED`, `BT_MESH_ISSUE_TEMPORARY_BUDGET` | `temporaryBytes` |
| Null pointer, unsupported scalar type, bad stride, missing buffer bounds | `BT_MESH_VALIDATION_INVALID_INPUT` | bounded samples/reason |
| No triangles | `BT_MESH_VALIDATION_REJECTED`, `BT_MESH_ISSUE_EMPTY_MESH` | `checkedTriangles` |

Multiple problems can be reported in one call through `issueFlags` and the
fixed-size `samples[16]` diagnostic array. The first issue is also available in
`firstIssueFlags` and `reason`.

For systems that prefer one stable branch value, call
`btMeshValidationClassify(&report)`. It returns `BT_MESH_CLASS_VALID`,
`BT_MESH_CLASS_INDEX_OUT_OF_RANGE`, `BT_MESH_CLASS_DEGENERATE_TRIANGLE`, or
`BT_MESH_CLASS_DUPLICATE_VERTEX` for the four required input classes, plus
separate codes for truncation, non-finite vertices, resource limits, and invalid
arguments. When several flags are present, structural safety and resource
failures take precedence over geometric/diagnostic classifications.

## Direct raw-array call

```cpp
#include "BulletCollision/CollisionShapes/btMeshCollisionValidator.h"

btMeshValidationConfig config;
btMeshValidationConfigSetDefaults(&config);

btMeshCollisionInput input;
btMeshCollisionInputSetDefaults(&input);
input.indexBase = indices.data();
input.indexBufferBytes = indices.size() * sizeof(uint32_t);
input.numTriangles = triangleCount;
input.triangleIndexStride = 3 * sizeof(uint32_t);
input.indexFormat = BT_MESH_INDEX_UINT32;

input.vertexBase = vertices.data();
input.vertexBufferBytes = vertices.size() * sizeof(float);
input.numVertices = vertexCount;
input.vertexStride = 3 * sizeof(float);
input.vertexFormat = BT_MESH_VERTEX_FLOAT32;

btMeshValidationReport report;
const btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
if (status != BT_MESH_VALIDATION_VALID)
{
    // Log report.reason, issueFlags and report.samples; do not build collision.
    return;
}
```

`indexBufferBytes` and `vertexBufferBytes` must be the actual readable extents
of the source allocations. This is what makes a truncated index buffer
detectable without relying on allocator-specific metadata.

## Bullet collision-system call

For `btTriangleIndexVertexArray` and `btTriangleMesh`, set the actual buffer
byte counts on each `btIndexedMesh` and use the guarded factory:

```cpp
btIndexedMesh mesh;
mesh.m_numTriangles = static_cast<int>(indices.size() / 3);
mesh.m_triangleIndexBase = reinterpret_cast<const unsigned char*>(indices.data());
mesh.m_triangleIndexStride = 3 * sizeof(uint32_t);
mesh.m_numVertices = static_cast<int>(vertices.size() / 3);
mesh.m_vertexBase = reinterpret_cast<const unsigned char*>(vertices.data());
mesh.m_vertexStride = 3 * sizeof(float);
mesh.m_indexBufferBytes = indices.size() * sizeof(uint32_t);
mesh.m_vertexBufferBytes = vertices.size() * sizeof(float);

btTriangleIndexVertexArray meshArray;
meshArray.addIndexedMesh(mesh, PHY_INTEGER);

btMeshValidationReport report;
btBvhTriangleMeshShape* shape = btCreateValidatedBvhTriangleMeshShape(
    &meshArray, /*useQuantizedAabbCompression=*/true, nullptr, &report);
if (shape == nullptr)
{
    // Rejected before btBvhTriangleMeshShape reads the arrays.
    return;
}

collisionObject->setCollisionShape(shape);
```

`btTriangleMesh` maintains `m_indexBufferBytes` and `m_vertexBufferBytes` while
it appends data. A `btTriangleMesh` created with `addTriangle(..., false)`
keeps repeated coordinate records by design; the validator reports those as
duplicate vertices. Weld with `addTriangle(..., true)` or supply an indexed
mesh whose vertex buffer contains unique records when duplicate coordinates
are not intended to be rejected.

## Memory and concurrency contract

- The validator never copies the index or vertex arrays.
- The only per-call heap scratch is a power-of-two open-addressing table of
  `(hash, firstVertexIndex)` slots. Its allocation is capped by
  `maxTemporaryBytes` (default 64 MiB; absolute clamp 256 MiB).
- Default count ceilings are 2,000,000 vertices and 4,000,000 triangles; the
  absolute configuration ceiling is 16,000,000 for either count. Oversized
  inputs return `LIMIT_EXCEEDED` before large work or allocation.
- There is no mutable global validation state and no shared scratch. Multiple
  threads may call the validator concurrently on the same immutable input and
  shared `const` configuration, each with its own report.
- Source arrays must remain alive and unchanged for the duration of a call.
  Concurrent producers that mutate the same buffers need external
  synchronization, just as with any Bullet mesh interface.

## Verification

Run the complete focused verification (strict build, AddressSanitizer +
UndefinedBehaviorSanitizer, ThreadSanitizer, CTest, and performance gate):

```sh
./scripts/verify_mesh_collision_validator.sh
```

The CMake targets are:

- `MeshCollisionValidatorTest`: classification, truncation, NaN, huge-mesh,
  memory-cap, bounded-sample, and 32-thread concurrency checks.
- `MeshCollisionOverheadBench`: compares the component with a conventional
  full validator using a node-backed duplicate set and the same finite, index,
  and degeneracy work; it fails above the `1.10` overhead ratio.
- `MeshCollisionBuildGuardTest`: real `btTriangleIndexVertexArray` and
  `btTriangleMesh` integration, BVH triangle traversal, rejection before
  construction, and concurrent guarded factory calls.
- `MeshCollisionPerformanceBench`: compares validation time with the existing
  `btBvhTriangleMeshShape` construction path and fails if the ratio exceeds
  `1.10`.

The focused suite also passes under ASan/UBSan and TSan in the verification
script.
