#ifndef BT_MESH_COLLISION_BUILD_GUARD_H
#define BT_MESH_COLLISION_BUILD_GUARD_H

#include "btMeshCollisionValidator.h"
#include "btTriangleIndexVertexArray.h"

class btBvhTriangleMeshShape;

/// Converts a Bullet indexed mesh view to the bounded validator input.
/// The byte counts must describe the actual readable source allocations.
bool btMeshCollisionInputFromIndexedMesh(const btIndexedMesh& mesh,
	size_t indexBufferBytes, size_t vertexBufferBytes,
	btMeshCollisionInput* input);

btMeshValidationStatus btValidateIndexedMeshWithBounds(const btIndexedMesh& mesh,
	size_t indexBufferBytes, size_t vertexBufferBytes,
	const btMeshValidationConfig* config, btMeshValidationReport* report);

/// Validates every sub-part of a btTriangleIndexVertexArray.
///
/// When bounds arrays are omitted, the per-part m_indexBufferBytes and
/// m_vertexBufferBytes fields are used. Those fields are maintained by
/// btTriangleMesh and by the legacy btTriangleIndexVertexArray constructor;
/// external arrays should set them from their container sizes.
btMeshValidationStatus btValidateTriangleIndexVertexArray(
	const btTriangleIndexVertexArray& meshArray,
	const btMeshValidationConfig* config,
	btMeshValidationReport* report,
	const size_t* indexBufferBytesPerPart = 0,
	const size_t* vertexBufferBytesPerPart = 0);

/// Validates the complete mesh and only constructs the Bullet BVH shape when
/// validation returns BT_MESH_VALIDATION_VALID. On rejection it returns null
/// and fills report with observable codes and bounded samples.
btBvhTriangleMeshShape* btCreateValidatedBvhTriangleMeshShape(
	btTriangleIndexVertexArray* meshArray,
	bool useQuantizedAabbCompression,
	const btMeshValidationConfig* config = 0,
	btMeshValidationReport* report = 0,
	const size_t* indexBufferBytesPerPart = 0,
	const size_t* vertexBufferBytesPerPart = 0);

#endif
