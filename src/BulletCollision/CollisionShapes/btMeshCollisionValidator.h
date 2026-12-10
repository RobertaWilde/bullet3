#ifndef BT_MESH_COLLISION_VALIDATOR_H
#define BT_MESH_COLLISION_VALIDATOR_H

#include <cstddef>
#include <cstdint>

#define BT_MESH_COLLISION_VALIDATOR_ABI_VERSION 1u
#define BT_MESH_VALIDATOR_MAX_SAMPLES 16u
#define BT_MESH_VALIDATOR_DEFAULT_TEMPORARY_BYTES (64u * 1024u * 1024u)
#define BT_MESH_VALIDATOR_ABSOLUTE_MAX_TEMPORARY_BYTES (256u * 1024u * 1024u)
#define BT_MESH_VALIDATOR_DEFAULT_MAX_VERTICES 2000000u
#define BT_MESH_VALIDATOR_DEFAULT_MAX_TRIANGLES 4000000u
#define BT_MESH_VALIDATOR_ABSOLUTE_MAX_COUNT 16000000u

typedef enum btMeshValidationStatus
{
	BT_MESH_VALIDATION_VALID = 0,
	BT_MESH_VALIDATION_REJECTED = 1,
	BT_MESH_VALIDATION_LIMIT_EXCEEDED = 2,
	BT_MESH_VALIDATION_INVALID_INPUT = 3
} btMeshValidationStatus;

typedef enum btMeshValidationClassification
{
	BT_MESH_CLASS_VALID = 0,
	BT_MESH_CLASS_TRUNCATED_INDEX_BUFFER = 1,
	BT_MESH_CLASS_INDEX_OUT_OF_RANGE = 2,
	BT_MESH_CLASS_DEGENERATE_TRIANGLE = 3,
	BT_MESH_CLASS_DUPLICATE_VERTEX = 4,
	BT_MESH_CLASS_NON_FINITE_VERTEX = 5,
	BT_MESH_CLASS_TRUNCATED_VERTEX_BUFFER = 6,
	BT_MESH_CLASS_RESOURCE_LIMIT = 7,
	BT_MESH_CLASS_INVALID_INPUT = 8
} btMeshValidationClassification;

typedef enum btMeshValidationIssueFlag
{
	BT_MESH_ISSUE_NONE = 0,
	BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER = 1u << 0,
	BT_MESH_ISSUE_INDEX_OUT_OF_RANGE = 1u << 1,
	BT_MESH_ISSUE_DEGENERATE_TRIANGLE = 1u << 2,
	BT_MESH_ISSUE_DUPLICATE_VERTEX = 1u << 3,
	BT_MESH_ISSUE_NON_FINITE_VERTEX = 1u << 4,
	BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER = 1u << 5,
	BT_MESH_ISSUE_UNSUPPORTED_FORMAT = 1u << 6,
	BT_MESH_ISSUE_TOO_LARGE = 1u << 7,
	BT_MESH_ISSUE_TEMPORARY_BUDGET = 1u << 8,
	BT_MESH_ISSUE_INVALID_STRIDE = 1u << 9,
	BT_MESH_ISSUE_EMPTY_MESH = 1u << 10,
	BT_MESH_ISSUE_NULL_POINTER = 1u << 11,
	BT_MESH_ISSUE_INVALID_ARGUMENT = 1u << 12,
	BT_MESH_ISSUE_MISSING_BUFFER_BOUNDS = 1u << 13
} btMeshValidationIssueFlag;

typedef enum btMeshIndexFormat
{
	BT_MESH_INDEX_UINT8 = 0,
	BT_MESH_INDEX_INT8 = 1,
	BT_MESH_INDEX_UINT16 = 2,
	BT_MESH_INDEX_INT16 = 3,
	BT_MESH_INDEX_UINT32 = 4,
	BT_MESH_INDEX_INT32 = 5
} btMeshIndexFormat;

typedef enum btMeshVertexFormat
{
	BT_MESH_VERTEX_FLOAT32 = 0,
	BT_MESH_VERTEX_FLOAT64 = 1
} btMeshVertexFormat;

typedef struct btMeshValidationConfig
{
	uint32_t structSize;
	uint32_t abiVersion;
	size_t maxTemporaryBytes;
	size_t maxVertices;
	size_t maxTriangles;
	uint32_t maxSamples;
	double degenerateRelativeEpsilon;
	int32_t detectDuplicateVertices;
	int32_t rejectDuplicateVertices;
	int32_t stopAfterFirstIssue;
} btMeshValidationConfig;

typedef struct btMeshCollisionInput
{
	uint32_t structSize;
	uint32_t abiVersion;
	const void* indexBase;
	size_t indexBufferBytes;
	size_t numTriangles;
	size_t triangleIndexStride;
	btMeshIndexFormat indexFormat;
	const void* vertexBase;
	size_t vertexBufferBytes;
	size_t numVertices;
	size_t vertexStride;
	btMeshVertexFormat vertexFormat;
} btMeshCollisionInput;

typedef struct btMeshIssueSample
{
	uint32_t issueFlag;
	int64_t triangleIndex;
	int64_t vertexIndex;
	uint64_t indexValue;
	double geometryValue;
} btMeshIssueSample;

typedef struct btMeshValidationReport
{
	uint32_t structSize;
	uint32_t abiVersion;
	int32_t status;
	uint32_t issueFlags;
	uint32_t firstIssueFlags;
	uint64_t issueCount;
	uint64_t checkedTriangles;
	uint64_t checkedVertices;
	uint64_t truncatedIndexCount;
	uint64_t outOfRangeIndexCount;
	uint64_t degenerateTriangleCount;
	uint64_t duplicateVertexCount;
	uint64_t nonFiniteVertexCount;
	uint64_t truncatedVertexCount;
	size_t temporaryBytes;
	size_t temporaryLimit;
	uint32_t sampleCount;
	btMeshIssueSample samples[BT_MESH_VALIDATOR_MAX_SAMPLES];
	char reason[192];
} btMeshValidationReport;

#ifdef __cplusplus
extern "C" {
#endif

void btMeshValidationConfigSetDefaults(btMeshValidationConfig* config);
void btMeshCollisionInputSetDefaults(btMeshCollisionInput* input);
void btMeshValidationReportReset(btMeshValidationReport* report);
int btMeshValidationIsAccepted(const btMeshValidationReport* report);
const char* btMeshValidationStatusName(int status);
const char* btMeshValidationIssueFlagName(uint32_t flag);
btMeshValidationClassification btMeshValidationClassify(const btMeshValidationReport* report);
const char* btMeshValidationClassificationName(int classification);

/// Validates one non-owning indexed triangle mesh view.
///
/// Buffer byte counts are the readable extents of the two source arrays. The
/// validator never copies the mesh and never dereferences outside those bounds.
/// All scratch storage is allocated from a bounded hash table and released before
/// this function returns. The function is thread-safe for concurrent read-only
/// calls; it has no mutable global state.
btMeshValidationStatus btValidateMeshCollision(
	const btMeshCollisionInput* input,
	const btMeshValidationConfig* config,
	btMeshValidationReport* report);

#ifdef __cplusplus
}
#endif

#endif
