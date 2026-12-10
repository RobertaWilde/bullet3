#include "btMeshCollisionBuildGuard.h"

#include "btBvhTriangleMeshShape.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace
{

int statusSeverity(int status)
{
	return static_cast<int>(status);
}

void appendGuardIssue(btMeshValidationReport* report, uint32_t issueFlag, int partIndex)
{
	report->issueFlags |= issueFlag;
	++report->issueCount;
	if (report->firstIssueFlags == BT_MESH_ISSUE_NONE)
	{
		report->firstIssueFlags = issueFlag;
	}
	if (report->sampleCount < BT_MESH_VALIDATOR_MAX_SAMPLES)
	{
		btMeshIssueSample& sample = report->samples[report->sampleCount++];
		sample.issueFlag = issueFlag;
		sample.triangleIndex = partIndex;
		sample.vertexIndex = -1;
		sample.indexValue = 0;
		sample.geometryValue = 0.0;
	}
}

void mergePartReport(btMeshValidationReport* destination, const btMeshValidationReport& source,
	btMeshValidationStatus* worstStatus)
{
	destination->issueFlags |= source.issueFlags;
	if (destination->firstIssueFlags == BT_MESH_ISSUE_NONE)
	{
		destination->firstIssueFlags = source.firstIssueFlags;
	}
	destination->issueCount += source.issueCount;
	destination->checkedTriangles += source.checkedTriangles;
	destination->checkedVertices += source.checkedVertices;
	destination->truncatedIndexCount += source.truncatedIndexCount;
	destination->outOfRangeIndexCount += source.outOfRangeIndexCount;
	destination->degenerateTriangleCount += source.degenerateTriangleCount;
	destination->duplicateVertexCount += source.duplicateVertexCount;
	destination->nonFiniteVertexCount += source.nonFiniteVertexCount;
	destination->truncatedVertexCount += source.truncatedVertexCount;
	destination->temporaryBytes = std::max(destination->temporaryBytes, source.temporaryBytes);
	destination->temporaryLimit = std::max(destination->temporaryLimit, source.temporaryLimit);

	for (uint32_t sampleIndex = 0;
		sampleIndex < source.sampleCount && destination->sampleCount < BT_MESH_VALIDATOR_MAX_SAMPLES;
		++sampleIndex)
	{
		destination->samples[destination->sampleCount++] = source.samples[sampleIndex];
	}

	if (destination->reason[0] == '\0' && source.reason[0] != '\0')
	{
		std::strncpy(destination->reason, source.reason, sizeof(destination->reason) - 1);
		destination->reason[sizeof(destination->reason) - 1] = '\0';
	}

	*worstStatus = static_cast<btMeshValidationStatus>(
		std::max(statusSeverity(static_cast<int>(*worstStatus)), statusSeverity(source.status)));
}

}  // namespace

bool btMeshCollisionInputFromIndexedMesh(const btIndexedMesh& mesh,
	size_t indexBufferBytes, size_t vertexBufferBytes,
	btMeshCollisionInput* input)
{
	if (input == 0)
	{
		return false;
	}
	btMeshCollisionInputSetDefaults(input);

	input->indexBase = mesh.m_triangleIndexBase;
	input->indexBufferBytes = indexBufferBytes;
	input->numTriangles = static_cast<size_t>(mesh.m_numTriangles);
	input->triangleIndexStride = static_cast<size_t>(mesh.m_triangleIndexStride);
	input->vertexBase = mesh.m_vertexBase;
	input->vertexBufferBytes = vertexBufferBytes;
	input->numVertices = static_cast<size_t>(mesh.m_numVertices);
	input->vertexStride = static_cast<size_t>(mesh.m_vertexStride);

	switch (mesh.m_indexType)
	{
	case PHY_INTEGER:
		// Bullet's BVH traversal reads PHY_INTEGER indices through unsigned int.
		input->indexFormat = BT_MESH_INDEX_UINT32;
		break;
	case PHY_SHORT:
		input->indexFormat = BT_MESH_INDEX_UINT16;
		break;
	case PHY_UCHAR:
		input->indexFormat = BT_MESH_INDEX_UINT8;
		break;
	default:
		return false;
	}

	switch (mesh.m_vertexType)
	{
	case PHY_FLOAT:
		input->vertexFormat = BT_MESH_VERTEX_FLOAT32;
		break;
	case PHY_DOUBLE:
		input->vertexFormat = BT_MESH_VERTEX_FLOAT64;
		break;
	default:
		return false;
	}

	return true;
}

btMeshValidationStatus btValidateIndexedMeshWithBounds(const btIndexedMesh& mesh,
	size_t indexBufferBytes, size_t vertexBufferBytes,
	const btMeshValidationConfig* config, btMeshValidationReport* report)
{
	btMeshCollisionInput input;
	if (!btMeshCollisionInputFromIndexedMesh(mesh, indexBufferBytes, vertexBufferBytes, &input))
	{
		btMeshValidationReport localReport;
		if (report == 0)
		{
			report = &localReport;
		}
		btMeshValidationReportReset(report);
		appendGuardIssue(report, BT_MESH_ISSUE_UNSUPPORTED_FORMAT, -1);
		report->status = BT_MESH_VALIDATION_INVALID_INPUT;
		std::snprintf(report->reason, sizeof(report->reason), "unsupported Bullet mesh scalar format");
		return BT_MESH_VALIDATION_INVALID_INPUT;
	}
	return btValidateMeshCollision(&input, config, report);
}

btMeshValidationStatus btValidateTriangleIndexVertexArray(
	const btTriangleIndexVertexArray& meshArray,
	const btMeshValidationConfig* config,
	btMeshValidationReport* report,
	const size_t* indexBufferBytesPerPart,
	const size_t* vertexBufferBytesPerPart)
{
	btMeshValidationReport localReport;
	if (report == 0)
	{
		report = &localReport;
	}
	btMeshValidationReportReset(report);

	const IndexedMeshArray& parts = meshArray.getIndexedMeshArray();
	btMeshValidationStatus worstStatus = BT_MESH_VALIDATION_VALID;

	if (parts.size() == 0)
	{
		appendGuardIssue(report, BT_MESH_ISSUE_EMPTY_MESH, -1);
		report->status = BT_MESH_VALIDATION_REJECTED;
		std::snprintf(report->reason, sizeof(report->reason), "triangle mesh array contains no parts");
		return BT_MESH_VALIDATION_REJECTED;
	}

	for (int partIndex = 0; partIndex < parts.size(); ++partIndex)
	{
		const btIndexedMesh& mesh = parts[partIndex];
		const size_t indexBufferBytes = indexBufferBytesPerPart != 0 ?
			indexBufferBytesPerPart[partIndex] : mesh.m_indexBufferBytes;
		const size_t vertexBufferBytes = vertexBufferBytesPerPart != 0 ?
			vertexBufferBytesPerPart[partIndex] : mesh.m_vertexBufferBytes;

		if (indexBufferBytes == 0 || vertexBufferBytes == 0)
		{
			appendGuardIssue(report, BT_MESH_ISSUE_MISSING_BUFFER_BOUNDS, partIndex);
			worstStatus = BT_MESH_VALIDATION_INVALID_INPUT;
			continue;
		}

		btMeshValidationReport partReport;
		const btMeshValidationStatus partStatus =
			btValidateIndexedMeshWithBounds(mesh, indexBufferBytes, vertexBufferBytes, config, &partReport);
		(void)partStatus;
		mergePartReport(report, partReport, &worstStatus);
	}

	report->status = static_cast<int32_t>(worstStatus);
	if (report->reason[0] == '\0')
	{
		std::snprintf(report->reason, sizeof(report->reason),
			"triangle mesh validation finished with status %s",
			btMeshValidationStatusName(report->status));
	}
	return worstStatus;
}

btBvhTriangleMeshShape* btCreateValidatedBvhTriangleMeshShape(
	btTriangleIndexVertexArray* meshArray,
	bool useQuantizedAabbCompression,
	const btMeshValidationConfig* config,
	btMeshValidationReport* report,
	const size_t* indexBufferBytesPerPart,
	const size_t* vertexBufferBytesPerPart)
{
	if (meshArray == 0)
	{
		btMeshValidationReport localReport;
		if (report == 0)
		{
			report = &localReport;
		}
		btMeshValidationReportReset(report);
		appendGuardIssue(report, BT_MESH_ISSUE_NULL_POINTER, -1);
		report->status = BT_MESH_VALIDATION_INVALID_INPUT;
		std::snprintf(report->reason, sizeof(report->reason), "cannot build collision shape from null mesh array");
		return 0;
	}

	const btMeshValidationStatus status = btValidateTriangleIndexVertexArray(
		*meshArray, config, report, indexBufferBytesPerPart, vertexBufferBytesPerPart);
	if (status != BT_MESH_VALIDATION_VALID)
	{
		return 0;
	}

	return new btBvhTriangleMeshShape(meshArray, useQuantizedAabbCompression);
}
