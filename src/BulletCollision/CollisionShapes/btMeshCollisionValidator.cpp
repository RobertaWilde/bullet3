#include "btMeshCollisionValidator.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <vector>

namespace
{

const size_t kAbsoluteMaxCount = BT_MESH_VALIDATOR_ABSOLUTE_MAX_COUNT;
const uint32_t kDefaultMaxSamples = BT_MESH_VALIDATOR_MAX_SAMPLES;
const double kDefaultDegenerateRelativeEpsilon = 1.0e-12;

bool safeMultiply(size_t left, size_t right, size_t* result)
{
	if (left != 0 && right > std::numeric_limits<size_t>::max() / left)
	{
		return false;
	}
	*result = left * right;
	return true;
}

bool safeAdd(size_t left, size_t right, size_t* result)
{
	if (right > std::numeric_limits<size_t>::max() - left)
	{
		return false;
	}
	*result = left + right;
	return true;
}

size_t indexElementSize(btMeshIndexFormat format)
{
	switch (format)
	{
	case BT_MESH_INDEX_UINT8:
	case BT_MESH_INDEX_INT8:
		return 1;
	case BT_MESH_INDEX_UINT16:
	case BT_MESH_INDEX_INT16:
		return 2;
	case BT_MESH_INDEX_UINT32:
	case BT_MESH_INDEX_INT32:
		return 4;
	default:
		return 0;
	}
}

size_t vertexElementSize(btMeshVertexFormat format)
{
	switch (format)
	{
	case BT_MESH_VERTEX_FLOAT32:
		return sizeof(float);
	case BT_MESH_VERTEX_FLOAT64:
		return sizeof(double);
	default:
		return 0;
	}
}

uint64_t splitMix64(uint64_t value)
{
	value += 0x9e3779b97f4a7c15ULL;
	value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
	value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
	return value ^ (value >> 31);
}

uint64_t hashVertexCoordinates(const double coordinates[3])
{
	uint64_t hash = 0x243f6a8885a308d3ULL;
	for (int component = 0; component < 3; ++component)
	{
		uint64_t bits = 0;
		std::memcpy(&bits, &coordinates[component], sizeof(bits));
		hash ^= splitMix64(bits + 0x9e3779b97f4a7c15ULL + static_cast<uint64_t>(component) * 0xbf58476d1ce4e5b9ULL);
	}
	return splitMix64(hash);
}

bool sameCoordinates(const double left[3], const double right[3])
{
	return left[0] == right[0] && left[1] == right[1] && left[2] == right[2];
}

bool readVertexCoordinates(const btMeshCollisionInput& input, size_t vertexIndex, double coordinates[3], bool* allFinite)
{
	size_t vertexOffset = 0;
	const size_t scalarSize = vertexElementSize(input.vertexFormat);
	if (scalarSize == 0 || !safeMultiply(vertexIndex, input.vertexStride, &vertexOffset))
	{
		return false;
	}

	const size_t coordinateSpan = 3 * scalarSize;
	size_t spanEnd = 0;
	if (!safeAdd(vertexOffset, coordinateSpan, &spanEnd) || spanEnd > input.vertexBufferBytes)
	{
		return false;
	}

	const unsigned char* source = reinterpret_cast<const unsigned char*>(input.vertexBase) + vertexOffset;
	if (input.vertexFormat == BT_MESH_VERTEX_FLOAT32)
	{
		float values[3] = {0.0f, 0.0f, 0.0f};
		std::memcpy(values, source, sizeof(values));
		for (int component = 0; component < 3; ++component)
		{
			coordinates[component] = static_cast<double>(values[component]);
			*allFinite = *allFinite && std::isfinite(values[component]);
			if (coordinates[component] == 0.0)
			{
				coordinates[component] = 0.0;
			}
		}
	}
	else
	{
		double values[3] = {0.0, 0.0, 0.0};
		std::memcpy(values, source, sizeof(values));
		for (int component = 0; component < 3; ++component)
		{
			coordinates[component] = values[component];
			*allFinite = *allFinite && std::isfinite(values[component]);
			if (coordinates[component] == 0.0)
			{
				coordinates[component] = 0.0;
			}
		}
	}
	return true;
}

// Fast path for triangle geometry after every referenced vertex span has been
// validated by the sequential vertex pass. Callers must only use it when that
// pass completed successfully.
void loadVertexCoordinatesCheckedBounds(const btMeshCollisionInput& input, size_t vertexIndex,
	double coordinates[3])
{
	const size_t vertexOffset = vertexIndex * input.vertexStride;
	const unsigned char* source =
		reinterpret_cast<const unsigned char*>(input.vertexBase) + vertexOffset;
	if (input.vertexFormat == BT_MESH_VERTEX_FLOAT32)
	{
		float values[3] = {0.0f, 0.0f, 0.0f};
		std::memcpy(values, source, sizeof(values));
		for (int component = 0; component < 3; ++component)
		{
			coordinates[component] = static_cast<double>(values[component]);
			if (coordinates[component] == 0.0)
			{
				coordinates[component] = 0.0;
			}
		}
	}
	else
	{
		double values[3] = {0.0, 0.0, 0.0};
		std::memcpy(values, source, sizeof(values));
		for (int component = 0; component < 3; ++component)
		{
			coordinates[component] = values[component];
			if (coordinates[component] == 0.0)
			{
				coordinates[component] = 0.0;
			}
		}
	}
}

int64_t decodeIndexValue(const unsigned char* source, btMeshIndexFormat format)
{
	switch (format)
	{
	case BT_MESH_INDEX_UINT8:
	{
		uint8_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	case BT_MESH_INDEX_INT8:
	{
		int8_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	case BT_MESH_INDEX_UINT16:
	{
		uint16_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	case BT_MESH_INDEX_INT16:
	{
		int16_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	case BT_MESH_INDEX_UINT32:
	{
		uint32_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	case BT_MESH_INDEX_INT32:
	default:
	{
		int32_t value = 0;
		std::memcpy(&value, source, sizeof(value));
		return static_cast<int64_t>(value);
	}
	}
}

size_t nextPowerOfTwo(size_t value)
{
	size_t capacity = 1;
	while (capacity < value)
	{
		if (capacity > std::numeric_limits<size_t>::max() / 2)
		{
			return std::numeric_limits<size_t>::max();
		}
		capacity <<= 1;
	}
	return capacity;
}

size_t largestPowerOfTwoAtMost(size_t value)
{
	size_t capacity = 1;
	while (capacity <= value / 2)
	{
		capacity <<= 1;
	}
	return capacity;
}

struct DuplicateSlot
{
	uint64_t hash = 0;
	uint32_t firstVertex = std::numeric_limits<uint32_t>::max();
	uint32_t reserved = 0;
};

class DuplicateTracker
{
public:
	DuplicateTracker(size_t vertexCount, size_t temporaryLimitBytes)
		: m_mask(0), m_allocatedBytes(0), m_budgetExhausted(false)
	{
		const size_t slotSize = sizeof(DuplicateSlot);
		const size_t maximumSlotsByBudget = temporaryLimitBytes / slotSize;
		size_t capacity = nextPowerOfTwo(vertexCount == 0 ? 1 : vertexCount);
		if (capacity > maximumSlotsByBudget)
		{
			capacity = maximumSlotsByBudget == 0 ? 0 : largestPowerOfTwoAtMost(maximumSlotsByBudget);
		}
		if (capacity == 0)
		{
			m_budgetExhausted = true;
			return;
		}
		m_slots.resize(capacity);
		m_mask = capacity - 1;
		m_allocatedBytes = capacity * slotSize;
	}

	size_t allocatedBytes() const
	{
		return m_allocatedBytes;
	}

	bool budgetExhausted() const
	{
		return m_budgetExhausted;
	}

	// Returns false when the bounded table cannot guarantee complete coverage.
	// On success, duplicate is set when an exact coordinate duplicate exists.
	bool lookupOrInsert(uint64_t hash, uint32_t vertexIndex, const btMeshCollisionInput& input,
		bool* duplicate, uint32_t* firstVertex)
	{
		*duplicate = false;
		*firstVertex = std::numeric_limits<uint32_t>::max();
		if (m_budgetExhausted || m_slots.empty())
		{
			m_budgetExhausted = true;
			return false;
		}

		size_t position = static_cast<size_t>(hash) & m_mask;
		for (size_t probes = 0; probes < m_slots.size(); ++probes)
		{
			DuplicateSlot& slot = m_slots[position];
			if (slot.firstVertex == std::numeric_limits<uint32_t>::max())
			{
				slot.hash = hash;
				slot.firstVertex = vertexIndex;
				return true;
			}

			if (slot.hash == hash)
			{
				double firstCoordinates[3] = {0.0, 0.0, 0.0};
				double currentCoordinates[3] = {0.0, 0.0, 0.0};
				bool firstFinite = true;
				bool currentFinite = true;
				if (readVertexCoordinates(input, slot.firstVertex, firstCoordinates, &firstFinite) &&
					readVertexCoordinates(input, vertexIndex, currentCoordinates, &currentFinite) &&
					firstFinite && currentFinite && sameCoordinates(firstCoordinates, currentCoordinates))
				{
					*duplicate = true;
					*firstVertex = slot.firstVertex;
					return true;
				}
			}

			position = (position + 1) & m_mask;
		}

		m_budgetExhausted = true;
		return false;
	}

private:
	std::vector<DuplicateSlot> m_slots;
	size_t m_mask;
	size_t m_allocatedBytes;
	bool m_budgetExhausted;
};

void recordSample(btMeshValidationReport* report, uint32_t issueFlag, int64_t triangleIndex,
	int64_t vertexIndex, uint64_t indexValue, double geometryValue)
{
	if (report->sampleCount < BT_MESH_VALIDATOR_MAX_SAMPLES)
	{
		btMeshIssueSample& sample = report->samples[report->sampleCount++];
		sample.issueFlag = issueFlag;
		sample.triangleIndex = triangleIndex;
		sample.vertexIndex = vertexIndex;
		sample.indexValue = indexValue;
		sample.geometryValue = geometryValue;
	}
}

void addIssue(btMeshValidationReport* report, uint32_t issueFlag, int64_t triangleIndex,
	int64_t vertexIndex, uint64_t indexValue, double geometryValue)
{
	report->issueFlags |= issueFlag;
	++report->issueCount;
	if (report->firstIssueFlags == BT_MESH_ISSUE_NONE)
	{
		report->firstIssueFlags = issueFlag;
	}
	recordSample(report, issueFlag, triangleIndex, vertexIndex, indexValue, geometryValue);
}

void finalizeReport(btMeshValidationReport* report, const btMeshValidationConfig& config)
{
	uint32_t flags = report->issueFlags;
	bool duplicateBlocks = (flags & BT_MESH_ISSUE_DUPLICATE_VERTEX) != 0 && config.rejectDuplicateVertices != 0;
	uint32_t nonBlockingDuplicate = BT_MESH_ISSUE_DUPLICATE_VERTEX;
	uint32_t hardFlags = flags & ~nonBlockingDuplicate;

	if (flags & (BT_MESH_ISSUE_NULL_POINTER | BT_MESH_ISSUE_UNSUPPORTED_FORMAT |
		BT_MESH_ISSUE_INVALID_STRIDE | BT_MESH_ISSUE_INVALID_ARGUMENT |
		BT_MESH_ISSUE_MISSING_BUFFER_BOUNDS))
	{
		report->status = BT_MESH_VALIDATION_INVALID_INPUT;
	}
	else if (flags & (BT_MESH_ISSUE_TOO_LARGE | BT_MESH_ISSUE_TEMPORARY_BUDGET))
	{
		report->status = BT_MESH_VALIDATION_LIMIT_EXCEEDED;
	}
	else if ((hardFlags & ~BT_MESH_ISSUE_NONE) != 0 || duplicateBlocks)
	{
		report->status = BT_MESH_VALIDATION_REJECTED;
	}
	else
	{
		report->status = BT_MESH_VALIDATION_VALID;
	}

	if (report->status == BT_MESH_VALIDATION_VALID)
	{
		std::snprintf(report->reason, sizeof(report->reason), "mesh collision input passed bounded validation");
	}
	else if (report->status == BT_MESH_VALIDATION_INVALID_INPUT)
	{
		std::snprintf(report->reason, sizeof(report->reason),
			"invalid mesh collision input: %s", btMeshValidationIssueFlagName(report->firstIssueFlags));
	}
	else if (report->status == BT_MESH_VALIDATION_LIMIT_EXCEEDED)
	{
		std::snprintf(report->reason, sizeof(report->reason),
			"mesh collision validation rejected by a configured count or temporary-memory limit: %s",
			btMeshValidationIssueFlagName(report->firstIssueFlags));
	}
	else
	{
		std::snprintf(report->reason, sizeof(report->reason),
			"mesh collision input rejected: %s", btMeshValidationIssueFlagName(report->firstIssueFlags));
	}
}

btMeshValidationStatus validateImpl(const btMeshCollisionInput* input,
	const btMeshValidationConfig* configArgument, btMeshValidationReport* report)
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	if (configArgument != 0)
	{
		if (configArgument->structSize != sizeof(btMeshValidationConfig))
		{
			addIssue(report, BT_MESH_ISSUE_INVALID_ARGUMENT, -1, -1, 0, 0.0);
			finalizeReport(report, config);
			return static_cast<btMeshValidationStatus>(report->status);
		}
		config = *configArgument;
	}

	if (config.maxTemporaryBytes == 0)
	{
		config.maxTemporaryBytes = BT_MESH_VALIDATOR_DEFAULT_TEMPORARY_BYTES;
	}
	else if (config.maxTemporaryBytes > BT_MESH_VALIDATOR_ABSOLUTE_MAX_TEMPORARY_BYTES)
	{
		config.maxTemporaryBytes = BT_MESH_VALIDATOR_ABSOLUTE_MAX_TEMPORARY_BYTES;
	}
	if (config.maxVertices == 0)
	{
		config.maxVertices = BT_MESH_VALIDATOR_DEFAULT_MAX_VERTICES;
	}
	else if (config.maxVertices > kAbsoluteMaxCount)
	{
		config.maxVertices = kAbsoluteMaxCount;
	}
	if (config.maxTriangles == 0)
	{
		config.maxTriangles = BT_MESH_VALIDATOR_DEFAULT_MAX_TRIANGLES;
	}
	else if (config.maxTriangles > kAbsoluteMaxCount)
	{
		config.maxTriangles = kAbsoluteMaxCount;
	}
	if (config.maxSamples == 0 || config.maxSamples > kDefaultMaxSamples)
	{
		config.maxSamples = kDefaultMaxSamples;
	}
	if (!std::isfinite(config.degenerateRelativeEpsilon) || config.degenerateRelativeEpsilon < 0.0 ||
		config.degenerateRelativeEpsilon > 1.0)
	{
		config.degenerateRelativeEpsilon = kDefaultDegenerateRelativeEpsilon;
	}
	config.detectDuplicateVertices = config.detectDuplicateVertices != 0 ? 1 : 0;
	config.rejectDuplicateVertices = config.rejectDuplicateVertices != 0 ? 1 : 0;
	config.stopAfterFirstIssue = config.stopAfterFirstIssue != 0 ? 1 : 0;

	report->temporaryLimit = config.maxTemporaryBytes;

	if (input == 0)
	{
		addIssue(report, BT_MESH_ISSUE_NULL_POINTER, -1, -1, 0, 0.0);
		finalizeReport(report, config);
		return static_cast<btMeshValidationStatus>(report->status);
	}
	if (input->structSize != sizeof(btMeshCollisionInput))
	{
		addIssue(report, BT_MESH_ISSUE_INVALID_ARGUMENT, -1, -1, 0, 0.0);
		finalizeReport(report, config);
		return static_cast<btMeshValidationStatus>(report->status);
	}

	const size_t indexSize = indexElementSize(input->indexFormat);
	const size_t vertexSize = vertexElementSize(input->vertexFormat);
	if (indexSize == 0 || vertexSize == 0)
	{
		addIssue(report, BT_MESH_ISSUE_UNSUPPORTED_FORMAT, -1, -1, 0, 0.0);
		finalizeReport(report, config);
		return static_cast<btMeshValidationStatus>(report->status);
	}

	if (input->numTriangles > config.maxTriangles || input->numVertices > config.maxVertices)
	{
		addIssue(report, BT_MESH_ISSUE_TOO_LARGE,
			static_cast<int64_t>(input->numTriangles > std::numeric_limits<int64_t>::max() ?
				std::numeric_limits<int64_t>::max() : input->numTriangles),
			static_cast<int64_t>(input->numVertices > std::numeric_limits<int64_t>::max() ?
				std::numeric_limits<int64_t>::max() : input->numVertices),
			0, 0.0);
		finalizeReport(report, config);
		return static_cast<btMeshValidationStatus>(report->status);
	}

	bool invalidLayout = false;
	if (input->numTriangles != 0)
	{
		if (input->indexBase == 0)
		{
			addIssue(report, BT_MESH_ISSUE_NULL_POINTER, -1, -1, 0, 0.0);
			invalidLayout = true;
		}
		if (input->triangleIndexStride < 3 * indexSize)
		{
			addIssue(report, BT_MESH_ISSUE_INVALID_STRIDE, -1, -1, 0,
				static_cast<double>(input->triangleIndexStride));
			invalidLayout = true;
		}
	}
	if (input->numVertices != 0)
	{
		if (input->vertexBase == 0)
		{
			addIssue(report, BT_MESH_ISSUE_NULL_POINTER, -1, -1, 0, 0.0);
			invalidLayout = true;
		}
		if (input->vertexStride < 3 * vertexSize)
		{
			addIssue(report, BT_MESH_ISSUE_INVALID_STRIDE, -1, -1, 0,
				static_cast<double>(input->vertexStride));
			invalidLayout = true;
		}
	}
	if (input->numTriangles == 0)
	{
		addIssue(report, BT_MESH_ISSUE_EMPTY_MESH, -1, -1, 0, 0.0);
	}
	if (invalidLayout)
	{
		finalizeReport(report, config);
		return static_cast<btMeshValidationStatus>(report->status);
	}

	std::unique_ptr<DuplicateTracker> duplicateTracker;
	if (config.detectDuplicateVertices && input->numVertices != 0)
	{
		duplicateTracker.reset(new DuplicateTracker(input->numVertices, config.maxTemporaryBytes));
		report->temporaryBytes = duplicateTracker->allocatedBytes();
		if (duplicateTracker->budgetExhausted())
		{
			addIssue(report, BT_MESH_ISSUE_TEMPORARY_BUDGET, -1, -1,
				static_cast<uint64_t>(input->numVertices), static_cast<double>(config.maxTemporaryBytes));
		}
	}

	bool vertexBufferComplete = true;
	for (size_t vertexIndex = 0; vertexIndex < input->numVertices; ++vertexIndex)
	{
		++report->checkedVertices;
		double coordinates[3] = {0.0, 0.0, 0.0};
		bool finite = true;
		if (!readVertexCoordinates(*input, vertexIndex, coordinates, &finite))
		{
			addIssue(report, BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER, -1,
				static_cast<int64_t>(vertexIndex), 0, 0.0);
			++report->truncatedVertexCount;
			vertexBufferComplete = false;
			break;
		}

		if (!finite)
		{
			addIssue(report, BT_MESH_ISSUE_NON_FINITE_VERTEX, -1,
				static_cast<int64_t>(vertexIndex), 0, 0.0);
			++report->nonFiniteVertexCount;
		}

		if (duplicateTracker.get() != 0 && !duplicateTracker->budgetExhausted())
		{
			const uint64_t hash = hashVertexCoordinates(coordinates);
			bool duplicate = false;
			uint32_t firstVertex = std::numeric_limits<uint32_t>::max();
			const bool inserted = duplicateTracker->lookupOrInsert(hash,
				static_cast<uint32_t>(vertexIndex), *input, &duplicate, &firstVertex);
			if (!inserted)
			{
				addIssue(report, BT_MESH_ISSUE_TEMPORARY_BUDGET, -1,
					static_cast<int64_t>(vertexIndex), static_cast<uint64_t>(config.maxTemporaryBytes), 0.0);
			}
			else if (duplicate)
			{
				addIssue(report, BT_MESH_ISSUE_DUPLICATE_VERTEX, -1,
					static_cast<int64_t>(vertexIndex), static_cast<uint64_t>(firstVertex), 0.0);
				++report->duplicateVertexCount;
			}
		}
	}

	for (size_t triangleIndex = 0; triangleIndex < input->numTriangles; ++triangleIndex)
	{
		++report->checkedTriangles;

		size_t triangleOffset = 0;
		if (!safeMultiply(triangleIndex, input->triangleIndexStride, &triangleOffset))
		{
			addIssue(report, BT_MESH_ISSUE_INVALID_STRIDE,
				static_cast<int64_t>(triangleIndex), -1, 0, static_cast<double>(input->triangleIndexStride));
			break;
		}

		int64_t indices[3] = {0, 0, 0};
		bool indexBufferReadable = true;
		bool hasOutOfRangeIndex = false;
		size_t indexSpanEnd = 0;
		const size_t indexSpanBytes = 3 * indexSize;
		const bool wholeIndexTripletReadable =
			safeAdd(triangleOffset, indexSpanBytes, &indexSpanEnd) && indexSpanEnd <= input->indexBufferBytes;

		if (wholeIndexTripletReadable)
		{
			for (int corner = 0; corner < 3; ++corner)
			{
				const unsigned char* indexSource =
					reinterpret_cast<const unsigned char*>(input->indexBase) +
					triangleOffset + static_cast<size_t>(corner) * indexSize;
				indices[corner] = decodeIndexValue(indexSource, input->indexFormat);
				if (indices[corner] < 0 || static_cast<uint64_t>(indices[corner]) >= input->numVertices)
				{
					addIssue(report, BT_MESH_ISSUE_INDEX_OUT_OF_RANGE,
						static_cast<int64_t>(triangleIndex), static_cast<int64_t>(corner),
						static_cast<uint64_t>(indices[corner]), 0.0);
					++report->outOfRangeIndexCount;
					hasOutOfRangeIndex = true;
				}
			}
		}
		else
		{
			for (int corner = 0; corner < 3; ++corner)
			{
				size_t indexOffset = 0;
				const size_t cornerOffsetBytes = static_cast<size_t>(corner) * indexSize;
				if (!safeAdd(triangleOffset, cornerOffsetBytes, &indexOffset) ||
					indexOffset > input->indexBufferBytes ||
					input->indexBufferBytes - indexOffset < indexSize)
				{
					addIssue(report, BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER,
						static_cast<int64_t>(triangleIndex), -1,
						static_cast<uint64_t>(corner), static_cast<double>(indexOffset));
					++report->truncatedIndexCount;
					indexBufferReadable = false;
					break;
				}

				const unsigned char* indexSource =
					reinterpret_cast<const unsigned char*>(input->indexBase) + indexOffset;
				indices[corner] = decodeIndexValue(indexSource, input->indexFormat);
				if (indices[corner] < 0 || static_cast<uint64_t>(indices[corner]) >= input->numVertices)
				{
					addIssue(report, BT_MESH_ISSUE_INDEX_OUT_OF_RANGE,
						static_cast<int64_t>(triangleIndex), static_cast<int64_t>(corner),
						static_cast<uint64_t>(indices[corner]), 0.0);
					++report->outOfRangeIndexCount;
					hasOutOfRangeIndex = true;
				}
			}
		}

		// Constant stride makes the first missing triangle the end of the readable span.
		if (!indexBufferReadable)
		{
			break;
		}
		if (hasOutOfRangeIndex)
		{
			continue;
		}

		double vertices[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
		bool verticesFinite = true;
		bool vertexDataReadable = true;
		for (int corner = 0; corner < 3; ++corner)
		{
			if (vertexBufferComplete)
			{
				loadVertexCoordinatesCheckedBounds(*input, static_cast<size_t>(indices[corner]),
					vertices[corner]);
				continue;
			}

			bool cornerFinite = true;
			if (!readVertexCoordinates(*input, static_cast<size_t>(indices[corner]),
				vertices[corner], &cornerFinite))
			{
				addIssue(report, BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER,
					static_cast<int64_t>(triangleIndex), static_cast<int64_t>(indices[corner]), 0, 0.0);
				++report->truncatedVertexCount;
				vertexDataReadable = false;
				break;
			}
			verticesFinite = verticesFinite && cornerFinite;
		}
		if (!vertexDataReadable || !verticesFinite)
		{
			continue;
		}

		const double edge1X = vertices[1][0] - vertices[0][0];
		const double edge1Y = vertices[1][1] - vertices[0][1];
		const double edge1Z = vertices[1][2] - vertices[0][2];
		const double edge2X = vertices[2][0] - vertices[0][0];
		const double edge2Y = vertices[2][1] - vertices[0][1];
		const double edge2Z = vertices[2][2] - vertices[0][2];
		const double edge3X = vertices[2][0] - vertices[1][0];
		const double edge3Y = vertices[2][1] - vertices[1][1];
		const double edge3Z = vertices[2][2] - vertices[1][2];

		const double crossX = edge1Y * edge2Z - edge1Z * edge2Y;
		const double crossY = edge1Z * edge2X - edge1X * edge2Z;
		const double crossZ = edge1X * edge2Y - edge1Y * edge2X;
		const double areaSquared = crossX * crossX + crossY * crossY + crossZ * crossZ;
		const double edge1LengthSquared = edge1X * edge1X + edge1Y * edge1Y + edge1Z * edge1Z;
		const double edge2LengthSquared = edge2X * edge2X + edge2Y * edge2Y + edge2Z * edge2Z;
		const double edge3LengthSquared = edge3X * edge3X + edge3Y * edge3Y + edge3Z * edge3Z;
		const double longestEdgeSquared =
			std::max(edge1LengthSquared, std::max(edge2LengthSquared, edge3LengthSquared));

		const bool exactDegenerate = areaSquared == 0.0;
		const bool toleranceDegenerate =
			config.degenerateRelativeEpsilon > 0.0 &&
			areaSquared <= config.degenerateRelativeEpsilon * longestEdgeSquared;
		if (exactDegenerate || toleranceDegenerate)
		{
			addIssue(report, BT_MESH_ISSUE_DEGENERATE_TRIANGLE,
				static_cast<int64_t>(triangleIndex), -1, 0, areaSquared);
			++report->degenerateTriangleCount;
		}
	}

	if (!vertexBufferComplete && report->firstIssueFlags == BT_MESH_ISSUE_NONE)
	{
		addIssue(report, BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER, -1, -1, 0, 0.0);
	}

	finalizeReport(report, config);
	return static_cast<btMeshValidationStatus>(report->status);
}

}  // namespace

extern "C" void btMeshValidationConfigSetDefaults(btMeshValidationConfig* config)
{
	if (config == 0)
	{
		return;
	}
	std::memset(config, 0, sizeof(*config));
	config->structSize = static_cast<uint32_t>(sizeof(btMeshValidationConfig));
	config->abiVersion = BT_MESH_COLLISION_VALIDATOR_ABI_VERSION;
	config->maxTemporaryBytes = BT_MESH_VALIDATOR_DEFAULT_TEMPORARY_BYTES;
	config->maxVertices = BT_MESH_VALIDATOR_DEFAULT_MAX_VERTICES;
	config->maxTriangles = BT_MESH_VALIDATOR_DEFAULT_MAX_TRIANGLES;
	config->maxSamples = BT_MESH_VALIDATOR_MAX_SAMPLES;
	config->degenerateRelativeEpsilon = kDefaultDegenerateRelativeEpsilon;
	config->detectDuplicateVertices = 1;
	config->rejectDuplicateVertices = 1;
	config->stopAfterFirstIssue = 0;
}

extern "C" void btMeshCollisionInputSetDefaults(btMeshCollisionInput* input)
{
	if (input == 0)
	{
		return;
	}
	std::memset(input, 0, sizeof(*input));
	input->structSize = static_cast<uint32_t>(sizeof(btMeshCollisionInput));
	input->abiVersion = BT_MESH_COLLISION_VALIDATOR_ABI_VERSION;
	input->indexFormat = BT_MESH_INDEX_UINT32;
	input->vertexFormat = BT_MESH_VERTEX_FLOAT32;
}

extern "C" void btMeshValidationReportReset(btMeshValidationReport* report)
{
	if (report == 0)
	{
		return;
	}
	std::memset(report, 0, sizeof(*report));
	report->structSize = static_cast<uint32_t>(sizeof(btMeshValidationReport));
	report->abiVersion = BT_MESH_COLLISION_VALIDATOR_ABI_VERSION;
	report->status = BT_MESH_VALIDATION_VALID;
}

extern "C" int btMeshValidationIsAccepted(const btMeshValidationReport* report)
{
	return report != 0 && report->status == BT_MESH_VALIDATION_VALID ? 1 : 0;
}

extern "C" const char* btMeshValidationStatusName(int status)
{
	switch (status)
	{
	case BT_MESH_VALIDATION_VALID:
		return "VALID";
	case BT_MESH_VALIDATION_REJECTED:
		return "REJECTED";
	case BT_MESH_VALIDATION_LIMIT_EXCEEDED:
		return "LIMIT_EXCEEDED";
	case BT_MESH_VALIDATION_INVALID_INPUT:
		return "INVALID_INPUT";
	default:
		return "UNKNOWN";
	}
}

extern "C" const char* btMeshValidationIssueFlagName(uint32_t flag)
{
	switch (flag)
	{
	case BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER:
		return "TRUNCATED_INDEX_BUFFER";
	case BT_MESH_ISSUE_INDEX_OUT_OF_RANGE:
		return "INDEX_OUT_OF_RANGE";
	case BT_MESH_ISSUE_DEGENERATE_TRIANGLE:
		return "DEGENERATE_TRIANGLE";
	case BT_MESH_ISSUE_DUPLICATE_VERTEX:
		return "DUPLICATE_VERTEX";
	case BT_MESH_ISSUE_NON_FINITE_VERTEX:
		return "NON_FINITE_VERTEX";
	case BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER:
		return "TRUNCATED_VERTEX_BUFFER";
	case BT_MESH_ISSUE_UNSUPPORTED_FORMAT:
		return "UNSUPPORTED_FORMAT";
	case BT_MESH_ISSUE_TOO_LARGE:
		return "TOO_LARGE";
	case BT_MESH_ISSUE_TEMPORARY_BUDGET:
		return "TEMPORARY_BUDGET";
	case BT_MESH_ISSUE_INVALID_STRIDE:
		return "INVALID_STRIDE";
	case BT_MESH_ISSUE_EMPTY_MESH:
		return "EMPTY_MESH";
	case BT_MESH_ISSUE_NULL_POINTER:
		return "NULL_POINTER";
	case BT_MESH_ISSUE_INVALID_ARGUMENT:
		return "INVALID_ARGUMENT";
	case BT_MESH_ISSUE_MISSING_BUFFER_BOUNDS:
		return "MISSING_BUFFER_BOUNDS";
	case BT_MESH_ISSUE_NONE:
		return "NONE";
	default:
		return "UNKNOWN_ISSUE";
	}
}

extern "C" btMeshValidationClassification btMeshValidationClassify(const btMeshValidationReport* report)
{
	if (report == 0)
	{
		return BT_MESH_CLASS_INVALID_INPUT;
	}
	if (report->status == BT_MESH_VALIDATION_INVALID_INPUT)
	{
		return BT_MESH_CLASS_INVALID_INPUT;
	}
	if (report->status == BT_MESH_VALIDATION_LIMIT_EXCEEDED)
	{
		return BT_MESH_CLASS_RESOURCE_LIMIT;
	}

	const uint32_t flags = report->issueFlags;
	if (flags & BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER)
	{
		return BT_MESH_CLASS_TRUNCATED_INDEX_BUFFER;
	}
	if (flags & BT_MESH_ISSUE_INDEX_OUT_OF_RANGE)
	{
		return BT_MESH_CLASS_INDEX_OUT_OF_RANGE;
	}
	if (flags & BT_MESH_ISSUE_NON_FINITE_VERTEX)
	{
		return BT_MESH_CLASS_NON_FINITE_VERTEX;
	}
	if (flags & BT_MESH_ISSUE_TRUNCATED_VERTEX_BUFFER)
	{
		return BT_MESH_CLASS_TRUNCATED_VERTEX_BUFFER;
	}
	if (flags & BT_MESH_ISSUE_DEGENERATE_TRIANGLE)
	{
		return BT_MESH_CLASS_DEGENERATE_TRIANGLE;
	}
	if (flags & BT_MESH_ISSUE_DUPLICATE_VERTEX)
	{
		return BT_MESH_CLASS_DUPLICATE_VERTEX;
	}
	return BT_MESH_CLASS_VALID;
}

extern "C" const char* btMeshValidationClassificationName(int classification)
{
	switch (classification)
	{
	case BT_MESH_CLASS_VALID:
		return "VALID";
	case BT_MESH_CLASS_TRUNCATED_INDEX_BUFFER:
		return "TRUNCATED_INDEX_BUFFER";
	case BT_MESH_CLASS_INDEX_OUT_OF_RANGE:
		return "INDEX_OUT_OF_RANGE";
	case BT_MESH_CLASS_DEGENERATE_TRIANGLE:
		return "DEGENERATE_TRIANGLE";
	case BT_MESH_CLASS_DUPLICATE_VERTEX:
		return "DUPLICATE_VERTEX";
	case BT_MESH_CLASS_NON_FINITE_VERTEX:
		return "NON_FINITE_VERTEX";
	case BT_MESH_CLASS_TRUNCATED_VERTEX_BUFFER:
		return "TRUNCATED_VERTEX_BUFFER";
	case BT_MESH_CLASS_RESOURCE_LIMIT:
		return "RESOURCE_LIMIT";
	case BT_MESH_CLASS_INVALID_INPUT:
		return "INVALID_INPUT";
	default:
		return "UNKNOWN_CLASSIFICATION";
	}
}

extern "C" btMeshValidationStatus btValidateMeshCollision(
	const btMeshCollisionInput* input, const btMeshValidationConfig* config,
	btMeshValidationReport* report)
{
	btMeshValidationReport localReport;
	if (report == 0)
	{
		report = &localReport;
	}
	btMeshValidationReportReset(report);

	try
	{
		return validateImpl(input, config, report);
	}
	catch (const std::bad_alloc&)
	{
		addIssue(report, BT_MESH_ISSUE_TEMPORARY_BUDGET, -1, -1, 0, 0.0);
		report->status = BT_MESH_VALIDATION_LIMIT_EXCEEDED;
		std::snprintf(report->reason, sizeof(report->reason),
			"mesh collision validation could not allocate its bounded scratch table");
		return BT_MESH_VALIDATION_LIMIT_EXCEEDED;
	}
	catch (...)
	{
		addIssue(report, BT_MESH_ISSUE_INVALID_ARGUMENT, -1, -1, 0, 0.0);
		report->status = BT_MESH_VALIDATION_INVALID_INPUT;
		std::snprintf(report->reason, sizeof(report->reason), "mesh collision validation failed safely");
		return BT_MESH_VALIDATION_INVALID_INPUT;
	}
}
