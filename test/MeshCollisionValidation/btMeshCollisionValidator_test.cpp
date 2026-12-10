#include "BulletCollision/CollisionShapes/btMeshCollisionValidator.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <thread>
#include <vector>

namespace
{

int g_failures = 0;

#define CHECK(condition)                                                                              \
	do                                                                                                 \
	{                                                                                                  \
		if (!(condition))                                                                              \
		{                                                                                              \
			std::printf("CHECK failed %s:%d: %s\n", __FILE__, __LINE__, #condition);                   \
			++g_failures;                                                                              \
		}                                                                                              \
	} while (0)

const float kQuadVertices[12] = {
	0.0f, 0.0f, 0.0f,
	1.0f, 0.0f, 0.0f,
	1.0f, 1.0f, 0.0f,
	0.0f, 1.0f, 0.0f
};

const uint32_t kQuadIndices[6] = {0, 1, 2, 0, 2, 3};

btMeshCollisionInput makeQuadInput()
{
	btMeshCollisionInput input;
	btMeshCollisionInputSetDefaults(&input);
	input.indexBase = kQuadIndices;
	input.indexBufferBytes = sizeof(kQuadIndices);
	input.numTriangles = 2;
	input.triangleIndexStride = 3 * sizeof(uint32_t);
	input.indexFormat = BT_MESH_INDEX_UINT32;
	input.vertexBase = kQuadVertices;
	input.vertexBufferBytes = sizeof(kQuadVertices);
	input.numVertices = 4;
	input.vertexStride = 3 * sizeof(float);
	input.vertexFormat = BT_MESH_VERTEX_FLOAT32;
	return input;
}

void testValidMeshAndScalarFormats()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	btMeshValidationReport report;
	btMeshCollisionInput validInput = makeQuadInput();
	btMeshValidationStatus status = btValidateMeshCollision(&validInput, &config, &report);
	CHECK(status == BT_MESH_VALIDATION_VALID);
	CHECK(report.status == BT_MESH_VALIDATION_VALID);
	CHECK(report.issueFlags == BT_MESH_ISSUE_NONE);
	CHECK(report.checkedTriangles == 2);
	CHECK(report.checkedVertices == 4);
	CHECK(report.sampleCount == 0);
	CHECK(report.temporaryBytes <= config.maxTemporaryBytes);
	CHECK(btMeshValidationIsAccepted(&report) != 0);

	std::vector<uint8_t> indices8 = {0, 1, 2, 0, 2, 3};
	btMeshCollisionInput input8 = makeQuadInput();
	input8.indexBase = indices8.data();
	input8.indexBufferBytes = indices8.size() * sizeof(uint8_t);
	input8.triangleIndexStride = 3 * sizeof(uint8_t);
	input8.indexFormat = BT_MESH_INDEX_UINT8;
	btMeshValidationReport report8;
	CHECK(btValidateMeshCollision(&input8, &config, &report8) == BT_MESH_VALIDATION_VALID);

	std::vector<uint16_t> indices16 = {0, 1, 2, 0, 2, 3};
	btMeshCollisionInput input16 = makeQuadInput();
	input16.indexBase = indices16.data();
	input16.indexBufferBytes = indices16.size() * sizeof(uint16_t);
	input16.triangleIndexStride = 3 * sizeof(uint16_t);
	input16.indexFormat = BT_MESH_INDEX_UINT16;
	btMeshValidationReport report16;
	CHECK(btValidateMeshCollision(&input16, &config, &report16) == BT_MESH_VALIDATION_VALID);

	const double doubleVertices[12] = {
		0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0};
	btMeshCollisionInput doubleInput = makeQuadInput();
	doubleInput.vertexBase = doubleVertices;
	doubleInput.vertexBufferBytes = sizeof(doubleVertices);
	doubleInput.vertexStride = 3 * sizeof(double);
	doubleInput.vertexFormat = BT_MESH_VERTEX_FLOAT64;
	btMeshValidationReport doubleReport;
	CHECK(btValidateMeshCollision(&doubleInput, &config, &doubleReport) == BT_MESH_VALIDATION_VALID);
}

void testOutOfRangeIndices()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const uint32_t outOfRangeIndices[3] = {0, 1, 4};
	btMeshCollisionInput input = makeQuadInput();
	input.indexBase = outOfRangeIndices;
	input.indexBufferBytes = sizeof(outOfRangeIndices);
	input.numTriangles = 1;
	input.triangleIndexStride = 3 * sizeof(uint32_t);

	btMeshValidationReport report;
	btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
	CHECK(status == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_INDEX_OUT_OF_RANGE) != 0);
	CHECK(report.outOfRangeIndexCount == 1);
	CHECK(report.sampleCount >= 1);
	CHECK(report.samples[0].issueFlag == BT_MESH_ISSUE_INDEX_OUT_OF_RANGE);
	CHECK(report.samples[0].triangleIndex == 0);
	CHECK(report.samples[0].vertexIndex == 2);
	CHECK(report.samples[0].indexValue == 4);

	const int32_t negativeIndices[3] = {0, 1, -1};
	btMeshCollisionInput signedInput = makeQuadInput();
	signedInput.indexBase = negativeIndices;
	signedInput.indexBufferBytes = sizeof(negativeIndices);
	signedInput.numTriangles = 1;
	signedInput.triangleIndexStride = 3 * sizeof(int32_t);
	signedInput.indexFormat = BT_MESH_INDEX_INT32;
	btMeshValidationReport signedReport;
	CHECK(btValidateMeshCollision(&signedInput, &config, &signedReport) == BT_MESH_VALIDATION_REJECTED);
	CHECK(signedReport.outOfRangeIndexCount == 1);
	CHECK(signedReport.samples[0].indexValue == std::numeric_limits<uint64_t>::max());
}

void testDegenerateTriangles()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const float collinearVertices[9] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f};
	const uint32_t collinearIndices[3] = {0, 1, 2};
	btMeshCollisionInput input;
	btMeshCollisionInputSetDefaults(&input);
	input.indexBase = collinearIndices;
	input.indexBufferBytes = sizeof(collinearIndices);
	input.numTriangles = 1;
	input.triangleIndexStride = 3 * sizeof(uint32_t);
	input.indexFormat = BT_MESH_INDEX_UINT32;
	input.vertexBase = collinearVertices;
	input.vertexBufferBytes = sizeof(collinearVertices);
	input.numVertices = 3;
	input.vertexStride = 3 * sizeof(float);
	input.vertexFormat = BT_MESH_VERTEX_FLOAT32;

	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(&input, &config, &report) == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_DEGENERATE_TRIANGLE) != 0);
	CHECK(report.degenerateTriangleCount == 1);
	CHECK(report.samples[0].geometryValue == 0.0);

	const uint32_t repeatedIndex[3] = {0, 0, 1};
	btMeshCollisionInput repeatedInput = input;
	repeatedInput.indexBase = repeatedIndex;
	repeatedInput.indexBufferBytes = sizeof(repeatedIndex);
	btMeshValidationReport repeatedReport;
	CHECK(btValidateMeshCollision(&repeatedInput, &config, &repeatedReport) == BT_MESH_VALIDATION_REJECTED);
	CHECK((repeatedReport.issueFlags & BT_MESH_ISSUE_DEGENERATE_TRIANGLE) != 0);
}

void testDuplicateVertices()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const float duplicatedVertices[15] = {
		0.0f, 0.0f, 0.0f,
		1.0f, 0.0f, 0.0f,
		1.0f, 1.0f, 0.0f,
		0.0f, 1.0f, 0.0f,
		0.0f, 0.0f, 0.0f
	};
	btMeshCollisionInput input = makeQuadInput();
	input.vertexBase = duplicatedVertices;
	input.vertexBufferBytes = sizeof(duplicatedVertices);
	input.numVertices = 5;
	input.vertexStride = 3 * sizeof(float);

	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(&input, &config, &report) == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_DUPLICATE_VERTEX) != 0);
	CHECK(report.duplicateVertexCount == 1);
	CHECK(report.samples[0].issueFlag == BT_MESH_ISSUE_DUPLICATE_VERTEX);
	CHECK(report.samples[0].vertexIndex == 4);
	CHECK(report.samples[0].indexValue == 0);

	config.rejectDuplicateVertices = 0;
	btMeshValidationReport diagnosticReport;
	CHECK(btValidateMeshCollision(&input, &config, &diagnosticReport) == BT_MESH_VALIDATION_VALID);
	CHECK((diagnosticReport.issueFlags & BT_MESH_ISSUE_DUPLICATE_VERTEX) != 0);
	CHECK(diagnosticReport.duplicateVertexCount == 1);
}

void testTruncatedIndexBuffer()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	std::vector<uint32_t> truncatedIndices(5);
	truncatedIndices[0] = 0;
	truncatedIndices[1] = 1;
	truncatedIndices[2] = 2;
	truncatedIndices[3] = 0;
	truncatedIndices[4] = 2;

	btMeshCollisionInput input = makeQuadInput();
	input.indexBase = truncatedIndices.data();
	input.indexBufferBytes = truncatedIndices.size() * sizeof(uint32_t);
	input.numTriangles = 2;
	input.triangleIndexStride = 3 * sizeof(uint32_t);

	btMeshValidationReport report;
	btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
	CHECK(status == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER) != 0);
	CHECK(report.truncatedIndexCount == 1);
	CHECK(report.sampleCount >= 1);
	CHECK(report.samples[0].triangleIndex == 1);

	std::vector<uint32_t> oneTriangleIndices = {0, 1, 2};
	btMeshCollisionInput severelyTruncated = makeQuadInput();
	severelyTruncated.indexBase = oneTriangleIndices.data();
	severelyTruncated.indexBufferBytes = oneTriangleIndices.size() * sizeof(uint32_t);
	severelyTruncated.numTriangles = 4;
	CHECK(btValidateMeshCollision(&severelyTruncated, &config, &report) == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_TRUNCATED_INDEX_BUFFER) != 0);
}

void testNonFiniteVertices()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const float nanVertices[12] = {
		std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f,
		1.0f, 0.0f, 0.0f,
		1.0f, 1.0f, 0.0f,
		0.0f, 1.0f, 0.0f
	};
	btMeshCollisionInput nanInput = makeQuadInput();
	nanInput.vertexBase = nanVertices;
	nanInput.vertexBufferBytes = sizeof(nanVertices);

	btMeshValidationReport nanReport;
	CHECK(btValidateMeshCollision(&nanInput, &config, &nanReport) == BT_MESH_VALIDATION_REJECTED);
	CHECK((nanReport.issueFlags & BT_MESH_ISSUE_NON_FINITE_VERTEX) != 0);
	CHECK(nanReport.nonFiniteVertexCount == 1);

	const float infiniteVertices[12] = {
		std::numeric_limits<float>::infinity(), 0.0f, 0.0f,
		1.0f, 0.0f, 0.0f,
		1.0f, 1.0f, 0.0f,
		0.0f, 1.0f, 0.0f
	};
	btMeshCollisionInput infInput = makeQuadInput();
	infInput.vertexBase = infiniteVertices;
	infInput.vertexBufferBytes = sizeof(infiniteVertices);
	btMeshValidationReport infReport;
	CHECK(btValidateMeshCollision(&infInput, &config, &infReport) == BT_MESH_VALIDATION_REJECTED);
	CHECK(infReport.nonFiniteVertexCount == 1);
}

void testHugeMeshRejectedByCountLimit()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	config.maxVertices = 1000000;
	config.maxTriangles = 1000000;

	btMeshCollisionInput hugeInput;
	btMeshCollisionInputSetDefaults(&hugeInput);
	hugeInput.indexBase = reinterpret_cast<const void*>(static_cast<uintptr_t>(0x1));
	hugeInput.indexBufferBytes = 0;
	hugeInput.numTriangles = 10000000;
	hugeInput.triangleIndexStride = 12;
	hugeInput.indexFormat = BT_MESH_INDEX_UINT32;
	hugeInput.vertexBase = reinterpret_cast<const void*>(static_cast<uintptr_t>(0x1));
	hugeInput.vertexBufferBytes = 0;
	hugeInput.numVertices = 10000000;
	hugeInput.vertexStride = 12;
	hugeInput.vertexFormat = BT_MESH_VERTEX_FLOAT32;

	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(&hugeInput, &config, &report) == BT_MESH_VALIDATION_LIMIT_EXCEEDED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_TOO_LARGE) != 0);
	CHECK(report.temporaryBytes == 0);
}

void testTemporaryMemoryHardCap()
{
	const size_t vertexCount = 200000;
	std::vector<float> vertices(vertexCount * 3);
	for (size_t vertex = 0; vertex < vertexCount; ++vertex)
	{
		vertices[vertex * 3 + 0] = static_cast<float>(vertex) * 0.001f;
		vertices[vertex * 3 + 1] = static_cast<float>(vertex % 1009) * 0.001f;
		vertices[vertex * 3 + 2] = static_cast<float>((vertex * 7) % 1013) * 0.001f;
	}

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	config.maxTemporaryBytes = 4096;
	config.maxVertices = vertexCount;
	config.maxTriangles = 1;

	btMeshCollisionInput input;
	btMeshCollisionInputSetDefaults(&input);
	input.vertexBase = vertices.data();
	input.vertexBufferBytes = vertices.size() * sizeof(float);
	input.numVertices = vertexCount;
	input.vertexStride = 3 * sizeof(float);
	input.vertexFormat = BT_MESH_VERTEX_FLOAT32;

	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(&input, &config, &report) == BT_MESH_VALIDATION_LIMIT_EXCEEDED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_TEMPORARY_BUDGET) != 0);
	CHECK(report.checkedVertices == vertexCount);
	CHECK(report.temporaryBytes <= config.maxTemporaryBytes);
	CHECK(report.temporaryLimit == config.maxTemporaryBytes);
}

void testBoundedDiagnosticSamples()
{
	const size_t triangleCount = 100;
	std::vector<uint32_t> indices(triangleCount * 3, 4);
	for (size_t triangle = 0; triangle < triangleCount; ++triangle)
	{
		indices[triangle * 3 + 0] = 0;
		indices[triangle * 3 + 1] = 1;
		indices[triangle * 3 + 2] = 999;
	}

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	btMeshCollisionInput input = makeQuadInput();
	input.indexBase = indices.data();
	input.indexBufferBytes = indices.size() * sizeof(uint32_t);
	input.numTriangles = triangleCount;
	input.triangleIndexStride = 3 * sizeof(uint32_t);

	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(&input, &config, &report) == BT_MESH_VALIDATION_REJECTED);
	CHECK(report.outOfRangeIndexCount == triangleCount);
	CHECK(report.sampleCount == BT_MESH_VALIDATOR_MAX_SAMPLES);
}

void testConcurrentReadOnlyCalls()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	const btMeshCollisionInput validInput = makeQuadInput();

	const uint32_t badIndices[3] = {0, 1, 999};
	btMeshCollisionInput invalidInput = makeQuadInput();
	invalidInput.indexBase = badIndices;
	invalidInput.indexBufferBytes = sizeof(badIndices);
	invalidInput.numTriangles = 1;

	const int threadCount = 32;
	const int iterationsPerThread = 200;
	std::atomic<int> failures(0);
	std::vector<std::thread> threads;
	threads.reserve(threadCount);

	for (int thread = 0; thread < threadCount; ++thread)
	{
		threads.emplace_back([&, thread]() {
			for (int iteration = 0; iteration < iterationsPerThread; ++iteration)
			{
				btMeshValidationReport report;
				const btMeshCollisionInput& input = ((thread + iteration) & 1) ? invalidInput : validInput;
				const btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
				if (input.indexBase == validInput.indexBase)
				{
					if (status != BT_MESH_VALIDATION_VALID || report.issueFlags != 0)
					{
						failures.fetch_add(1, std::memory_order_relaxed);
					}
				}
				else if (status != BT_MESH_VALIDATION_REJECTED ||
					(report.issueFlags & BT_MESH_ISSUE_INDEX_OUT_OF_RANGE) == 0)
				{
					failures.fetch_add(1, std::memory_order_relaxed);
				}
			}
		});
	}
	for (std::thread& thread : threads)
	{
		thread.join();
	}
	CHECK(failures.load() == 0);
}

void testNullArguments()
{
	btMeshValidationReport report;
	CHECK(btValidateMeshCollision(0, 0, &report) == BT_MESH_VALIDATION_INVALID_INPUT);
	CHECK((report.issueFlags & BT_MESH_ISSUE_NULL_POINTER) != 0);

	const btMeshCollisionInput input = makeQuadInput();
	CHECK(btValidateMeshCollision(&input, 0, 0) == BT_MESH_VALIDATION_VALID);

	btMeshCollisionInput emptyInput;
	btMeshCollisionInputSetDefaults(&emptyInput);
	btMeshValidationReport emptyReport;
	CHECK(btValidateMeshCollision(&emptyInput, 0, &emptyReport) == BT_MESH_VALIDATION_REJECTED);
	CHECK((emptyReport.issueFlags & BT_MESH_ISSUE_EMPTY_MESH) != 0);
}

void testCanonicalClassification()
{
	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	btMeshValidationReport validReport;
	const btMeshCollisionInput validInput = makeQuadInput();
	btValidateMeshCollision(&validInput, &config, &validReport);
	CHECK(btMeshValidationClassify(&validReport) == BT_MESH_CLASS_VALID);
	CHECK(std::strcmp(btMeshValidationClassificationName(BT_MESH_CLASS_VALID), "VALID") == 0);

	const uint32_t outOfRangeIndices[3] = {0, 1, 7};
	btMeshCollisionInput outOfRange = makeQuadInput();
	outOfRange.indexBase = outOfRangeIndices;
	outOfRange.indexBufferBytes = sizeof(outOfRangeIndices);
	outOfRange.numTriangles = 1;
	outOfRange.triangleIndexStride = 3 * sizeof(uint32_t);
	btMeshValidationReport outOfRangeReport;
	btValidateMeshCollision(&outOfRange, &config, &outOfRangeReport);
	CHECK(btMeshValidationClassify(&outOfRangeReport) == BT_MESH_CLASS_INDEX_OUT_OF_RANGE);

	const float degenerateVertices[9] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 3.0f, 0.0f, 0.0f};
	const uint32_t degenerateIndices[3] = {0, 1, 2};
	btMeshCollisionInput degenerate;
	btMeshCollisionInputSetDefaults(&degenerate);
	degenerate.indexBase = degenerateIndices;
	degenerate.indexBufferBytes = sizeof(degenerateIndices);
	degenerate.numTriangles = 1;
	degenerate.triangleIndexStride = 3 * sizeof(uint32_t);
	degenerate.vertexBase = degenerateVertices;
	degenerate.vertexBufferBytes = sizeof(degenerateVertices);
	degenerate.numVertices = 3;
	degenerate.vertexStride = 3 * sizeof(float);
	btMeshValidationReport degenerateReport;
	btValidateMeshCollision(&degenerate, &config, &degenerateReport);
	CHECK(btMeshValidationClassify(&degenerateReport) == BT_MESH_CLASS_DEGENERATE_TRIANGLE);

	const float duplicateVertices[15] = {
		0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f,
		0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
	btMeshCollisionInput duplicate = makeQuadInput();
	duplicate.vertexBase = duplicateVertices;
	duplicate.vertexBufferBytes = sizeof(duplicateVertices);
	duplicate.numVertices = 5;
	btMeshValidationReport duplicateReport;
	btValidateMeshCollision(&duplicate, &config, &duplicateReport);
	CHECK(btMeshValidationClassify(&duplicateReport) == BT_MESH_CLASS_DUPLICATE_VERTEX);
}

}  // namespace

int main()
{
	testValidMeshAndScalarFormats();
	testOutOfRangeIndices();
	testDegenerateTriangles();
	testDuplicateVertices();
	testTruncatedIndexBuffer();
	testNonFiniteVertices();
	testHugeMeshRejectedByCountLimit();
	testTemporaryMemoryHardCap();
	testBoundedDiagnosticSamples();
	testConcurrentReadOnlyCalls();
	testNullArguments();
	testCanonicalClassification();

	if (g_failures == 0)
	{
		std::printf("btMeshCollisionValidator tests passed\n");
		return 0;
	}
	std::printf("btMeshCollisionValidator tests failed: %d check(s)\n", g_failures);
	return 1;
}
