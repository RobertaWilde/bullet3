#include "BulletCollision/CollisionShapes/btBvhTriangleMeshShape.h"
#include "BulletCollision/CollisionShapes/btMeshCollisionBuildGuard.h"
#include "BulletCollision/CollisionShapes/btTriangleIndexVertexArray.h"
#include "BulletCollision/CollisionShapes/btTriangleMesh.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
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

class CountingTriangleCallback : public btTriangleCallback
{
public:
	int triangleCount = 0;

	virtual void processTriangle(btVector3* /*triangle*/, int /*partId*/, int /*triangleIndex*/)
	{
		++triangleCount;
	}
};

btTriangleIndexVertexArray makeQuadArray(std::vector<float>& vertices, std::vector<uint32_t>& indices)
{
	vertices = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
	indices = {0, 1, 2, 0, 2, 3};

	btIndexedMesh mesh;
	mesh.m_numTriangles = 2;
	mesh.m_triangleIndexBase = reinterpret_cast<const unsigned char*>(indices.data());
	mesh.m_triangleIndexStride = 3 * sizeof(uint32_t);
	mesh.m_numVertices = 4;
	mesh.m_vertexBase = reinterpret_cast<const unsigned char*>(vertices.data());
	mesh.m_vertexStride = 3 * sizeof(float);
	mesh.m_indexType = PHY_INTEGER;
	mesh.m_vertexType = PHY_FLOAT;
	mesh.m_indexBufferBytes = indices.size() * sizeof(uint32_t);
	mesh.m_vertexBufferBytes = vertices.size() * sizeof(float);

	btTriangleIndexVertexArray array;
	array.addIndexedMesh(mesh, PHY_INTEGER);
	return array;
}

void testValidMeshCreatesBvhShape()
{
	std::vector<float> vertices;
	std::vector<uint32_t> indices;
	btTriangleIndexVertexArray array = makeQuadArray(vertices, indices);

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	btMeshValidationReport report;
	btBvhTriangleMeshShape* shape =
		btCreateValidatedBvhTriangleMeshShape(&array, true, &config, &report);
	CHECK(shape != 0);
	CHECK(report.status == BT_MESH_VALIDATION_VALID);
	CHECK(report.issueFlags == BT_MESH_ISSUE_NONE);

	if (shape != 0)
	{
		CountingTriangleCallback callback;
		shape->processAllTriangles(&callback, btVector3(-1.0e30f, -1.0e30f, -1.0e30f),
			btVector3(1.0e30f, 1.0e30f, 1.0e30f));
		CHECK(callback.triangleCount == 2);
		CHECK(shape->getName() != 0);
		delete shape;
	}
}

void testInvalidMeshDoesNotCreateShape()
{
	std::vector<float> vertices = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
	std::vector<uint32_t> indices = {0, 1, 999};

	btIndexedMesh mesh;
	mesh.m_numTriangles = 1;
	mesh.m_triangleIndexBase = reinterpret_cast<const unsigned char*>(indices.data());
	mesh.m_triangleIndexStride = 3 * sizeof(uint32_t);
	mesh.m_numVertices = 4;
	mesh.m_vertexBase = reinterpret_cast<const unsigned char*>(vertices.data());
	mesh.m_vertexStride = 3 * sizeof(float);
	mesh.m_vertexType = PHY_FLOAT;
	mesh.m_indexBufferBytes = indices.size() * sizeof(uint32_t);
	mesh.m_vertexBufferBytes = vertices.size() * sizeof(float);

	btTriangleIndexVertexArray array;
	array.addIndexedMesh(mesh, PHY_INTEGER);

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);
	btMeshValidationReport report;
	btBvhTriangleMeshShape* shape =
		btCreateValidatedBvhTriangleMeshShape(&array, true, &config, &report);
	CHECK(shape == 0);
	CHECK(report.status == BT_MESH_VALIDATION_REJECTED);
	CHECK((report.issueFlags & BT_MESH_ISSUE_INDEX_OUT_OF_RANGE) != 0);
}

void testMissingBoundsAreObservable()
{
	btTriangleIndexVertexArray array;
	btIndexedMesh mesh;
	mesh.m_numTriangles = 1;
	mesh.m_triangleIndexStride = 12;
	mesh.m_numVertices = 3;
	mesh.m_vertexStride = 12;
	array.addIndexedMesh(mesh, PHY_INTEGER);

	btMeshValidationReport report;
	btMeshValidationStatus status =
		btValidateTriangleIndexVertexArray(array, 0, &report, 0, 0);
	CHECK(status == BT_MESH_VALIDATION_INVALID_INPUT);
	CHECK((report.issueFlags & BT_MESH_ISSUE_MISSING_BUFFER_BOUNDS) != 0);

	btBvhTriangleMeshShape* shape = btCreateValidatedBvhTriangleMeshShape(&array, true, 0, &report);
	CHECK(shape == 0);
}

void testBtTriangleMeshIntegration()
{
	btMeshValidationReport report;
	btTriangleMesh rawMesh(true, true);
	rawMesh.addTriangle(btVector3(0.0f, 0.0f, 0.0f), btVector3(1.0f, 0.0f, 0.0f),
		btVector3(1.0f, 1.0f, 0.0f));
	rawMesh.addTriangle(btVector3(0.0f, 0.0f, 0.0f), btVector3(1.0f, 1.0f, 0.0f),
		btVector3(0.0f, 1.0f, 0.0f));
	btBvhTriangleMeshShape* rejectedShape =
		btCreateValidatedBvhTriangleMeshShape(&rawMesh, false, 0, &report);
	CHECK(rejectedShape == 0);
	CHECK((report.issueFlags & BT_MESH_ISSUE_DUPLICATE_VERTEX) != 0);

	btTriangleMesh weldedMesh(true, true);
	weldedMesh.addTriangle(btVector3(0.0f, 0.0f, 0.0f), btVector3(1.0f, 0.0f, 0.0f),
		btVector3(1.0f, 1.0f, 0.0f), true);
	weldedMesh.addTriangle(btVector3(0.0f, 0.0f, 0.0f), btVector3(1.0f, 1.0f, 0.0f),
		btVector3(0.0f, 1.0f, 0.0f), true);

	btBvhTriangleMeshShape* shape =
		btCreateValidatedBvhTriangleMeshShape(&weldedMesh, false, 0, &report);
	CHECK(shape != 0);
	CHECK(report.status == BT_MESH_VALIDATION_VALID);
	if (shape != 0)
	{
		CountingTriangleCallback callback;
		shape->processAllTriangles(&callback, btVector3(-1.0e30f, -1.0e30f, -1.0e30f),
			btVector3(1.0e30f, 1.0e30f, 1.0e30f));
		CHECK(callback.triangleCount == 2);
		delete shape;
	}
}

void testConcurrentShapeConstruction()
{
	const int threadCount = 8;
	std::atomic<int> failures(0);
	std::vector<std::thread> threads;
	threads.reserve(threadCount);

	for (int threadIndex = 0; threadIndex < threadCount; ++threadIndex)
	{
		threads.emplace_back([&]() {
			for (int iteration = 0; iteration < 8; ++iteration)
			{
				std::vector<float> vertices;
				std::vector<uint32_t> indices;
				btTriangleIndexVertexArray array = makeQuadArray(vertices, indices);
				btMeshValidationReport report;
				btBvhTriangleMeshShape* shape =
					btCreateValidatedBvhTriangleMeshShape(&array, true, 0, &report);
				if (shape == 0 || report.status != BT_MESH_VALIDATION_VALID)
				{
					failures.fetch_add(1, std::memory_order_relaxed);
					continue;
				}
				CountingTriangleCallback callback;
				shape->processAllTriangles(&callback, btVector3(-10.0f, -10.0f, -10.0f),
					btVector3(10.0f, 10.0f, 10.0f));
				if (callback.triangleCount != 2)
				{
					failures.fetch_add(1, std::memory_order_relaxed);
				}
				delete shape;
			}
		});
	}
	for (std::thread& thread : threads)
	{
		thread.join();
	}
	CHECK(failures.load() == 0);
}

}  // namespace

int main()
{
	testValidMeshCreatesBvhShape();
	testInvalidMeshDoesNotCreateShape();
	testMissingBoundsAreObservable();
	testBtTriangleMeshIntegration();
	testConcurrentShapeConstruction();

	if (g_failures == 0)
	{
		std::printf("btMeshCollisionBuildGuard tests passed\n");
		return 0;
	}
	std::printf("btMeshCollisionBuildGuard tests failed: %d check(s)\n", g_failures);
	return 1;
}
