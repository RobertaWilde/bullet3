#include "BulletCollision/CollisionShapes/btBvhTriangleMeshShape.h"
#include "BulletCollision/CollisionShapes/btMeshCollisionBuildGuard.h"
#include "BulletCollision/CollisionShapes/btTriangleIndexVertexArray.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

namespace
{

using Clock = std::chrono::steady_clock;

uint64_t nowNanoseconds()
{
	return static_cast<uint64_t>(
		std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
}

void preventOptimization(uint64_t value)
{
#if defined(__GNUC__) || defined(__clang__)
	asm volatile("" : : "r"(value) : "memory");
#else
	volatile uint64_t sink = value;
	(void)sink;
#endif
}

struct GridMesh
{
	std::vector<float> vertices;
	std::vector<uint32_t> indices;
	btTriangleIndexVertexArray array;
	btIndexedMesh indexedMesh;
	size_t vertexCount = 0;
	size_t triangleCount = 0;
};

GridMesh makeGrid(int resolution)
{
	GridMesh mesh;
	const int side = resolution + 1;
	mesh.vertexCount = static_cast<size_t>(side) * side;
	mesh.vertices.resize(mesh.vertexCount * 3);
	for (int y = 0; y < side; ++y)
	{
		for (int x = 0; x < side; ++x)
		{
			const size_t vertex = static_cast<size_t>(y) * side + x;
			mesh.vertices[vertex * 3 + 0] = static_cast<float>(x) * 0.25f;
			mesh.vertices[vertex * 3 + 1] = static_cast<float>(y) * 0.25f;
			mesh.vertices[vertex * 3 + 2] =
				0.02f * std::sin(static_cast<float>(x) * 0.37f) * std::cos(static_cast<float>(y) * 0.31f);
		}
	}

	mesh.triangleCount = static_cast<size_t>(resolution) * resolution * 2;
	mesh.indices.resize(mesh.triangleCount * 3);
	size_t cursor = 0;
	for (int y = 0; y < resolution; ++y)
	{
		for (int x = 0; x < resolution; ++x)
		{
			const uint32_t a = static_cast<uint32_t>(y * side + x);
			const uint32_t b = a + 1;
			const uint32_t c = a + side;
			const uint32_t d = c + 1;
			mesh.indices[cursor++] = a;
			mesh.indices[cursor++] = c;
			mesh.indices[cursor++] = b;
			mesh.indices[cursor++] = b;
			mesh.indices[cursor++] = c;
			mesh.indices[cursor++] = d;
		}
	}

	mesh.indexedMesh.m_numTriangles = static_cast<int>(mesh.triangleCount);
	mesh.indexedMesh.m_triangleIndexBase = reinterpret_cast<const unsigned char*>(mesh.indices.data());
	mesh.indexedMesh.m_triangleIndexStride = 3 * sizeof(uint32_t);
	mesh.indexedMesh.m_numVertices = static_cast<int>(mesh.vertexCount);
	mesh.indexedMesh.m_vertexBase = reinterpret_cast<const unsigned char*>(mesh.vertices.data());
	mesh.indexedMesh.m_vertexStride = 3 * sizeof(float);
	mesh.indexedMesh.m_indexType = PHY_INTEGER;
	mesh.indexedMesh.m_vertexType = PHY_FLOAT;
	mesh.indexedMesh.m_indexBufferBytes = mesh.indices.size() * sizeof(uint32_t);
	mesh.indexedMesh.m_vertexBufferBytes = mesh.vertices.size() * sizeof(float);
	mesh.array.addIndexedMesh(mesh.indexedMesh, PHY_INTEGER);
	return mesh;
}

uint64_t runLegacyBuild(GridMesh& mesh)
{
	btBvhTriangleMeshShape* shape = new btBvhTriangleMeshShape(&mesh.array, true);
	const uint64_t address = reinterpret_cast<uint64_t>(shape);
	delete shape;
	preventOptimization(address);
	return mesh.triangleCount;
}

uint64_t runValidator(GridMesh& mesh, const btMeshValidationConfig& config)
{
	btMeshCollisionInput input;
	if (!btMeshCollisionInputFromIndexedMesh(mesh.indexedMesh,
			mesh.indexedMesh.m_indexBufferBytes, mesh.indexedMesh.m_vertexBufferBytes, &input))
	{
		std::fputs("failed to convert benchmark mesh\n", stderr);
		std::abort();
	}
	btMeshValidationReport report;
	const btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
	if (status != BT_MESH_VALIDATION_VALID)
	{
		std::fprintf(stderr, "benchmark mesh rejected: %s\n", report.reason);
		std::abort();
	}
	preventOptimization(report.checkedTriangles);
	return report.checkedTriangles;
}

template <typename Function>
uint64_t medianNanoseconds(Function function, int warmupCalls, int measuredCalls, int rounds)
{
	uint64_t sink = 0;
	for (int call = 0; call < warmupCalls; ++call)
	{
		sink += function();
	}
	preventOptimization(sink);

	std::vector<uint64_t> samples;
	samples.reserve(rounds);
	for (int round = 0; round < rounds; ++round)
	{
		const uint64_t start = nowNanoseconds();
		for (int call = 0; call < measuredCalls; ++call)
		{
			sink += function();
		}
		const uint64_t elapsed = nowNanoseconds() - start;
		samples.push_back(elapsed / static_cast<uint64_t>(measuredCalls));
	}
	if (sink == std::numeric_limits<uint64_t>::max())
	{
		std::abort();
	}
	std::sort(samples.begin(), samples.end());
	return samples[samples.size() / 2];
}

}  // namespace

int main(int argc, char** argv)
{
	const int resolution = argc > 1 ? std::atoi(argv[1]) : 256;
	const int measuredCalls = argc > 2 ? std::atoi(argv[2]) : 20;
	GridMesh mesh = makeGrid(resolution);
	std::printf("grid vertices=%zu triangles=%zu\n", mesh.vertexCount, mesh.triangleCount);

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const uint64_t legacyBuildNs = medianNanoseconds(
		[&]() { return runLegacyBuild(mesh); }, 3, measuredCalls, 5);
	const uint64_t validatorNs = medianNanoseconds(
		[&]() { return runValidator(mesh, config); }, 5, measuredCalls, 7);

	const double ratio = static_cast<double>(validatorNs) / static_cast<double>(legacyBuildNs);
	std::printf("legacy btBvhTriangleMeshShape build median: %9llu ns/call\n",
		static_cast<unsigned long long>(legacyBuildNs));
	std::printf("mesh collision validation median:         %9llu ns/call\n",
		static_cast<unsigned long long>(validatorNs));
	std::printf("validation/legacy-build ratio:             %.4f (requirement <= 1.1000) %s\n",
		ratio, ratio <= 1.10 ? "PASS" : "FAIL");
	return ratio <= 1.10 ? 0 : 1;
}
