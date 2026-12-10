#include "BulletCollision/CollisionShapes/btMeshCollisionValidator.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <unordered_set>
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
	return mesh;
}

uint32_t floatBits(float value)
{
	uint32_t bits = 0;
	std::memcpy(&bits, &value, sizeof(bits));
	return bits;
}

struct CoordinateKeyHash
{
	size_t operator()(const std::array<uint32_t, 3>& key) const
	{
		uint64_t hash = 0x9e3779b97f4a7c15ULL;
		for (uint32_t bits : key)
		{
			hash ^= static_cast<uint64_t>(bits) + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
		}
		return static_cast<size_t>(hash);
	}
};

// Conventional full validation baseline: a node-backed duplicate set plus the
// same finite/index/degenerate work performed by the new component. It trusts
// the benchmark vectors because they are known to be fully readable.
uint64_t legacyFullValidation(const GridMesh& mesh)
{
	std::unordered_set<std::array<uint32_t, 3>, CoordinateKeyHash> duplicates;
	duplicates.reserve(mesh.vertexCount * 2);
	uint64_t checksum = 0;

	for (size_t vertex = 0; vertex < mesh.vertexCount; ++vertex)
	{
		const float* p = mesh.vertices.data() + vertex * 3;
		if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
		{
			++checksum;
		}
		std::array<uint32_t, 3> key = {floatBits(p[0]), floatBits(p[1]), floatBits(p[2])};
		if (!duplicates.insert(key).second)
		{
			++checksum;
		}
	}

	const float* vertices = mesh.vertices.data();
	const uint32_t* indices = mesh.indices.data();
	for (size_t triangle = 0; triangle < mesh.triangleCount; ++triangle)
	{
		const uint32_t* triangleIndices = indices + triangle * 3;
		for (int corner = 0; corner < 3; ++corner)
		{
			if (triangleIndices[corner] >= mesh.vertexCount)
			{
				++checksum;
			}
		}
		const float* p0 = vertices + triangleIndices[0] * 3;
		const float* p1 = vertices + triangleIndices[1] * 3;
		const float* p2 = vertices + triangleIndices[2] * 3;
		const double e1x = static_cast<double>(p1[0]) - p0[0];
		const double e1y = static_cast<double>(p1[1]) - p0[1];
		const double e1z = static_cast<double>(p1[2]) - p0[2];
		const double e2x = static_cast<double>(p2[0]) - p0[0];
		const double e2y = static_cast<double>(p2[1]) - p0[1];
		const double e2z = static_cast<double>(p2[2]) - p0[2];
		const double crossX = e1y * e2z - e1z * e2y;
		const double crossY = e1z * e2x - e1x * e2z;
		const double crossZ = e1x * e2y - e1y * e2x;
		const double areaSquared = crossX * crossX + crossY * crossY + crossZ * crossZ;
		const double edge1 = e1x * e1x + e1y * e1y + e1z * e1z;
		const double edge2 = e2x * e2x + e2y * e2y + e2z * e2z;
		const double edge3 =
			(static_cast<double>(p2[0]) - p1[0]) * (static_cast<double>(p2[0]) - p1[0]) +
			(static_cast<double>(p2[1]) - p1[1]) * (static_cast<double>(p2[1]) - p1[1]) +
			(static_cast<double>(p2[2]) - p1[2]) * (static_cast<double>(p2[2]) - p1[2]);
		if (areaSquared == 0.0 || areaSquared <= 1.0e-12 * std::max(edge1, std::max(edge2, edge3)))
		{
			++checksum;
		}
	}
	return checksum + mesh.triangleCount;
}

btMeshCollisionInput makeInput(const GridMesh& mesh)
{
	btMeshCollisionInput input;
	btMeshCollisionInputSetDefaults(&input);
	input.indexBase = mesh.indices.data();
	input.indexBufferBytes = mesh.indices.size() * sizeof(uint32_t);
	input.numTriangles = mesh.triangleCount;
	input.triangleIndexStride = 3 * sizeof(uint32_t);
	input.indexFormat = BT_MESH_INDEX_UINT32;
	input.vertexBase = mesh.vertices.data();
	input.vertexBufferBytes = mesh.vertices.size() * sizeof(float);
	input.numVertices = mesh.vertexCount;
	input.vertexStride = 3 * sizeof(float);
	input.vertexFormat = BT_MESH_VERTEX_FLOAT32;
	return input;
}

uint64_t runComponent(const GridMesh& mesh, const btMeshValidationConfig& config)
{
	btMeshValidationReport report;
	const btMeshCollisionInput input = makeInput(mesh);
	const btMeshValidationStatus status = btValidateMeshCollision(&input, &config, &report);
	if (status != BT_MESH_VALIDATION_VALID)
	{
		std::fprintf(stderr, "component benchmark mesh rejected: %s\n", report.reason);
		std::abort();
	}
	return report.checkedTriangles + report.checkedVertices;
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
			preventOptimization(sink);
		}
		samples.push_back((nowNanoseconds() - start) / static_cast<uint64_t>(measuredCalls));
	}
	if (sink == std::numeric_limits<uint64_t>::max())
	{
		std::abort();
	}
	std::sort(samples.begin(), samples.end());
	return samples[samples.size() / 2];
}

}  // namespace

int main()
{
	const GridMesh mesh = makeGrid(256);
	std::printf("overhead grid vertices=%zu triangles=%zu\n", mesh.vertexCount, mesh.triangleCount);

	btMeshValidationConfig config;
	btMeshValidationConfigSetDefaults(&config);

	const uint64_t legacyNs = medianNanoseconds(
		[&]() { return legacyFullValidation(mesh); }, 3, 20, 5);
	const uint64_t componentNs = medianNanoseconds(
		[&]() { return runComponent(mesh, config); }, 5, 20, 7);
	const double ratio = static_cast<double>(componentNs) / static_cast<double>(legacyNs);
	std::printf("legacy-full-validation median: %9llu ns/call\n",
		static_cast<unsigned long long>(legacyNs));
	std::printf("validated-component median:     %9llu ns/call\n",
		static_cast<unsigned long long>(componentNs));
	std::printf("component/legacy-validation:    %.4f (requirement <= 1.1000) %s\n",
		ratio, ratio <= 1.10 ? "PASS" : "FAIL");
	return ratio <= 1.10 ? 0 : 1;
}
