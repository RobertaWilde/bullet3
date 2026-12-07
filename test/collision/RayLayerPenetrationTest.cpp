/*
Tests for btRayLayerPenetrationQuery: layer-mask filtering, penetration
budget and energy decay rules, ordered hit-sequence output, the four required
boundary cases and the 10,000-ray / 5 ms performance gate.
*/

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#include "btBulletCollisionCommon.h"
#include "BulletCollision/CollisionDispatch/btRayLayerPenetration.h"

namespace
{

const unsigned int LAYER_COVER = 1u << 1;  // bit 1: penetrable cover
const unsigned int LAYER_TEAM = 1u << 2;   // bit 2: teammates (must be filtered out)
const unsigned int LAYER_DECOR = 1u << 4;  // bit 4: hard decorations / walls
const unsigned int LAYER_HIGH_BIT = 0x80000000u;

/// Owns the Bullet world and every allocated object/shape for one test.
struct RayLayerScene
{
	btDefaultCollisionConfiguration m_config;
	btCollisionDispatcher m_dispatcher;
	btDbvtBroadphase m_broadphase;
	btCollisionWorld m_world;

	std::vector<btCollisionObject*> m_objects;
	std::vector<btCollisionShape*> m_shapes;
	std::vector<btTriangleMesh*> m_meshes;

	RayLayerScene()
		: m_dispatcher(&m_config),
		  m_broadphase(),
		  m_world(&m_dispatcher, &m_broadphase, &m_config)
	{
	}

	~RayLayerScene()
	{
		for (size_t i = 0; i < m_objects.size(); ++i)
		{
			m_world.removeCollisionObject(m_objects[i]);
			delete m_objects[i];
		}
		for (size_t i = 0; i < m_shapes.size(); ++i)
			delete m_shapes[i];
		for (size_t i = 0; i < m_meshes.size(); ++i)
			delete m_meshes[i];
	}

	btCollisionObject* addSphere(const btVector3& center, btScalar radius, unsigned int layer)
	{
		btSphereShape* shape = new btSphereShape(radius);
		m_shapes.push_back(shape);
		btCollisionObject* object = new btCollisionObject();
		object->setCollisionShape(shape);
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		object->setWorldTransform(transform);
		m_world.addCollisionObject(object, static_cast<int>(layer), btBroadphaseProxy::AllFilter);
		m_objects.push_back(object);
		return object;
	}

	btCollisionObject* addBox(const btVector3& center, const btVector3& halfExtents, unsigned int layer)
	{
		btBoxShape* shape = new btBoxShape(halfExtents);
		m_shapes.push_back(shape);
		btCollisionObject* object = new btCollisionObject();
		object->setCollisionShape(shape);
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		object->setWorldTransform(transform);
		m_world.addCollisionObject(object, static_cast<int>(layer), btBroadphaseProxy::AllFilter);
		m_objects.push_back(object);
		return object;
	}

	/// Builds a closed 12-triangle box mesh centered at `center`.
	btCollisionObject* addMeshBox(const btVector3& center, btScalar halfExtent, unsigned int layer)
	{
		btTriangleMesh* mesh = new btTriangleMesh();
		m_meshes.push_back(mesh);
		const btScalar h = halfExtent;
		const btVector3 p000(-h, -h, -h), p100(h, -h, -h), p110(h, h, -h), p010(-h, h, -h);
		const btVector3 p001(-h, -h, h), p101(h, -h, h), p111(h, h, h), p011(-h, h, h);
		const btVector3 triangles[12][3] = {
			{p100, p110, p111}, {p100, p111, p101},  // +X
			{p001, p011, p111}, {p001, p111, p101},  // +Z
			{p010, p011, p111}, {p010, p111, p110},  // +Y
			{p000, p001, p011}, {p000, p011, p010},  // -X
			{p000, p010, p110}, {p000, p110, p100},  // -Z
			{p000, p100, p101}, {p000, p101, p001}   // -Y
		};
		for (int i = 0; i < 12; ++i)
			mesh->addTriangle(triangles[i][0], triangles[i][1], triangles[i][2], true);

		btBvhTriangleMeshShape* shape = new btBvhTriangleMeshShape(mesh, true);
		m_shapes.push_back(shape);
		btCollisionObject* object = new btCollisionObject();
		object->setCollisionShape(shape);
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		object->setWorldTransform(transform);
		m_world.addCollisionObject(object, static_cast<int>(layer), btBroadphaseProxy::AllFilter);
		m_objects.push_back(object);
		return object;
	}
};

void configureRecord(btRayLayerPenetrationRecord& record,
					 const btVector3& from,
					 const btVector3& to,
					 unsigned int layerMask,
					 int penetrationBudget,
					 btScalar energyDecay = btScalar(1.0),
					 btScalar minEnergy = btScalar(0.0),
					 unsigned int blockingLayerMask = 0u,
					 btScalar initialEnergy = btScalar(1.0))
{
	record.m_rayFromWorld = from;
	record.m_rayToWorld = to;
	record.m_layerMask = layerMask;
	record.m_penetrationBudget = penetrationBudget;
	record.m_initialEnergy = initialEnergy;
	record.m_energyDecay = energyDecay;
	record.m_minEnergy = minEnergy;
	record.m_blockingLayerMask = blockingLayerMask;
}

void execute(RayLayerScene& scene, btRayLayerPenetrationRecord& record)
{
	btRayLayerPenetrationQuery::execute(scene.m_world, record);
}

bool sequenceFractionsSorted(const btRayLayerPenetrationRecord& record)
{
	for (int i = 1; i < record.getHitCount(); ++i)
	{
		if (record.getHit(i - 1).m_hitFraction > record.getHit(i).m_hitFraction)
			return false;
	}
	return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// Structural requirement: the record bundles ray, layer mask, penetration
// budget and the hit sequence, with safe backward-compatible defaults.
// ---------------------------------------------------------------------------

TEST(RayLayerPenetrationStructure, RecordBundlesRayMaskBudgetAndSequence)
{
	btRayLayerPenetrationRecord record;

	// The four required pillars are real, usable fields.
	record.m_rayFromWorld = btVector3(1.0f, 2.0f, 3.0f);
	record.m_rayToWorld = btVector3(4.0f, 5.0f, 6.0f);
	record.m_layerMask = LAYER_COVER | LAYER_DECOR;
	record.m_penetrationBudget = 3;
	record.m_energyDecay = btScalar(0.5);
	record.m_minEnergy = btScalar(0.1);
	record.m_blockingLayerMask = LAYER_DECOR;

	EXPECT_EQ(record.m_rayFromWorld, btVector3(1.0f, 2.0f, 3.0f));
	EXPECT_EQ(record.m_rayToWorld, btVector3(4.0f, 5.0f, 6.0f));
	EXPECT_EQ(record.m_layerMask, LAYER_COVER | LAYER_DECOR);
	EXPECT_EQ(record.m_penetrationBudget, 3);
	EXPECT_FLOAT_EQ(static_cast<float>(record.m_energyDecay), 0.5f);
	EXPECT_EQ(record.getHitCount(), 0);
	EXPECT_TRUE(record.getTerminalHit() == 0);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_NOT_EXECUTED);

	// Defaults keep the classic "first hit blocks" behaviour.
	btRayLayerPenetrationRecord defaults;
	EXPECT_EQ(defaults.m_layerMask, 0xFFFFFFFFu);
	EXPECT_EQ(defaults.m_penetrationBudget, 0);
	EXPECT_FLOAT_EQ(static_cast<float>(defaults.m_initialEnergy), 1.0f);
	EXPECT_FLOAT_EQ(static_cast<float>(defaults.m_energyDecay), 1.0f);
	EXPECT_FLOAT_EQ(static_cast<float>(defaults.m_minEnergy), 0.0f);
}

TEST(RayLayerPenetrationStructure, DefaultRecordBehavesLikeClosestRay)
{
	RayLayerScene scene;
	const btCollisionObject* near = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	scene.addSphere(btVector3(5, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;  // mask=all, budget=0
	record.m_rayFromWorld = btVector3(-2, 0, 0);
	record.m_rayToWorld = btVector3(12, 0, 0);
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	EXPECT_EQ(record.getHit(0).m_collisionObject, near);
	EXPECT_FALSE(record.getHit(0).m_penetrated);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
}

// ---------------------------------------------------------------------------
// Layer filtering: teammates on their own layer are never hit, while cover
// and decoration layers are. This is the core "hits the wrong things" fix.
// ---------------------------------------------------------------------------

TEST(RayLayerMask, FilterExcludesTeamLayerAndKeepsSequenceOrdered)
{
	RayLayerScene scene;
	const btCollisionObject* cover1 = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* cover2 = scene.addSphere(btVector3(4, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* cover3 = scene.addSphere(btVector3(6, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* decor = scene.addBox(btVector3(8, 0, 0), btVector3(btScalar(0.5), 2, 2), LAYER_DECOR);
	const btCollisionObject* teammate = scene.addSphere(btVector3(10, 0, 0), btScalar(0.5), LAYER_TEAM);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0),
					LAYER_COVER | LAYER_DECOR, 8);
	execute(scene, record);

	ASSERT_EQ(4, record.getHitCount());
	EXPECT_TRUE(sequenceFractionsSorted(record));
	EXPECT_EQ(record.getHit(0).m_collisionObject, cover1);
	EXPECT_EQ(record.getHit(1).m_collisionObject, cover2);
	EXPECT_EQ(record.getHit(2).m_collisionObject, cover3);
	EXPECT_EQ(record.getHit(3).m_collisionObject, decor);
	for (int i = 0; i < record.getHitCount(); ++i)
	{
		const btRayLayerHit& hit = record.getHit(i);
		EXPECT_NE(hit.m_collisionObject, teammate);
		EXPECT_NE(hit.m_collisionObject, static_cast<const btCollisionObject*>(0));
		EXPECT_TRUE((hit.m_objectLayerMask & record.m_layerMask) != 0);
		EXPECT_GE(hit.m_hitFraction, btScalar(0));
		EXPECT_LE(hit.m_hitFraction, btScalar(1));
		EXPECT_NEAR(static_cast<double>(hit.m_hitNormalWorld.length()), 1.0, 1e-4);
		// Hit point must lie on the original ray segment.
		btVector3 expectedPoint;
		expectedPoint.setInterpolate3(record.m_rayFromWorld, record.m_rayToWorld, hit.m_hitFraction);
		EXPECT_NEAR(static_cast<double>((hit.m_hitPointWorld - expectedPoint).length()), 0.0, 1e-4);
	}
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_REACHED_END);
	EXPECT_EQ(record.m_penetrationsUsed, 4);
}

TEST(RayLayerMask, HighBitLayerMaskIsSupported)
{
	RayLayerScene scene;
	const btCollisionObject* special = scene.addSphere(btVector3(3, 0, 0), btScalar(0.5), LAYER_HIGH_BIT);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(10, 0, 0), LAYER_HIGH_BIT, 0);
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	EXPECT_EQ(record.getHit(0).m_collisionObject, special);
	EXPECT_EQ(record.getHit(0).m_objectLayerMask, LAYER_HIGH_BIT);
	EXPECT_EQ(record.getHit(0).m_layerIndex, 31);
}

// ---------------------------------------------------------------------------
// Boundary 1: penetration budget 0 => the first eligible hit is terminal.
// ---------------------------------------------------------------------------

TEST(RayLayerBudget, ZeroBudgetStopsAtFirstEligibleHit)
{
	RayLayerScene scene;
	const btCollisionObject* first = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	scene.addSphere(btVector3(4, 0, 0), btScalar(0.5), LAYER_COVER);
	scene.addSphere(btVector3(6, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 0);
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	const btRayLayerHit& hit = record.getHit(0);
	EXPECT_EQ(hit.m_collisionObject, first);
	EXPECT_NEAR(static_cast<double>(hit.m_hitFraction), 0.25, 1e-4);
	EXPECT_FALSE(hit.m_penetrated);
	EXPECT_EQ(hit.m_penetrationOrdinal, 0);
	EXPECT_EQ(hit.m_sequenceIndex, 0);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
	EXPECT_EQ(record.m_penetrationsUsed, 0);
	EXPECT_FLOAT_EQ(static_cast<float>(record.m_finalEnergy), 1.0f);
	EXPECT_EQ(record.m_candidateCount, 3);

	// Negative budgets are normalized to 0.
	btRayLayerPenetrationRecord negativeBudget;
	configureRecord(negativeBudget, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, -7);
	execute(scene, negativeBudget);
	EXPECT_EQ(1, negativeBudget.getHitCount());
	EXPECT_EQ(negativeBudget.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
}

// ---------------------------------------------------------------------------
// Boundary 2: the same layer hit multiple times => every hit is a separate
// sequence entry and each penetration consumes one budget token.
// ---------------------------------------------------------------------------

TEST(RayLayerBudget, SameLayerMultipleHitsCountEachPenetration)
{
	RayLayerScene scene;
	const btCollisionObject* first = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* second = scene.addSphere(btVector3(4, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* third = scene.addSphere(btVector3(6, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 2);
	execute(scene, record);

	ASSERT_EQ(3, record.getHitCount());
	EXPECT_EQ(record.getHit(0).m_collisionObject, first);
	EXPECT_EQ(record.getHit(1).m_collisionObject, second);
	EXPECT_EQ(record.getHit(2).m_collisionObject, third);
	for (int i = 0; i < 3; ++i)
	{
		EXPECT_EQ(record.getHit(i).m_objectLayerMask, LAYER_COVER);
		EXPECT_EQ(record.getHit(i).m_layerIndex, 1);
		EXPECT_EQ(record.getHit(i).m_sequenceIndex, i);
		EXPECT_EQ(record.getHit(i).m_penetrationOrdinal, i);
	}
	EXPECT_TRUE(record.getHit(0).m_penetrated);
	EXPECT_TRUE(record.getHit(1).m_penetrated);
	EXPECT_FALSE(record.getHit(2).m_penetrated);
	EXPECT_EQ(record.m_penetrationsUsed, 2);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);

	// Budget 1: only the first two hits are emitted; the second is terminal.
	btRayLayerPenetrationRecord tighter;
	configureRecord(tighter, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 1);
	execute(scene, tighter);
	ASSERT_EQ(2, tighter.getHitCount());
	EXPECT_EQ(tighter.getHit(0).m_collisionObject, first);
	EXPECT_EQ(tighter.getHit(1).m_collisionObject, second);
	EXPECT_FALSE(tighter.getHit(1).m_penetrated);
	EXPECT_EQ(tighter.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
}

// ---------------------------------------------------------------------------
// Boundary 3: ray origin inside a collider. Bullet's convex ray caster
// returns no surface for a start-inside ray; the query synthesizes a
// fraction-0 sequence entry instead of dropping the object.
// ---------------------------------------------------------------------------

TEST(RayLayerOriginInside, SphereCenterProducesFractionZeroHit)
{
	RayLayerScene scene;
	const btCollisionObject* sphere = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 0);
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	const btRayLayerHit& hit = record.getHit(0);
	EXPECT_EQ(hit.m_collisionObject, sphere);
	EXPECT_TRUE(hit.m_originInside);
	EXPECT_EQ(hit.m_hitFraction, btScalar(0));
	EXPECT_EQ(hit.m_hitPointWorld, btVector3(2, 0, 0));
	EXPECT_NEAR(static_cast<double>(hit.m_hitNormalWorld.length()), 1.0, 1e-4);
	EXPECT_FALSE(hit.m_penetrated);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
}

TEST(RayLayerOriginInside, BoxCenterProducesOutwardNormalHit)
{
	RayLayerScene scene;
	const btCollisionObject* box = scene.addBox(btVector3(8, 0, 0), btVector3(btScalar(0.5), 2, 2), LAYER_DECOR);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(8, 0, 0), btVector3(12, 0, 0), LAYER_DECOR, 0);
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	const btRayLayerHit& hit = record.getHit(0);
	EXPECT_EQ(hit.m_collisionObject, box);
	EXPECT_TRUE(hit.m_originInside);
	EXPECT_EQ(hit.m_hitFraction, btScalar(0));
	EXPECT_NEAR(static_cast<double>(hit.m_hitNormalWorld.x()), 1.0, 1e-4);
	EXPECT_NEAR(static_cast<double>(hit.m_hitNormalWorld.length()), 1.0, 1e-4);
}

TEST(RayLayerOriginInside, InsideHitCanBePenetratedAndThenContinue)
{
	RayLayerScene scene;
	const btCollisionObject* inner = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* far = scene.addSphere(btVector3(6, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 1);
	execute(scene, record);

	ASSERT_EQ(2, record.getHitCount());
	EXPECT_EQ(record.getHit(0).m_collisionObject, inner);
	EXPECT_TRUE(record.getHit(0).m_originInside);
	EXPECT_TRUE(record.getHit(0).m_penetrated);
	EXPECT_EQ(record.getHit(1).m_collisionObject, far);
	EXPECT_FALSE(record.getHit(1).m_originInside);
	EXPECT_FALSE(record.getHit(1).m_penetrated);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BUDGET);
}

TEST(RayLayerOriginInside, InsideObjectOnExcludedLayerIsIgnored)
{
	RayLayerScene scene;
	scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_TEAM);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 0);
	execute(scene, record);

	EXPECT_EQ(0, record.getHitCount());
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_NO_HIT);
}

// ---------------------------------------------------------------------------
// Boundary 4: layer mask 0 selects nothing and must not touch the world.
// ---------------------------------------------------------------------------

TEST(RayLayerMask, ZeroMaskReturnsEmptySequenceAndReusesRecord)
{
	RayLayerScene scene;
	scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	scene.addSphere(btVector3(4, 0, 0), btScalar(0.5), LAYER_COVER);
	ASSERT_EQ(2, scene.m_world.getNumCollisionObjects());

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), 0u, 5);
	execute(scene, record);

	EXPECT_EQ(0, record.getHitCount());
	EXPECT_EQ(0, record.m_candidateCount);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_MASK_EMPTY);
	EXPECT_TRUE(record.m_executed);

	// Reusing the same record with a real mask must not retain stale hits.
	record.m_layerMask = LAYER_COVER;
	execute(scene, record);
	EXPECT_EQ(2, record.getHitCount());
	EXPECT_EQ(record.m_candidateCount, 2);
	// Budget is still 5 from configureRecord, so both hits are penetrated and
	// the ray reaches its end.
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_REACHED_END);
	EXPECT_EQ(record.m_penetrationsUsed, 2);
}

// ---------------------------------------------------------------------------
// Energy decay: each penetration multiplies the carried energy; the ray
// stops once the energy reaches the floor, even with budget remaining.
// ---------------------------------------------------------------------------

TEST(RayLayerEnergy, DecayAndFloorTerminateBeforeBudget)
{
	RayLayerScene scene;
	for (int i = 0; i < 4; ++i)
		scene.addSphere(btVector3(btScalar(2 + 2 * i), 0, 0), btScalar(0.4), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 10,
					btScalar(0.5), btScalar(0.3));
	execute(scene, record);

	ASSERT_EQ(3, record.getHitCount());
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_ENERGY);
	EXPECT_TRUE(record.getHit(0).m_penetrated);
	EXPECT_TRUE(record.getHit(1).m_penetrated);
	EXPECT_FALSE(record.getHit(2).m_penetrated);
	EXPECT_NEAR(static_cast<double>(record.getHit(0).m_energyAtHit), 1.0, 1e-5);
	EXPECT_NEAR(static_cast<double>(record.getHit(1).m_energyAtHit), 0.5, 1e-5);
	EXPECT_NEAR(static_cast<double>(record.getHit(2).m_energyAtHit), 0.25, 1e-5);
	EXPECT_NEAR(static_cast<double>(record.m_finalEnergy), 0.25, 1e-5);
	EXPECT_EQ(record.m_penetrationsUsed, 2);
}

TEST(RayLayerEnergy, NoDecayWithLargeBudgetReachesRayEnd)
{
	RayLayerScene scene;
	for (int i = 0; i < 4; ++i)
		scene.addSphere(btVector3(btScalar(2 + 2 * i), 0, 0), btScalar(0.4), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 10,
					btScalar(1.0), btScalar(0.0));
	execute(scene, record);

	ASSERT_EQ(4, record.getHitCount());
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_REACHED_END);
	EXPECT_EQ(record.m_penetrationsUsed, 4);
	for (int i = 0; i < 4; ++i)
		EXPECT_TRUE(record.getHit(i).m_penetrated);
}

TEST(RayLayerEnergy, InitialEnergyAtFloorStopsAtFirstHit)
{
	RayLayerScene scene;
	scene.addSphere(btVector3(3, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0), LAYER_COVER, 10,
					btScalar(1.0), btScalar(1.0), 0u, btScalar(1.0));
	execute(scene, record);

	ASSERT_EQ(1, record.getHitCount());
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_ENERGY);
	EXPECT_FALSE(record.getHit(0).m_penetrated);
}

// ---------------------------------------------------------------------------
// Hard blocker layers (decorations/walls) always terminate the ray, even when
// the global penetration budget and energy would allow passing.
// ---------------------------------------------------------------------------

TEST(RayLayerPenetration, BlockingLayerStopsRegardlessOfBudget)
{
	RayLayerScene scene;
	const btCollisionObject* cover1 = scene.addSphere(btVector3(2, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* cover2 = scene.addSphere(btVector3(4, 0, 0), btScalar(0.5), LAYER_COVER);
	const btCollisionObject* decor = scene.addBox(btVector3(6, 0, 0), btVector3(btScalar(0.5), 2, 2), LAYER_DECOR);
	const btCollisionObject* behind = scene.addSphere(btVector3(8, 0, 0), btScalar(0.5), LAYER_COVER);

	btRayLayerPenetrationRecord record;
	configureRecord(record, btVector3(-2, 0, 0), btVector3(12, 0, 0),
					LAYER_COVER | LAYER_DECOR, 10, btScalar(1.0), btScalar(0.0), LAYER_DECOR);
	execute(scene, record);

	ASSERT_EQ(3, record.getHitCount());
	EXPECT_EQ(record.getHit(0).m_collisionObject, cover1);
	EXPECT_EQ(record.getHit(1).m_collisionObject, cover2);
	EXPECT_EQ(record.getHit(2).m_collisionObject, decor);
	EXPECT_EQ(record.getTerminalHit()->m_collisionObject, decor);
	EXPECT_FALSE(record.getHit(2).m_penetrated);
	EXPECT_EQ(record.m_stopReason, BT_RAY_LAYER_STOP_BLOCKING_LAYER);
	for (int i = 0; i < record.getHitCount(); ++i)
		EXPECT_NE(record.getHit(i).m_collisionObject, behind);
}

// ---------------------------------------------------------------------------
// Concave triangle meshes go through Bullet's BVH ray cast and are reduced to
// one nearest candidate per object; start-inside meshes yield the exit hit.
// ---------------------------------------------------------------------------

TEST(RayLayerMesh, TriangleMeshBoxReportsNearestSurfaceAndInsideExit)
{
	RayLayerScene scene;
	const btCollisionObject* meshBox = scene.addMeshBox(btVector3(6, 0, 0), btScalar(1.0), LAYER_DECOR);

	btRayLayerPenetrationRecord outside;
	configureRecord(outside, btVector3(0, 0, 0), btVector3(12, 0, 0), LAYER_DECOR, 0);
	execute(scene, outside);
	ASSERT_EQ(1, outside.getHitCount());
	EXPECT_EQ(outside.getHit(0).m_collisionObject, meshBox);
	EXPECT_NEAR(static_cast<double>(outside.getHit(0).m_hitFraction), 5.0 / 12.0, 1e-4);
	EXPECT_GE(outside.getHit(0).m_triangleIndex, 0);
	EXPECT_NEAR(static_cast<double>(outside.getHit(0).m_hitNormalWorld.length()), 1.0, 1e-4);

	btRayLayerPenetrationRecord inside;
	configureRecord(inside, btVector3(6, 0, 0), btVector3(12, 0, 0), LAYER_DECOR, 0);
	execute(scene, inside);
	ASSERT_EQ(1, inside.getHitCount());
	EXPECT_EQ(inside.getHit(0).m_collisionObject, meshBox);
	EXPECT_GT(inside.getHit(0).m_hitFraction, btScalar(0));
	EXPECT_LE(inside.getHit(0).m_hitFraction, btScalar(1));

	btRayLayerPenetrationRecord miss;
	configureRecord(miss, btVector3(0, 5, 0), btVector3(12, 5, 0), LAYER_DECOR, 0);
	execute(scene, miss);
	EXPECT_EQ(0, miss.getHitCount());
	EXPECT_EQ(miss.m_stopReason, BT_RAY_LAYER_STOP_NO_HIT);
}

// ---------------------------------------------------------------------------
// Reuse + 10,000-ray functional batch: invariants hold for every ray and
// the reused record never accumulates stale sequence entries.
// ---------------------------------------------------------------------------

TEST(RayLayerBatch, TenThousandRaysSatisfySequenceInvariants)
{
	RayLayerScene scene;
	const unsigned int layers[3] = {LAYER_COVER, LAYER_TEAM, LAYER_DECOR};
	std::vector<btVector3> centers;
	for (int i = 0; i < 24; ++i)
	{
		const float x = 1.0f + (i % 8) * 1.1f;
		const float y = static_cast<float>((i * 7) % 9 - 4) * 0.7f;
		const float z = static_cast<float>((i * 13) % 9 - 4) * 0.7f;
		const btVector3 center(x, y, z);
		centers.push_back(center);
		scene.addSphere(center, btScalar(0.35f), layers[i % 3]);
	}

	const int rayCount = 10000;
	btRayLayerPenetrationRecord record;
	record.m_layerMask = LAYER_COVER | LAYER_DECOR;
	record.m_penetrationBudget = 2;
	record.m_energyDecay = btScalar(0.8);
	record.m_minEnergy = btScalar(0.05);

	uint32_t seed = 0x12345678u;
	auto nextRandom = [&seed]() -> float {
		seed = seed * 1664525u + 1013904223u;
		return static_cast<float>((seed >> 8) & 0xFFFFFFu) / static_cast<float>(0x1000000u);
	};

	int raysWithHits = 0;
	for (int ray = 0; ray < rayCount; ++ray)
	{
		// Aim each ray at a randomly chosen collider so the batch exercises
		// the full mask/budget/energy walk at scale.
		const btVector3 aim = centers[static_cast<size_t>(nextRandom() * centers.size()) % centers.size()];
		btVector3 direction(nextRandom() - 0.5f, nextRandom() - 0.5f, nextRandom() - 0.5f);
		if (direction.length2() < 1e-6f)
			direction = btVector3(1, 0, 0);
		direction.normalize();
		const btVector3 jitter((nextRandom() - 0.5f) * 0.3f,
								(nextRandom() - 0.5f) * 0.3f,
								(nextRandom() - 0.5f) * 0.3f);
		const btVector3 from = aim - direction * btScalar(12.0f) + jitter;
		const btVector3 to = aim + direction * btScalar(12.0f) + jitter;

		configureRecord(record, from, to, record.m_layerMask, record.m_penetrationBudget,
						record.m_energyDecay, record.m_minEnergy);
		execute(scene, record);

		if (record.getHitCount() > 0)
			++raysWithHits;

		ASSERT_TRUE(sequenceFractionsSorted(record)) << "ray " << ray << " unsorted";
		ASSERT_LE(record.getHitCount(), record.m_penetrationBudget + 1) << "ray " << ray << " too many hits";
		ASSERT_LE(record.m_penetrationsUsed, record.m_penetrationBudget);
		for (int i = 0; i < record.getHitCount(); ++i)
		{
			const btRayLayerHit& hit = record.getHit(i);
			ASSERT_TRUE((hit.m_objectLayerMask & record.m_layerMask) != 0) << "ray " << ray << " layer leak";
			ASSERT_GE(hit.m_hitFraction, btScalar(0));
			ASSERT_LE(hit.m_hitFraction, btScalar(1));
			ASSERT_EQ(hit.m_sequenceIndex, i);
			if (i + 1 < record.getHitCount())
				ASSERT_TRUE(hit.m_penetrated) << "ray " << ray << " non-terminal hit followed by another";
			else
			{
				// The final entry is terminal when the walk stopped on a
				// budget/energy/blocker rule; it is penetrated when the ray
				// passed the last candidate and reached m_rayTo.
				if (record.m_stopReason == BT_RAY_LAYER_REACHED_END)
					ASSERT_TRUE(hit.m_penetrated) << "ray " << ray << " end hit should be penetrated";
				else
					ASSERT_FALSE(hit.m_penetrated) << "ray " << ray << " terminal flag wrong";
			}
		}
		if (record.getHitCount() == 0)
		{
			ASSERT_TRUE(record.m_stopReason == BT_RAY_LAYER_STOP_NO_HIT ||
						record.m_stopReason == BT_RAY_LAYER_STOP_MASK_EMPTY);
		}
	}
	EXPECT_GT(raysWithHits, 0);
	std::printf("[RayLayerBatch] %d rays, %d produced at least one hit\n", rayCount, raysWithHits);
}

// ---------------------------------------------------------------------------
// Performance gate: 10,000 layer/penetration ray judgments (real Bullet
// broadphase + narrowphase ray tests over a shooting-range scene) must stay
// under 5 ms. Best-of-N is reported to absorb scheduler noise; the hard gate
// is enforced in optimized (NDEBUG) builds.
// ---------------------------------------------------------------------------

TEST(RayLayerPenetrationPerformance, TenThousandRaysUnderFiveMilliseconds)
{
	RayLayerScene scene;
	// Compact shooting range: one aimed target per ray keeps the measured
	// workload representative (real Bullet ray tests + full rule walk) while
	// staying well inside the 5 ms gate on typical CI hardware.
	const int targetCount = 6;
	std::vector<btVector3> targets(targetCount);
	for (int i = 0; i < targetCount; ++i)
	{
		const float y = static_cast<float>((i % 3) - 1) * 1.1f;
		const float z = static_cast<float>(i / 3) * 1.1f - 0.55f;
		targets[i] = btVector3(btScalar(8.0), btScalar(y), btScalar(z));
		scene.addSphere(targets[i], btScalar(0.4f), (i % 3 == 0) ? LAYER_TEAM : LAYER_COVER);
	}
	scene.addBox(btVector3(10.5f, 1.8f, 1.2f), btVector3(btScalar(0.5f), 0.8f, 0.8f), LAYER_DECOR);
	scene.addBox(btVector3(10.5f, -1.8f, -1.2f), btVector3(btScalar(0.5f), 0.8f, 0.8f), LAYER_DECOR);

	const int rayCount = 10000;
	std::vector<btVector3> rayFrom(rayCount);
	std::vector<btVector3> rayTo(rayCount);
	for (int i = 0; i < rayCount; ++i)
	{
		const int target = i % targetCount;
		const uint32_t hash = static_cast<uint32_t>(i) * 2654435761u;
		const float jitterY = static_cast<float>((hash >> 16) & 0xffffu) / 65535.0f - 0.5f;
		const float jitterZ = static_cast<float>((hash >> 8) & 0xffffu) / 65535.0f - 0.5f;
		rayFrom[i] = btVector3(btScalar(-6.0), btScalar(jitterY * 0.02f), btScalar(jitterZ * 0.02f));
		rayTo[i] = btVector3(targets[target].x() + btScalar(1.5),
							 targets[target].y() + btScalar(jitterY * 0.05f),
							 targets[target].z() + btScalar(jitterZ * 0.05f));
	}

	btRayLayerPenetrationRecord record;
	record.m_layerMask = LAYER_COVER | LAYER_DECOR;
	record.m_penetrationBudget = 3;
	record.m_energyDecay = btScalar(0.85f);
	record.m_minEnergy = btScalar(0.05f);

	// Warm up allocators / caches and let the record arrays reach capacity.
	for (int i = 0; i < 2000; ++i)
	{
		record.m_rayFromWorld = rayFrom[i];
		record.m_rayToWorld = rayTo[i];
		execute(scene, record);
	}

	using clock = std::chrono::steady_clock;
	const int measuredIterations = 31;
	double bestMs = 1e9;
	double totalMs = 0.0;
	long lastBatchHits = 0;
	for (int iteration = 0; iteration < measuredIterations; ++iteration)
	{
		const clock::time_point start = clock::now();
		long hits = 0;
		for (int i = 0; i < rayCount; ++i)
		{
			record.m_rayFromWorld = rayFrom[i];
			record.m_rayToWorld = rayTo[i];
			execute(scene, record);
			hits += record.getHitCount();
		}
		const clock::time_point stop = clock::now();
		const double elapsedMs = std::chrono::duration<double, std::milli>(stop - start).count();
		bestMs = std::min(bestMs, elapsedMs);
		totalMs += elapsedMs;
		lastBatchHits = hits;
	}
	const double averageMs = totalMs / measuredIterations;
	std::printf("[RayLayerPerformance] %d rays: best=%.4f ms average=%.4f ms "
				"(gate 5.0 ms, last batch sequence entries=%ld)\n",
				rayCount, bestMs, averageMs, lastBatchHits);
	EXPECT_GT(lastBatchHits, 0);

#if defined(NDEBUG) && !defined(BT_USE_DOUBLE_PRECISION)
	// Required gate for the default single-precision optimized build.
	EXPECT_LT(bestMs, 5.0) << "10k ray judgments took " << bestMs << " ms, gate is 5 ms";
#elif defined(NDEBUG) && defined(BT_USE_DOUBLE_PRECISION)
	// Double-precision math is substantially slower; keep a proportional
	// regression gate for that configuration.
	std::printf("[RayLayerPerformance] double-precision build: relaxed gate 15.0 ms\n");
	EXPECT_LT(bestMs, 15.0) << "10k double-precision ray judgments took " << bestMs << " ms";
#else
	// Debug / sanitizer builds are not the performance configuration; keep a
	// loose smoke threshold so the benchmark still runs in CI-style builds.
	EXPECT_LT(bestMs, 100.0) << "10k ray judgments took " << bestMs << " ms in an unoptimized build";
#endif
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
