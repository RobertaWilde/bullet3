#include "BulletCollision/CollisionDispatch/btRayLayerPenetration.h"

#include <algorithm>

#include "LinearMath/btTransform.h"
#include "BulletCollision/BroadphaseCollision/btBroadphaseInterface.h"
#include "BulletCollision/BroadphaseCollision/btBroadphaseProxy.h"
#include "BulletCollision/CollisionDispatch/btCollisionObject.h"
#include "BulletCollision/CollisionDispatch/btCollisionWorld.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btCapsuleShape.h"
#include "BulletCollision/CollisionShapes/btCollisionShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/CollisionShapes/btCylinderShape.h"
#include "BulletCollision/CollisionShapes/btMultiSphereShape.h"
#include "BulletCollision/CollisionShapes/btSphereShape.h"

namespace
{

/// Tolerance for containment tests, scaled with the collider size so the
/// check stays meaningful in both float and double precision builds.
btScalar containmentTolerance(btScalar referenceSize)
{
	return btScalar(1e-5) * (btScalar(1.0) + btFabs(referenceSize));
}

btVector3 safeNormalized(const btVector3& v, const btVector3& fallback)
{
	btScalar len2 = v.length2();
	if (len2 > SIMD_EPSILON * SIMD_EPSILON)
		return v / btSqrt(len2);
	return fallback;
}

/// Precise origin-inside test for the primitive shapes used by ray shooting
/// scenes. Returns true and an outward world-space normal when the point is
/// inside the (closed) shape. Compound shapes are recursed. Shapes without a
/// cheap exact test (triangle meshes, convex hulls) return false: Bullet's
/// own ray cast still reports their crossing hits in the normal case.
bool pointInsideShape(const btCollisionShape* shape,
					  const btTransform& shapeWorld,
					  const btVector3& worldPoint,
					  const btVector3& rayDirectionWorld,
					  btVector3& outNormalWorld)
{
	const int shapeType = shape->getShapeType();

	if (shapeType == COMPOUND_SHAPE_PROXYTYPE)
	{
		const btCompoundShape* compound = static_cast<const btCompoundShape*>(shape);
		for (int i = 0; i < compound->getNumChildShapes(); ++i)
		{
			const btCollisionShape* childShape = compound->getChildShape(i);
			const btTransform childWorld = shapeWorld * compound->getChildTransform(i);
			if (pointInsideShape(childShape, childWorld, worldPoint, rayDirectionWorld, outNormalWorld))
				return true;
		}
		return false;
	}

	const btVector3 localPoint = shapeWorld.inverse() * worldPoint;
	const btVector3 fallbackNormal = safeNormalized(rayDirectionWorld, btVector3(0.0f, 0.0f, 1.0f));

	if (shapeType == SPHERE_SHAPE_PROXYTYPE)
	{
		const btSphereShape* sphere = static_cast<const btSphereShape*>(shape);
		const btScalar radius = sphere->getRadius();
		const btVector3 delta = worldPoint - shapeWorld.getOrigin();
		const btScalar distance = delta.length();
		if (distance <= radius + containmentTolerance(radius))
		{
			outNormalWorld = safeNormalized(delta, fallbackNormal);
			return true;
		}
		return false;
	}

	if (shapeType == BOX_SHAPE_PROXYTYPE)
	{
		const btBoxShape* box = static_cast<const btBoxShape*>(shape);
		const btVector3 halfExtents = box->getHalfExtentsWithoutMargin();
		const btScalar tolerance = containmentTolerance(halfExtents.length());
		bool inside = true;
		for (int axis = 0; axis < 3; ++axis)
		{
			if (btFabs(localPoint[axis]) > halfExtents[axis] + tolerance)
			{
				inside = false;
				break;
			}
		}
		if (!inside)
			return false;

		int nearestAxis = 0;
		btScalar nearestFaceDistance = halfExtents[0] - btFabs(localPoint[0]);
		for (int axis = 1; axis < 3; ++axis)
		{
			const btScalar faceDistance = halfExtents[axis] - btFabs(localPoint[axis]);
			if (faceDistance < nearestFaceDistance)
			{
				nearestFaceDistance = faceDistance;
				nearestAxis = axis;
			}
		}
		btVector3 localNormal(btScalar(0.0), btScalar(0.0), btScalar(0.0));
		localNormal[nearestAxis] = (localPoint[nearestAxis] >= btScalar(0.0)) ? btScalar(1.0) : btScalar(-1.0);
		outNormalWorld = safeNormalized(shapeWorld.getBasis() * localNormal, fallbackNormal);
		return true;
	}

	if (shapeType == CAPSULE_SHAPE_PROXYTYPE)
	{
		const btCapsuleShape* capsule = static_cast<const btCapsuleShape*>(shape);
		const int upAxis = capsule->getUpAxis();
		const btScalar radius = capsule->getRadius();
		const btScalar halfSegment = capsule->getHalfHeight();
		const btScalar axial = localPoint[upAxis];
		const btScalar clampedAxial = btMax(-halfSegment, btMin(halfSegment, axial));
		btVector3 segmentClosest(btScalar(0.0), btScalar(0.0), btScalar(0.0));
		segmentClosest[upAxis] = clampedAxial;
		const btVector3 residual = localPoint - segmentClosest;
		const btScalar residualLength = residual.length();
		if (residualLength <= radius + containmentTolerance(radius + halfSegment))
		{
			if (residualLength > SIMD_EPSILON * SIMD_EPSILON)
			{
				outNormalWorld = safeNormalized(shapeWorld.getBasis() * (residual / residualLength), fallbackNormal);
			}
			else
			{
				btVector3 axisNormal(btScalar(0.0), btScalar(0.0), btScalar(0.0));
				axisNormal[upAxis] = (axial >= btScalar(0.0)) ? btScalar(1.0) : btScalar(-1.0);
				outNormalWorld = safeNormalized(shapeWorld.getBasis() * axisNormal, fallbackNormal);
			}
			return true;
		}
		return false;
	}

	if (shapeType == CYLINDER_SHAPE_PROXYTYPE)
	{
		const btCylinderShape* cylinder = static_cast<const btCylinderShape*>(shape);
		const int upAxis = cylinder->getUpAxis();
		const btVector3 halfExtents = cylinder->getHalfExtentsWithoutMargin();
		const btScalar halfHeight = halfExtents[upAxis];
		const btScalar radialRadius = halfExtents[(upAxis + 1) % 3];
		const btScalar axial = localPoint[upAxis];
		btVector3 radial(btScalar(0.0), btScalar(0.0), btScalar(0.0));
		for (int axis = 0; axis < 3; ++axis)
		{
			if (axis != upAxis)
				radial[axis] = localPoint[axis];
		}
		const btScalar radialLength = radial.length();
		const btScalar tolerance = containmentTolerance(halfHeight + radialRadius);
		if (btFabs(axial) <= halfHeight + tolerance && radialLength <= radialRadius + tolerance)
		{
			if (radialLength > SIMD_EPSILON * SIMD_EPSILON)
			{
				outNormalWorld = safeNormalized(shapeWorld.getBasis() * (radial / radialLength), fallbackNormal);
			}
			else
			{
				btVector3 axisNormal(btScalar(0.0), btScalar(0.0), btScalar(0.0));
				axisNormal[upAxis] = (axial >= btScalar(0.0)) ? btScalar(1.0) : btScalar(-1.0);
				outNormalWorld = safeNormalized(shapeWorld.getBasis() * axisNormal, fallbackNormal);
			}
			return true;
		}
		return false;
	}

	if (shapeType == MULTI_SPHERE_SHAPE_PROXYTYPE)
	{
		const btMultiSphereShape* multiSphere = static_cast<const btMultiSphereShape*>(shape);
		for (int i = 0; i < multiSphere->getSphereCount(); ++i)
		{
			const btVector3 deltaLocal = localPoint - multiSphere->getSpherePosition(i);
			const btScalar radius = multiSphere->getSphereRadius(i);
			const btScalar distance = deltaLocal.length();
			if (distance <= radius + containmentTolerance(radius))
			{
				const btVector3 normalLocal = safeNormalized(deltaLocal, btVector3(0.0f, 0.0f, 1.0f));
				outNormalWorld = safeNormalized(shapeWorld.getBasis() * normalLocal, fallbackNormal);
				return true;
			}
		}
		return false;
	}

	return false;
}

/// Per-object ray result callback that keeps only the nearest hit of one
/// collision object (triangle meshes report every triangle; compounds report
/// every child). One candidate per object is what the layer/penetration walk
/// counts as a single crossed layer surface.
class btRayLayerObjectClosestCallback : public btCollisionWorld::RayResultCallback
{
public:
	btRayLayerHit m_bestHit;
	bool m_hasHit;

	btRayLayerObjectClosestCallback()
		: m_hasHit(false)
	{
		m_closestHitFraction = btScalar(1.0);
	}

	virtual btScalar addSingleResult(btCollisionWorld::LocalRayResult& rayResult, bool normalInWorldSpace)
	{
		if (!m_hasHit || rayResult.m_hitFraction < m_closestHitFraction)
		{
			m_closestHitFraction = rayResult.m_hitFraction;
			m_hasHit = true;

			m_bestHit.m_collisionObject = rayResult.m_collisionObject;
			m_bestHit.m_hitFraction = rayResult.m_hitFraction;
			m_bestHit.m_shapePart = rayResult.m_localShapeInfo ? rayResult.m_localShapeInfo->m_shapePart : -1;
			m_bestHit.m_triangleIndex = rayResult.m_localShapeInfo ? rayResult.m_localShapeInfo->m_triangleIndex : -1;

			if (normalInWorldSpace)
			{
				m_bestHit.m_hitNormalWorld = rayResult.m_hitNormalLocal;
			}
			else
			{
				m_bestHit.m_hitNormalWorld = rayResult.m_collisionObject->getWorldTransform().getBasis() * rayResult.m_hitNormalLocal;
			}
			m_bestHit.m_hitNormalWorld.normalize();
		}
		return rayResult.m_hitFraction;
	}
};

/// Broadphase ray callback: applies the record layer mask per proxy and runs
/// the exact per-object ray test, adding at most one candidate per object.
class btRayLayerBroadphaseCallback : public btBroadphaseRayCallback
{
public:
	btCollisionWorld& m_world;
	btRayLayerPenetrationRecord& m_record;
	const btVector3 m_rayFrom;
	const btVector3 m_rayTo;
	const btVector3 m_rayDirection;
	int m_arrivalCounter;

	btRayLayerBroadphaseCallback(btCollisionWorld& world, btRayLayerPenetrationRecord& record)
		: m_world(world),
		  m_record(record),
		  m_rayFrom(record.m_rayFromWorld),
		  m_rayTo(record.m_rayToWorld),
		  m_rayDirection(record.m_rayToWorld - record.m_rayFromWorld),
		  m_arrivalCounter(0)
	{
		btVector3 normalizedDirection = m_rayDirection;
		if (normalizedDirection.length2() > SIMD_EPSILON * SIMD_EPSILON)
			normalizedDirection.normalize();

		/// What about division by zero? Set the inverse component to
		/// BT_LARGE_FLOAT so the slab test treats the axis as infinite.
		m_rayDirectionInverse[0] = normalizedDirection[0] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / normalizedDirection[0];
		m_rayDirectionInverse[1] = normalizedDirection[1] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / normalizedDirection[1];
		m_rayDirectionInverse[2] = normalizedDirection[2] == btScalar(0.0) ? btScalar(BT_LARGE_FLOAT) : btScalar(1.0) / normalizedDirection[2];
		m_signs[0] = m_rayDirectionInverse[0] < btScalar(0.0);
		m_signs[1] = m_rayDirectionInverse[1] < btScalar(0.0);
		m_signs[2] = m_rayDirectionInverse[2] < btScalar(0.0);
		m_lambda_max = normalizedDirection.dot(m_rayTo - m_rayFrom);
	}

	virtual bool process(const btBroadphaseProxy* proxy)
	{
		const unsigned int layerGroup = static_cast<unsigned int>(proxy->m_collisionFilterGroup);
		if (!btRayLayerPenetrationQuery::layerMatches(layerGroup, m_record.m_layerMask))
			return true;

		btCollisionObject* collisionObject = static_cast<btCollisionObject*>(proxy->m_clientObject);
		if (collisionObject == 0 || collisionObject->getCollisionShape() == 0)
			return true;

		btTransform rayFromTransform;
		rayFromTransform.setIdentity();
		rayFromTransform.setOrigin(m_rayFrom);
		btTransform rayToTransform;
		rayToTransform.setIdentity();
		rayToTransform.setOrigin(m_rayTo);

		btRayLayerObjectClosestCallback objectCallback;
		btCollisionWorld::rayTestSingle(rayFromTransform,
										 rayToTransform,
										 collisionObject,
										 collisionObject->getCollisionShape(),
										 collisionObject->getWorldTransform(),
										 objectCallback);

		btRayLayerHit candidate;
		candidate.m_arrivalOrder = m_arrivalCounter++;
		candidate.m_objectLayerMask = layerGroup;
		candidate.m_layerIndex = btRayLayerPenetrationQuery::lowestLayerBit(layerGroup);
		candidate.m_collisionObject = collisionObject;

		if (objectCallback.m_hasHit)
		{
			const btRayLayerHit& best = objectCallback.m_bestHit;
			candidate.m_shapePart = best.m_shapePart;
			candidate.m_triangleIndex = best.m_triangleIndex;
			candidate.m_hitFraction = best.m_hitFraction;
			candidate.m_hitNormalWorld = best.m_hitNormalWorld;
			candidate.m_hitPointWorld.setInterpolate3(m_rayFrom, m_rayTo, best.m_hitFraction);
			candidate.m_originInside = false;
		}
		else
		{
			/// Bullet's convex ray casters do not report a surface when the
			/// ray starts inside the shape. Recover that case explicitly so
			/// the boundary is deterministic and appears as a fraction-0
			/// sequence entry.
			btVector3 insideNormal(btScalar(0.0), btScalar(0.0), btScalar(1.0));
			if (pointInsideShape(collisionObject->getCollisionShape(),
								 collisionObject->getWorldTransform(),
								 m_rayFrom,
								 m_rayDirection,
								 insideNormal))
			{
				candidate.m_hitFraction = btScalar(0.0);
				candidate.m_hitPointWorld = m_rayFrom;
				candidate.m_hitNormalWorld = insideNormal;
				candidate.m_originInside = true;
			}
			else
			{
				return true;
			}
		}

		m_record.m_candidateStorage.push_back(candidate);
		return true;
	}
};

/// Orders candidates by fraction (arrival order breaks exact ties).
struct btRayLayerCandidateOrder
{
	bool operator()(const btRayLayerHit& a, const btRayLayerHit& b) const
	{
		if (a.m_hitFraction != b.m_hitFraction)
			return a.m_hitFraction < b.m_hitFraction;
		return a.m_arrivalOrder < b.m_arrivalOrder;
	}
};

}  // namespace

void btRayLayerPenetrationQuery::execute(btCollisionWorld& world, btRayLayerPenetrationRecord& record)
{
	record.m_hitSequence.resize(0);
	record.m_candidateStorage.resize(0);
	record.m_stopReason = BT_RAY_LAYER_NOT_EXECUTED;
	record.m_penetrationsUsed = 0;
	record.m_candidateCount = 0;
	record.m_finalEnergy = record.m_initialEnergy;
	record.m_executed = true;

	/// Boundary: a zero layer mask selects nothing. Skip the broadphase walk
	/// entirely so this case is both deterministic and allocation-free.
	if (record.m_layerMask == 0u)
	{
		record.m_stopReason = BT_RAY_LAYER_STOP_MASK_EMPTY;
		return;
	}

	btRayLayerBroadphaseCallback broadphaseCallback(world, record);
	world.getBroadphase()->rayTest(record.m_rayFromWorld, record.m_rayToWorld, broadphaseCallback);

	btAlignedObjectArray<btRayLayerHit>& candidates = record.m_candidateStorage;
	record.m_candidateCount = candidates.size();
	if (candidates.size() > 1)
	{
		std::sort(&candidates[0], &candidates[0] + candidates.size(), btRayLayerCandidateOrder());
	}

	if (candidates.size() == 0)
	{
		record.m_stopReason = BT_RAY_LAYER_STOP_NO_HIT;
		return;
	}

	const int budget = record.m_penetrationBudget < 0 ? 0 : record.m_penetrationBudget;
	btScalar energy = record.m_initialEnergy;
	int penetrationsUsed = 0;
	int sequenceIndex = 0;
	record.m_stopReason = BT_RAY_LAYER_REACHED_END;

	for (int i = 0; i < candidates.size(); ++i)
	{
		btRayLayerHit hit = candidates[i];
		hit.m_sequenceIndex = sequenceIndex;
		hit.m_penetrationOrdinal = penetrationsUsed;
		hit.m_energyAtHit = energy;
		hit.m_penetrated = false;
		hit.m_energyAfterHit = energy;

		const bool budgetAllowsPenetration = penetrationsUsed < budget;
		const bool energyAllowsPenetration = energy > record.m_minEnergy;
		const bool layerIsHardBlocker =
			(record.m_blockingLayerMask != 0u) &&
			((hit.m_objectLayerMask & record.m_blockingLayerMask) != 0u);

		if (budgetAllowsPenetration && energyAllowsPenetration && !layerIsHardBlocker)
		{
			/// The ray passes through this surface: spend one penetration
			/// token and attenuate the projectile energy.
			hit.m_penetrated = true;
			energy *= record.m_energyDecay;
			hit.m_energyAfterHit = energy;
			++penetrationsUsed;
			record.m_penetrationsUsed = penetrationsUsed;
			record.m_finalEnergy = energy;
			record.m_hitSequence.push_back(hit);
			++sequenceIndex;
		}
		else
		{
			/// This hit terminates the ray.
			hit.m_penetrated = false;
			hit.m_energyAfterHit = energy;
			record.m_finalEnergy = energy;
			record.m_hitSequence.push_back(hit);
			++sequenceIndex;

			if (layerIsHardBlocker)
				record.m_stopReason = BT_RAY_LAYER_STOP_BLOCKING_LAYER;
			else if (!budgetAllowsPenetration)
				record.m_stopReason = BT_RAY_LAYER_STOP_BUDGET;
			else
				record.m_stopReason = BT_RAY_LAYER_STOP_ENERGY;
			break;
		}
	}
}
