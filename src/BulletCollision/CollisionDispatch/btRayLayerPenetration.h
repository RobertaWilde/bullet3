/*
Bullet ray queries with layer masking and penetration rules.

This module provides the required

    "ray - layer mask - penetration budget - hit sequence" record
    (btRayLayerPenetrationRecord) together with btRayLayerPenetrationQuery,
    which runs the record against a btCollisionWorld using Bullet's normal
    broadphase + narrowphase ray test pipeline.

Semantics:
  * Layer filtering is a pure bit-mask test against
    btBroadphaseProxy::m_collisionFilterGroup (the object's layer bits):
    an object is eligible iff (objectLayerGroup & record.m_layerMask) != 0.
    A mask of 0 therefore selects nothing and the query returns immediately.
  * Every eligible object contributes at most one candidate: its nearest
    ray hit (or a synthesized fraction-0 event when the ray origin is inside
    the object, which Bullet's convex ray caster does not report).
  * Candidates are ordered by fraction along the original ray and walked in
    order. A hit is penetrated (ray continues) only while the penetration
    budget is not exhausted, the carried energy is above m_minEnergy and the
    object's layers are not in m_blockingLayerMask. Each penetration consumes
    one budget token and multiplies the energy by m_energyDecay.
  * The walk stops at the first terminal hit; m_hitSequence is the ordered,
    actually-occurred hit sequence up to and including that hit (or all
    candidates when the ray reaches m_rayTo).
*/

#ifndef BT_RAY_LAYER_PENETRATION_H
#define BT_RAY_LAYER_PENETRATION_H

#include "LinearMath/btVector3.h"
#include "LinearMath/btAlignedObjectArray.h"

class btCollisionWorld;
class btCollisionObject;

/// Why a btRayLayerPenetrationRecord walk finished.
enum btRayLayerStopReason
{
	/// execute() has not run on this record yet.
	BT_RAY_LAYER_NOT_EXECUTED = 0,

	/// The ray travelled all the way to m_rayTo. Every recorded hit was
	/// penetrated (or the mask was nonzero but no eligible object was hit).
	BT_RAY_LAYER_REACHED_END = 1,

	/// m_penetrationBudget was exhausted; the last sequence hit is terminal.
	/// With budget 0 the very first eligible hit is terminal.
	BT_RAY_LAYER_STOP_BUDGET = 2,

	/// The carried energy at the last hit was <= m_minEnergy after decay;
	/// the last sequence hit is terminal.
	BT_RAY_LAYER_STOP_ENERGY = 3,

	/// The last hit belongs to m_blockingLayerMask (hard blocker such as a
	/// wall or decoration) and stops the ray regardless of budget/energy.
	BT_RAY_LAYER_STOP_BLOCKING_LAYER = 4,

	/// m_layerMask == 0: no layer is selected, so no ray test is performed.
	BT_RAY_LAYER_STOP_MASK_EMPTY = 5,

	/// The layer mask was nonzero but no eligible object was intersected
	/// (and no eligible object contained the ray origin).
	BT_RAY_LAYER_STOP_NO_HIT = 6
};

/// One entry of the ordered hit sequence.
struct btRayLayerHit
{
	const btCollisionObject* m_collisionObject;

	/// Local shape information copied from btCollisionWorld::LocalRayResult
	/// (-1 for convex objects / compound children without triangle info).
	int m_shapePart;
	int m_triangleIndex;

	/// Hit position and unit normal in world space.
	btVector3 m_hitPointWorld;
	btVector3 m_hitNormalWorld;

	/// Parametric position along the ORIGINAL query ray, in [0, 1].
	btScalar m_hitFraction;

	/// The object's broadphase filter group bits (its layer membership).
	unsigned int m_objectLayerMask;

	/// Lowest set layer bit of m_objectLayerMask, or -1 when it is 0.
	int m_layerIndex;

	/// Position of this hit inside the final m_hitSequence (0 based).
	int m_sequenceIndex;

	/// Number of penetrations consumed before this impact (0 for the first).
	int m_penetrationOrdinal;

	/// Broadphase arrival order of the raw candidate (tie-break for equal
	/// fractions before the rule walk).
	int m_arrivalOrder;

	/// Projectile energy carried into this impact.
	btScalar m_energyAtHit;

	/// Energy remaining after the interaction. Equal to m_energyAtHit for a
	/// terminal hit; otherwise the decayed energy carried past the object.
	btScalar m_energyAfterHit;

	/// True when the ray was allowed to continue through this hit.
	bool m_penetrated;

	/// True when this entry was synthesized because the ray origin lay
	/// inside the object and Bullet's ray caster reported no surface hit.
	bool m_originInside;

	btRayLayerHit()
		: m_collisionObject(0),
		  m_shapePart(-1),
		  m_triangleIndex(-1),
		  m_hitFraction(btScalar(0.0)),
		  m_objectLayerMask(0u),
		  m_layerIndex(-1),
		  m_sequenceIndex(-1),
		  m_penetrationOrdinal(0),
		  m_arrivalOrder(-1),
		  m_energyAtHit(btScalar(1.0)),
		  m_energyAfterHit(btScalar(1.0)),
		  m_penetrated(false),
		  m_originInside(false)
	{
		m_hitPointWorld.setValue(btScalar(0.0), btScalar(0.0), btScalar(0.0));
		m_hitNormalWorld.setValue(btScalar(0.0), btScalar(0.0), btScalar(1.0));
	}
};

/// The required "ray - layer mask - penetration budget - hit sequence"
/// record.
///
/// Configure the input fields (ray, mask, budget and energy rule), call
/// btRayLayerPenetrationQuery::execute(), then read m_hitSequence and the
/// accounting fields. A record can be reused for many rays: execute() resets
/// the outputs while retaining the internal array capacity, which keeps a
/// 10,000-ray batch allocation-free after warm-up.
struct btRayLayerPenetrationRecord
{
	// --- 射线 (ray), world space ---------------------------------------
	btVector3 m_rayFromWorld;
	btVector3 m_rayToWorld;

	// --- 层掩码 (layer mask) -------------------------------------------
	/// Bit N selects objects whose btBroadphaseProxy::m_collisionFilterGroup
	/// has bit N set. 0 disables all hits (boundary case).
	unsigned int m_layerMask;

	// --- 穿透预算 (penetration budget) ---------------------------------
	/// Maximum number of eligible surfaces/objects the ray may pass through.
	/// 0 (the default) makes the first eligible hit terminal. Negative
	/// values are treated as 0.
	int m_penetrationBudget;

	// --- 能量衰减 (energy decay) ---------------------------------------
	/// Energy before the first impact (default 1).
	btScalar m_initialEnergy;
	/// Multiplier applied to the energy after every penetration (default 1
	/// = no decay; typical values are in (0, 1]).
	btScalar m_energyDecay;
	/// A hit is terminal when the carried energy is <= this floor
	/// (default 0, i.e. decay alone never reaches the floor for positive
	/// decay).
	btScalar m_minEnergy;

	/// Optional hard-blocker layer mask: any eligible object on one of these
	/// layers (e.g. decoration / wall) terminates the ray immediately, even
	/// when penetration budget and energy would allow passing. 0 disables.
	unsigned int m_blockingLayerMask;

	// --- 命中序列 (hit sequence) output ---------------------------------
	/// Ordered hits that actually occurred, sorted by increasing fraction.
	btAlignedObjectArray<btRayLayerHit> m_hitSequence;

	/// Raw per-object nearest candidates before the budget/energy walk.
	/// Scratch storage reused across execute() calls; not part of the result.
	btAlignedObjectArray<btRayLayerHit> m_candidateStorage;

	// --- accounting / status output -------------------------------------
	int m_stopReason;              ///< btRayLayerStopReason
	int m_penetrationsUsed;        ///< penetrations consumed by the walk
	int m_candidateCount;          ///< eligible candidates collected (pre-rule)
	btScalar m_finalEnergy;        ///< energy when the walk ended
	bool m_executed;               ///< true after execute()

	btRayLayerPenetrationRecord()
		: m_layerMask(0xFFFFFFFFu),
		  m_penetrationBudget(0),
		  m_initialEnergy(btScalar(1.0)),
		  m_energyDecay(btScalar(1.0)),
		  m_minEnergy(btScalar(0.0)),
		  m_blockingLayerMask(0u),
		  m_stopReason(BT_RAY_LAYER_NOT_EXECUTED),
		  m_penetrationsUsed(0),
		  m_candidateCount(0),
		  m_finalEnergy(btScalar(1.0)),
		  m_executed(false)
	{
		m_rayFromWorld.setValue(btScalar(0.0), btScalar(0.0), btScalar(0.0));
		m_rayToWorld.setValue(btScalar(0.0), btScalar(0.0), btScalar(0.0));
	}

	/// Removes sequence/accounting results but keeps the input parameters
	/// and the reserved array capacity.
	void clearResults()
	{
		m_hitSequence.resize(0);
		m_candidateStorage.resize(0);
		m_stopReason = BT_RAY_LAYER_NOT_EXECUTED;
		m_penetrationsUsed = 0;
		m_candidateCount = 0;
		m_finalEnergy = m_initialEnergy;
		m_executed = false;
	}

	int getHitCount() const
	{
		return m_hitSequence.size();
	}

	const btRayLayerHit& getHit(int index) const
	{
		return m_hitSequence[index];
	}

	/// The terminal (last) hit of the sequence, or 0 when empty.
	const btRayLayerHit* getTerminalHit() const
	{
		return m_hitSequence.size() > 0 ? &m_hitSequence[m_hitSequence.size() - 1] : 0;
	}

	bool reachedEnd() const
	{
		return m_stopReason == BT_RAY_LAYER_REACHED_END;
	}
};

/// Executes btRayLayerPenetrationRecord queries against a btCollisionWorld.
///
/// The query uses the world's broadphase for AABB acceleration and
/// btCollisionWorld::rayTestSingle for the exact per-shape ray test, so all
/// Bullet shape types keep working. The layer mask is applied at broadphase
/// proxy granularity before any narrowphase work.
class btRayLayerPenetrationQuery
{
public:
	/// Runs one record. The record's previous results are reset (capacity
	/// retained). Safe to call repeatedly with the same record for a batch.
	/// The world is non-const because the broadphase ray traversal uses its
	/// per-thread traversal stack cache (the same constraint as rayTest).
	static void execute(btCollisionWorld& world, btRayLayerPenetrationRecord& record);

	/// Pure layer predicate: object layer group passes the query mask.
	static bool layerMatches(unsigned int objectLayerGroup, unsigned int layerMask)
	{
		return (objectLayerGroup & layerMask) != 0;
	}

	/// Index of the lowest set bit of a layer mask, or -1 for mask 0.
	static int lowestLayerBit(unsigned int mask)
	{
		if (mask == 0u)
			return -1;
		int bit = 0;
		while ((mask & (1u << bit)) == 0u)
			++bit;
		return bit;
	}
};

#endif  //BT_RAY_LAYER_PENETRATION_H
