/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  https://bulletphysics.org

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

#ifndef BT_COLLISION_FILTER_SELF_CHECK_H
#define BT_COLLISION_FILTER_SELF_CHECK_H

#include <stdio.h>

#include "LinearMath/btAlignedObjectArray.h"
#include "BulletCollision/BroadphaseCollision/btBroadphaseProxy.h"

///The directional result of Bullet's collision-filter test.
///A_TO_B means that layer A's mask accepts layer B. Bullet only creates a
///broadphase pair when BT_FILTER_RELATION_BOTH is reached.
enum btCollisionFilterRelation
{
	BT_FILTER_RELATION_NONE = 0,
	BT_FILTER_RELATION_A_TO_B = 1,
	BT_FILTER_RELATION_B_TO_A = 2,
	BT_FILTER_RELATION_BOTH = 3,

	///Only valid for an expected relation. It means that no expectation was
	///registered for the pair, so only the actual relation is checked.
	BT_FILTER_RELATION_UNDECLARED = 4
};

///Problems found while comparing the declared filter table with its actual
///Bullet broadphase relation.
enum btCollisionFilterIssue
{
	BT_FILTER_ISSUE_NONE = 0,

	///The expected relation was possible, but neither side could reach the other.
	BT_FILTER_ISSUE_UNREACHABLE_COMBINATION = 1 << 0,

	///Exactly one side allows the other. Bullet still rejects the pair because
	///both sides must allow each other.
	BT_FILTER_ISSUE_ONE_WAY_REACHABILITY = 1 << 1,

	///The pair was expected to collide, but Bullet's actual filter decision
	///allows the objects to pass through each other.
	BT_FILTER_ISSUE_MUTUAL_PASS_THROUGH = 1 << 2,

	///Both directions allow the pair although collision was expected to be disabled.
	BT_FILTER_ISSUE_UNEXPECTED_COLLISION = 1 << 3,

	///The actual directional relation differs from the declared expectation.
	BT_FILTER_ISSUE_EXPECTATION_MISMATCH = 1 << 4
};

///A row of the collision-filter input table.
struct btCollisionFilterLayer
{
	///Collision group bits stored in btBroadphaseProxy::m_collisionFilterGroup.
	int m_layer;

	///Collision mask bits stored in btBroadphaseProxy::m_collisionFilterMask.
	int m_mask;

	btCollisionFilterLayer()
		: m_layer(0), m_mask(0)
	{
	}

	btCollisionFilterLayer(int layer, int mask)
		: m_layer(layer), m_mask(mask)
	{
	}
};

///The required layer/mask/expected/actual table row.
///
///Rows are emitted for every unordered layer pair. m_actualObservation is
///computed with exactly the same two-sided test used by Bullet's pair caches.
struct btCollisionFilterTableEntry
{
	int m_layerA;
	int m_maskA;
	int m_layerB;
	int m_maskB;
	btCollisionFilterRelation m_expectedRelation;
	btCollisionFilterRelation m_actualObservation;
	unsigned int m_issues;

	bool hasIssue(btCollisionFilterIssue issue) const
	{
		return (m_issues & issue) != 0;
	}
};

///Validates collision layer/mask configurations before or after they are
///installed in a broadphase.
///
///Initialization with a layer table runs validate() automatically. If layers
///are added one at a time, call validate() after the table is complete. Calling
///validate() again is cheap and always re-samples the current layer values, so
///it also covers layers changed at runtime.
class btCollisionFilterSelfCheck
{
public:
	btCollisionFilterSelfCheck();

	explicit btCollisionFilterSelfCheck(
		const btAlignedObjectArray<btCollisionFilterLayer>& layers,
		btCollisionFilterRelation expectedRelationForAllPairs = BT_FILTER_RELATION_UNDECLARED);

	btCollisionFilterSelfCheck(
		const btCollisionFilterLayer* layers,
		int numLayers,
		btCollisionFilterRelation expectedRelationForAllPairs = BT_FILTER_RELATION_UNDECLARED);

	///Replaces the layer table and validates it immediately.
	void initialize(
		const btAlignedObjectArray<btCollisionFilterLayer>& layers,
		btCollisionFilterRelation expectedRelationForAllPairs = BT_FILTER_RELATION_UNDECLARED);

	void initialize(
		const btCollisionFilterLayer* layers,
		int numLayers,
		btCollisionFilterRelation expectedRelationForAllPairs = BT_FILTER_RELATION_UNDECLARED);

	///Adds a layer without running the O(n^2) validation after every insert.
	///Returns this layer's index and marks the table stale.
	int addLayer(int layer, int mask);

	int getNumLayers() const
	{
		return m_layers.size();
	}

	const btCollisionFilterLayer& getLayer(int index) const
	{
		return m_layers[index];
	}

	///Runtime update of the mask. validate() must be called afterwards.
	void setLayerMask(int index, int mask);

	///Runtime update of either the layer bits or the mask. validate() must be
	///called afterwards.
	void setLayer(int index, int layer, int mask);

	///Declares the expected relation for an unordered pair. Indices are those
	///returned by addLayer().
	void setExpectedRelation(int indexA, int indexB, btCollisionFilterRelation expectedRelation);

	///Sets the expectation for every pair. Explicit pair expectations set with
	///setExpectedRelation() take precedence.
	void setExpectedRelationForAllPairs(btCollisionFilterRelation expectedRelation);

	///Runs the full O(n^2) self-check and rebuilds the table. Returns false if
	///any row has a conflict. The current layer values are always re-read.
	bool validate();

	bool isValid() const
	{
		return m_validated && m_numConflictingPairs == 0;
	}

	bool isDirty() const
	{
		return !m_validated;
	}

	int getNumConflictingPairs() const
	{
		return m_numConflictingPairs;
	}

	const btAlignedObjectArray<btCollisionFilterTableEntry>& getTable() const
	{
		return m_table;
	}

	///Returns the actual broadphase relation for the two registered layers.
	btCollisionFilterRelation observeLayerPair(int indexA, int indexB) const;

	///Applies Bullet's exact two-sided collision-filter test.
	static btCollisionFilterRelation evaluateReachability(
		int layerA,
		int maskA,
		int layerB,
		int maskB);

	static btCollisionFilterRelation observeBroadphasePair(
		const btBroadphaseProxy& proxyA,
		const btBroadphaseProxy& proxyB);

	static bool needsBroadphaseCollision(
		int layerA,
		int maskA,
		int layerB,
		int maskB)
	{
		return evaluateReachability(layerA, maskA, layerB, maskB) == BT_FILTER_RELATION_BOTH;
	}

	static bool needsBroadphaseCollision(
		const btBroadphaseProxy& proxyA,
		const btBroadphaseProxy& proxyB)
	{
		return observeBroadphasePair(proxyA, proxyB) == BT_FILTER_RELATION_BOTH;
	}

	static const char* getRelationName(btCollisionFilterRelation relation);

	///Prints the layer/mask/expected/actual table and conflict flags.
	void printTable(FILE* output = 0) const;

private:
	struct ExpectedPair
	{
		int m_indexA;
		int m_indexB;
		btCollisionFilterRelation m_expectedRelation;
	};

	void clear();
	void markDirty();
	btCollisionFilterRelation getExpectedRelation(int indexA, int indexB) const;
	unsigned int evaluateIssues(
		btCollisionFilterRelation expectedRelation,
		btCollisionFilterRelation actualRelation) const;

	btAlignedObjectArray<btCollisionFilterLayer> m_layers;
	btAlignedObjectArray<ExpectedPair> m_expectedPairs;
	btAlignedObjectArray<btCollisionFilterTableEntry> m_table;
	btAlignedObjectArray<unsigned char> m_expectedMatrix;
	btCollisionFilterRelation m_defaultExpectedRelation;
	int m_numConflictingPairs;
	bool m_validated;
};

#endif  //BT_COLLISION_FILTER_SELF_CHECK_H
