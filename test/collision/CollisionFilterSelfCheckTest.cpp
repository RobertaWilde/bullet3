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

#include <gtest/gtest.h>

#include "BulletCollision/BroadphaseCollision/btCollisionFilterSelfCheck.h"
#include "LinearMath/btQuickprof.h"

TEST(CollisionFilterSelfCheck, InitializationBuildsTheRequiredObservationTable)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 2),
		btCollisionFilterLayer(2, 1)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);

	ASSERT_TRUE(check.isValid());
	ASSERT_EQ(1, check.getTable().size());

	const btCollisionFilterTableEntry& entry = check.getTable()[0];
	EXPECT_EQ(1, entry.m_layerA);
	EXPECT_EQ(2, entry.m_maskA);
	EXPECT_EQ(2, entry.m_layerB);
	EXPECT_EQ(1, entry.m_maskB);
	EXPECT_EQ(BT_FILTER_RELATION_BOTH, entry.m_expectedRelation);
	EXPECT_EQ(BT_FILTER_RELATION_BOTH, entry.m_actualObservation);
	EXPECT_EQ(BT_FILTER_ISSUE_NONE, entry.m_issues);
}

TEST(CollisionFilterSelfCheck, AllZeroMasksAreUnreachable)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 0),
		btCollisionFilterLayer(2, 0)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);

	EXPECT_FALSE(check.isValid());
	ASSERT_EQ(1, check.getNumConflictingPairs());
	const btCollisionFilterTableEntry& entry = check.getTable()[0];
	EXPECT_EQ(BT_FILTER_RELATION_NONE, entry.m_actualObservation);
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_UNREACHABLE_COMBINATION));
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_MUTUAL_PASS_THROUGH));
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_EXPECTATION_MISMATCH));
}

TEST(CollisionFilterSelfCheck, AllOneMasksReachBothDirections)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, -1),
		btCollisionFilterLayer(2, -1)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);

	EXPECT_TRUE(check.isValid());
	ASSERT_EQ(1, check.getTable().size());
	EXPECT_EQ(BT_FILTER_RELATION_BOTH, check.getTable()[0].m_actualObservation);
}

TEST(CollisionFilterSelfCheck, SingleSidedAllowIsReportedAsOneWay)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 2),
		btCollisionFilterLayer(2, 0)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);

	EXPECT_FALSE(check.isValid());
	const btCollisionFilterTableEntry& entry = check.getTable()[0];
	EXPECT_EQ(BT_FILTER_RELATION_A_TO_B, entry.m_actualObservation);
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_ONE_WAY_REACHABILITY));
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_MUTUAL_PASS_THROUGH));
	EXPECT_FALSE(entry.hasIssue(BT_FILTER_ISSUE_UNREACHABLE_COMBINATION));
}

TEST(CollisionFilterSelfCheck, ReverseSingleSidedAllowIsReportedAsOneWay)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 0),
		btCollisionFilterLayer(2, 1)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);

	EXPECT_FALSE(check.isValid());
	const btCollisionFilterTableEntry& entry = check.getTable()[0];
	EXPECT_EQ(BT_FILTER_RELATION_B_TO_A, entry.m_actualObservation);
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_ONE_WAY_REACHABILITY));
}

TEST(CollisionFilterSelfCheck, UnexpectedBothWaysCollisionIsReported)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 1),
		btCollisionFilterLayer(1, 1)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_NONE);

	EXPECT_FALSE(check.isValid());
	const btCollisionFilterTableEntry& entry = check.getTable()[0];
	EXPECT_EQ(BT_FILTER_RELATION_BOTH, entry.m_actualObservation);
	EXPECT_TRUE(entry.hasIssue(BT_FILTER_ISSUE_UNEXPECTED_COLLISION));
}

TEST(CollisionFilterSelfCheck, RuntimeLayerMaskChangesAreResampled)
{
	const btCollisionFilterLayer layers[] = {
		btCollisionFilterLayer(1, 2),
		btCollisionFilterLayer(2, 1)};
	btCollisionFilterSelfCheck check(layers, 2, BT_FILTER_RELATION_BOTH);
	ASSERT_TRUE(check.isValid());

	check.setLayerMask(1, 0);
	EXPECT_TRUE(check.isDirty());
	EXPECT_FALSE(check.validate());
	EXPECT_EQ(BT_FILTER_RELATION_A_TO_B, check.getTable()[0].m_actualObservation);
	EXPECT_TRUE(check.getTable()[0].hasIssue(BT_FILTER_ISSUE_ONE_WAY_REACHABILITY));

	check.setLayer(1, 4, 0);
	EXPECT_FALSE(check.validate());
	EXPECT_EQ(BT_FILTER_RELATION_NONE, check.getTable()[0].m_actualObservation);
	EXPECT_TRUE(check.getTable()[0].hasIssue(BT_FILTER_ISSUE_UNREACHABLE_COMBINATION));
}

TEST(CollisionFilterSelfCheck, ActualBroadphaseProxyObservationMatchesTheTable)
{
	const btVector3 zero(0, 0, 0);
	btBroadphaseProxy proxyA(zero, zero, 0, 1, 2);
	btBroadphaseProxy proxyB(zero, zero, 0, 2, 0);

	EXPECT_EQ(
		BT_FILTER_RELATION_A_TO_B,
		btCollisionFilterSelfCheck::observeBroadphasePair(proxyA, proxyB));
	EXPECT_FALSE(
		btCollisionFilterSelfCheck::needsBroadphaseCollision(proxyA, proxyB));
}

TEST(CollisionFilterSelfCheck, ThousandLayerPairwiseValidationUnderTwentyMilliseconds)
{
	const int numLayers = 1000;
	btAlignedObjectArray<btCollisionFilterLayer> layers;
	layers.reserve(numLayers);
	for (int i = 0; i < numLayers; ++i)
	{
		layers.push_back(btCollisionFilterLayer(i + 1, -1));
	}

	btCollisionFilterSelfCheck initializedCheck;
	btClock initializationClock;
	initializationClock.reset();
	initializedCheck.initialize(layers, BT_FILTER_RELATION_BOTH);
	unsigned long long initializationMs = initializationClock.getTimeMilliseconds();

	EXPECT_TRUE(initializedCheck.isValid());
	EXPECT_EQ(numLayers * (numLayers - 1) / 2, initializedCheck.getTable().size());
	EXPECT_LT(initializationMs, 20ULL);

	btCollisionFilterSelfCheck check;
	for (int i = 0; i < numLayers; ++i)
	{
		check.addLayer(layers[i].m_layer, layers[i].m_mask);
	}
	check.setExpectedRelationForAllPairs(BT_FILTER_RELATION_BOTH);

	btClock clock;
	clock.reset();
	bool isValid = check.validate();
	unsigned long long elapsedMs = clock.getTimeMilliseconds();

	EXPECT_TRUE(isValid);
	EXPECT_EQ(numLayers * (numLayers - 1) / 2, check.getTable().size());
	EXPECT_LT(elapsedMs, 20ULL);
}
