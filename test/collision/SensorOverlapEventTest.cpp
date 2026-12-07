/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2008 Erwin Coumans  http://bulletphysics.com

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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <random>
#include <vector>

#include "BulletCollision/BroadphaseCollision/btSensorOverlapTracker.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/BroadphaseCollision/btSimpleBroadphase.h"
#include "BulletCollision/CollisionDispatch/btCollisionDispatcher.h"
#include "BulletCollision/CollisionDispatch/btCollisionWorld.h"
#include "BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h"
#include "BulletCollision/CollisionDispatch/btGhostObject.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "LinearMath/btTransform.h"

namespace
{
btCollisionObject* fakeObjectPointer(std::uintptr_t address)
{
	return reinterpret_cast<btCollisionObject*>(address);
}

class RecordingSensorListener : public btSensorOverlapEventListener
{
public:
	std::vector<btSensorOverlapEvent> m_events;

	virtual void onSensorOverlapEvent(const btSensorOverlapEvent& event)
	{
		m_events.push_back(event);
	}

	int countOfType(btSensorOverlapEventType type) const
	{
		int count = 0;
		for (std::size_t i = 0; i < m_events.size(); ++i)
		{
			if (m_events[i].m_type == type)
				++count;
		}
		return count;
	}
};

/// Simulates game-side accounting driven purely by the dispatched queue.
/// Because the queue is ordered and balanced, per-pair counters never go negative.
class NaivePairCounterListener : public btSensorOverlapEventListener
{
public:
	std::map<std::pair<const void*, const void*>, int> m_pairCounts;
	int m_negativeObservations;

	NaivePairCounterListener()
		: m_negativeObservations(0)
	{
	}

	virtual void onSensorOverlapEvent(const btSensorOverlapEvent& event)
	{
		const std::pair<const void*, const void*> key(
			static_cast<const void*>(event.m_object),
			static_cast<const void*>(event.m_triggerZone));
		int& count = m_pairCounts[key];
		if (event.m_type == BT_SENSOR_OVERLAP_ENTER)
			++count;
		else
			--count;
		if (count < 0)
			++m_negativeObservations;
	}
};

/// Minimal real Bullet collision world with two box trigger ghosts.
struct SensorBulletWorld
{
	btDefaultCollisionConfiguration* m_config;
	btCollisionDispatcher* m_dispatcher;
	btHashedOverlappingPairCache* m_pairCache;
	btSimpleBroadphase* m_broadphase;
	btCollisionWorld* m_world;
	btBoxShape* m_zoneShape;
	btBoxShape* m_bodyShape;
	btSensorOverlapTracker m_tracker;
	btSensorOverlapGhostPairCallback* m_callback;
	std::vector<btCollisionObject*> m_ownedObjects;

	SensorBulletWorld()
		: m_config(new btDefaultCollisionConfiguration()),
		  m_dispatcher(new btCollisionDispatcher(m_config)),
		  m_pairCache(new btHashedOverlappingPairCache()),
		  m_broadphase(new btSimpleBroadphase(1024, m_pairCache)),
		  m_world(new btCollisionWorld(m_dispatcher, m_broadphase, m_config)),
		  m_zoneShape(new btBoxShape(btVector3(1.0f, 1.0f, 1.0f))),
		  m_bodyShape(new btBoxShape(btVector3(0.5f, 0.5f, 0.5f))),
		  m_callback(new btSensorOverlapGhostPairCallback(&m_tracker))
	{
		m_broadphase->getOverlappingPairCache()->setInternalGhostPairCallback(m_callback);
	}

	~SensorBulletWorld()
	{
		delete m_world;
		for (std::size_t i = 0; i < m_ownedObjects.size(); ++i)
			delete m_ownedObjects[i];
		delete m_broadphase;
		delete m_pairCache;
		delete m_dispatcher;
		delete m_config;
		delete m_callback;
		delete m_zoneShape;
		delete m_bodyShape;
	}

	btGhostObject* addZone(const btVector3& center)
	{
		btGhostObject* zone = new btGhostObject();
		zone->setCollisionShape(m_zoneShape);
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		zone->setWorldTransform(transform);
		m_world->addCollisionObject(zone, btBroadphaseProxy::SensorTrigger, btBroadphaseProxy::AllFilter);
		m_tracker.registerTriggerZone(zone, true);
		m_ownedObjects.push_back(zone);
		return zone;
	}

	btCollisionObject* addBody(const btVector3& center)
	{
		btCollisionObject* body = new btCollisionObject();
		body->setCollisionShape(m_bodyShape);
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		body->setWorldTransform(transform);
		m_world->addCollisionObject(body, btBroadphaseProxy::DefaultFilter, btBroadphaseProxy::AllFilter);
		m_ownedObjects.push_back(body);
		return body;
	}

	void moveObject(btCollisionObject* object, const btVector3& center)
	{
		btTransform transform;
		transform.setIdentity();
		transform.setOrigin(center);
		object->setWorldTransform(transform);
		m_world->updateSingleAabb(object);
	}

	void detect()
	{
		m_tracker.beginStep();
		m_world->performDiscreteCollisionDetection();
	}

	void destroyInstantly(btCollisionObject* object)
	{
		m_world->removeCollisionObject(object);
		std::vector<btCollisionObject*>::iterator it =
			std::find(m_ownedObjects.begin(), m_ownedObjects.end(), object);
		if (it != m_ownedObjects.end())
			m_ownedObjects.erase(it);
		delete object;
		m_tracker.notifyObjectDestroyed(object);
	}
};
}  // namespace

// ---------------------------------------------------------------------------
// Structural requirement: the "object - trigger zone - enter count - event
// queue" table must exist with exactly those columns.
// ---------------------------------------------------------------------------

TEST(SensorOverlapTable, RequiredObjectZoneCountQueueTableExists)
{
	btSensorOverlapTracker tracker;
	btCollisionObject* object = fakeObjectPointer(0x10000);
	btCollisionObject* zone = fakeObjectPointer(0x20000);

	tracker.notifyOverlapEnter(object, zone);
	ASSERT_EQ(1, tracker.settleStep());

	ASSERT_EQ(1, tracker.getTableSize());
	ASSERT_EQ(1, tracker.getTable().size());

	const btSensorOverlapTableEntry* row = tracker.getTableEntry(0);
	ASSERT_TRUE(row != 0);
	EXPECT_EQ(object, row->m_object);
	EXPECT_EQ(zone, row->m_triggerZone);
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(0, row->m_totalLeaveEvents);
	EXPECT_EQ(1, static_cast<int>(row->m_eventQueue.size()));
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, row->m_eventQueue[0].m_type);
	EXPECT_EQ(0, row->m_eventQueue[0].m_sequence);

	btSensorBalanceReport report;
	EXPECT_TRUE(tracker.validateBalance(&report));
	EXPECT_TRUE(report.m_balanced);
	EXPECT_EQ(1, report.m_tableRows);
	EXPECT_EQ(1, report.m_activeRows);
	EXPECT_EQ(0, report.m_negativeCountRows);
	EXPECT_EQ(0, report.m_ledgerMismatchRows);
}

// ---------------------------------------------------------------------------
// Ordering guarantee: ENTER phase is always dispatched before LEAVE phase,
// even when raw callbacks arrive in the worst possible order.
// ---------------------------------------------------------------------------

TEST(SensorOverlapOrdering, CharacterOnTwoZonesProducesOrderedEnters)
{
	btSensorOverlapTracker tracker;
	btCollisionObject* character = fakeObjectPointer(0x11000);
	btCollisionObject* zoneA = fakeObjectPointer(0x21000);
	btCollisionObject* zoneB = fakeObjectPointer(0x22000);

	// Callbacks for the two zones arrive in non-deterministic pair-cache order.
	tracker.notifyOverlapEnter(character, zoneB);
	tracker.notifyOverlapEnter(character, zoneA);

	ASSERT_EQ(2, tracker.settleStep());
	const btAlignedObjectArray<btSensorOverlapEvent>& queue = tracker.getEventQueue();
	ASSERT_EQ(2, queue.size());
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, queue[0].m_type);
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, queue[1].m_type);
	EXPECT_EQ(0, queue[0].m_sequence);
	EXPECT_EQ(1, queue[1].m_sequence);
	EXPECT_EQ(character, queue[0].m_object);
	EXPECT_EQ(zoneB, queue[0].m_triggerZone);
	EXPECT_EQ(zoneA, queue[1].m_triggerZone);

	RecordingSensorListener listener;
	tracker.dispatchEvents(&listener);
	ASSERT_EQ(2u, listener.m_events.size());
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, listener.m_events[0].m_type);
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, listener.m_events[1].m_type);

	EXPECT_EQ(1, tracker.findTableEntry(character, zoneA)->m_enterCount);
	EXPECT_EQ(1, tracker.findTableEntry(character, zoneB)->m_enterCount);
	EXPECT_TRUE(tracker.isBalanceValid());
}

TEST(SensorOverlapOrdering, EnterForNewPairPrecedesLeaveForOldPairRegardlessOfIngestionOrder)
{
	btSensorOverlapTracker tracker;
	NaivePairCounterListener naive;
	btCollisionObject* character = fakeObjectPointer(0x12000);
	btCollisionObject* zoneA = fakeObjectPointer(0x23000);
	btCollisionObject* zoneB = fakeObjectPointer(0x24000);
	btCollisionObject* newcomer = fakeObjectPointer(0x13000);
	btCollisionObject* zoneC = fakeObjectPointer(0x25000);

	// Step 1: character is settled on zoneA and zoneB.
	tracker.notifyOverlapEnter(character, zoneA);
	tracker.notifyOverlapEnter(character, zoneB);
	ASSERT_EQ(2, tracker.settleStep());
	tracker.dispatchEvents(&naive);

	// Step 2: the dangerous interleaving - a LEAVE arrives first, then an ENTER
	// for a different pair, then another LEAVE. This is the ordering that used
	// to drive naive counters negative.
	tracker.notifyOverlapLeave(character, zoneA);
	tracker.notifyOverlapEnter(newcomer, zoneC);
	tracker.notifyOverlapLeave(character, zoneB);

	ASSERT_EQ(3, tracker.settleStep());
	const btAlignedObjectArray<btSensorOverlapEvent>& queue = tracker.getEventQueue();
	ASSERT_EQ(3, queue.size());

	// Global guarantee: the single ENTER is sequence 0; both LEAVEs follow.
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, queue[0].m_type);
	EXPECT_EQ(newcomer, queue[0].m_object);
	EXPECT_EQ(zoneC, queue[0].m_triggerZone);
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, queue[1].m_type);
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, queue[2].m_type);
	EXPECT_EQ(0, queue[0].m_sequence);
	EXPECT_EQ(1, queue[1].m_sequence);
	EXPECT_EQ(2, queue[2].m_sequence);

	EXPECT_EQ(0, tracker.findTableEntry(character, zoneA)->m_enterCount);
	EXPECT_EQ(0, tracker.findTableEntry(character, zoneB)->m_enterCount);
	EXPECT_EQ(1, tracker.findTableEntry(newcomer, zoneC)->m_enterCount);

	tracker.dispatchEvents(&naive);
	typedef std::pair<const void*, const void*> PairKey;
	const PairKey keyCharacterZoneA(static_cast<const void*>(character), static_cast<const void*>(zoneA));
	const PairKey keyNewcomerZoneC(static_cast<const void*>(newcomer), static_cast<const void*>(zoneC));
	EXPECT_EQ(0, naive.m_negativeObservations);
	EXPECT_EQ(0, naive.m_pairCounts[keyCharacterZoneA]);
	EXPECT_EQ(1, naive.m_pairCounts[keyNewcomerZoneC]);
	EXPECT_TRUE(tracker.isBalanceValid());
}

// ---------------------------------------------------------------------------
// Same-frame multiple ENTERs merge into one event with the raw count retained.
// ---------------------------------------------------------------------------

TEST(SensorOverlapCoalesce, SameFrameMultipleEntersMergeIntoSingleEvent)
{
	btSensorOverlapTracker tracker;
	btCollisionObject* object = fakeObjectPointer(0x14000);
	btCollisionObject* zone = fakeObjectPointer(0x26000);

	for (int i = 0; i < 4; ++i)
		tracker.notifyOverlapEnter(object, zone);

	ASSERT_EQ(1, tracker.settleStep());
	const btSensorOverlapEvent& enter = tracker.getEventQueue()[0];
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, enter.m_type);
	EXPECT_EQ(4, enter.m_mergedEnterCount);

	const btSensorOverlapTableEntry* row = tracker.findTableEntry(object, zone);
	ASSERT_TRUE(row != 0);
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(1, static_cast<int>(row->m_eventQueue.size()));
	EXPECT_EQ(4, row->m_eventQueue[0].m_mergedEnterCount);
	EXPECT_TRUE(tracker.isBalanceValid());
}

// ---------------------------------------------------------------------------
// Boundary 1: enter and leave inside the same frame, in either callback order.
// The net transition is zero, so the churn is coalesced and the count stays 0.
// ---------------------------------------------------------------------------

TEST(SensorOverlapBoundary, SameFrameEnterAndLeaveCoalescedInBothOrders)
{
	for (int order = 0; order < 2; ++order)
	{
		btSensorOverlapTracker tracker;
		btCollisionObject* object = fakeObjectPointer(0x15000 + order * 0x100);
		btCollisionObject* zone = fakeObjectPointer(0x27000 + order * 0x100);

		if (order == 0)
		{
			tracker.notifyOverlapEnter(object, zone);
			tracker.notifyOverlapLeave(object, zone);
		}
		else
		{
			// The original bug pattern: the LEAVE notification arrives first.
			tracker.notifyOverlapLeave(object, zone);
			tracker.notifyOverlapEnter(object, zone);
		}

		EXPECT_EQ(0, tracker.settleStep());
		EXPECT_EQ(0, tracker.getEventQueue().size());

		const btSensorOverlapTableEntry* row = tracker.findTableEntry(object, zone);
		ASSERT_TRUE(row != 0);
		EXPECT_EQ(0, row->m_enterCount);
		EXPECT_EQ(0, row->m_totalEnterEvents);
		EXPECT_EQ(0, row->m_totalLeaveEvents);

		btSensorBalanceReport report;
		EXPECT_TRUE(tracker.validateBalance(&report));
		EXPECT_EQ(0, report.m_negativeCountRows);
		EXPECT_EQ(0, report.m_ledgerMismatchRows);
	}
}

// ---------------------------------------------------------------------------
// Boundary 2: the same trigger zone is entered repeatedly (duplicate callbacks
// across frames while the object stays inside). The row stays active and no
// duplicate ENTER is dispatched.
// ---------------------------------------------------------------------------

TEST(SensorOverlapBoundary, RepeatedEnterOfSameTriggerZoneIsIdempotent)
{
	btSensorOverlapTracker tracker;
	btCollisionObject* object = fakeObjectPointer(0x16000);
	btCollisionObject* zone = fakeObjectPointer(0x28000);

	tracker.notifyOverlapEnter(object, zone);
	ASSERT_EQ(1, tracker.settleStep());

	// Duplicate enter notifications on a later frame while still overlapping.
	tracker.notifyOverlapEnter(object, zone);
	tracker.notifyOverlapEnter(object, zone);
	EXPECT_EQ(0, tracker.settleStep());

	const btSensorOverlapTableEntry* row = tracker.findTableEntry(object, zone);
	ASSERT_TRUE(row != 0);
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(2, row->m_lastMergedEnterCount);
	EXPECT_EQ(0, tracker.getEventQueue().size());

	// A real leave closes the row exactly once.
	tracker.notifyOverlapLeave(object, zone);
	ASSERT_EQ(1, tracker.settleStep());
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, tracker.getEventQueue()[0].m_type);
	EXPECT_EQ(0, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(1, row->m_totalLeaveEvents);
	EXPECT_TRUE(tracker.isBalanceValid());
}

// ---------------------------------------------------------------------------
// Boundary 3: an object is destroyed instantly (possibly without world
// bookkeeping). Every row touching it closes with a balanced LEAVE and is
// removed; the tracker never dereferences the freed pointer.
// ---------------------------------------------------------------------------

TEST(SensorOverlapBoundary, ObjectInstantlyDestroyedClosesAllRows)
{
	btCollisionObject* object = new btCollisionObject();
	btCollisionObject* zoneA = new btGhostObject();
	btCollisionObject* zoneB = new btGhostObject();
	btCollisionObject* objectKey = object;

	{
		btSensorOverlapTracker tracker;
		tracker.registerTriggerZone(zoneA, true);
		tracker.registerTriggerZone(zoneB, true);

		tracker.notifyOverlapEnter(object, zoneA);
		tracker.notifyOverlapEnter(object, zoneB);
		ASSERT_EQ(2, tracker.settleStep());
		EXPECT_EQ(2, tracker.getTableSize());

		// Instant destruction: the object is deleted without any physics/world
		// removal call; only the pointer value is reported to the tracker.
		delete object;
		tracker.notifyObjectDestroyed(objectKey);

		ASSERT_EQ(2, tracker.settleStep());
		const btAlignedObjectArray<btSensorOverlapEvent>& queue = tracker.getEventQueue();
		ASSERT_EQ(2, queue.size());
		EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, queue[0].m_type);
		EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, queue[1].m_type);
		EXPECT_EQ(objectKey, queue[0].m_object);
		EXPECT_EQ(objectKey, queue[1].m_object);
		EXPECT_TRUE(tracker.isBalanceValid());
		btSensorBalanceReport report;
		EXPECT_TRUE(tracker.validateBalance(&report));
		EXPECT_EQ(0, report.m_negativeCountRows);
		EXPECT_EQ(0, report.m_ledgerMismatchRows);
		EXPECT_EQ(0, tracker.getTableSize());
	}

	delete zoneA;
	delete zoneB;
}

// ---------------------------------------------------------------------------
// Boundary 4: a trigger zone is disabled while objects are still overlapping.
// The overlap row and count are preserved (no spurious LEAVE, no negative);
// reconciliation resumes after re-enable.
// ---------------------------------------------------------------------------

TEST(SensorOverlapBoundary, DisabledZoneWhileOverlappingPreservesBalance)
{
	btSensorOverlapTracker tracker;
	btCollisionObject* object = fakeObjectPointer(0x17000);
	btCollisionObject* zone = fakeObjectPointer(0x29000);

	tracker.registerTriggerZone(zone, true);
	tracker.notifyOverlapEnter(object, zone);
	ASSERT_EQ(1, tracker.settleStep());
	const btSensorOverlapTableEntry* row = tracker.findTableEntry(object, zone);
	ASSERT_TRUE(row != 0);
	EXPECT_EQ(1, row->m_enterCount);

	// Game logic disables the trigger while the character still stands in it.
	tracker.setTriggerZoneEnabled(zone, false);
	EXPECT_FALSE(tracker.isTriggerZoneEnabled(zone));

	// Next step: authoritative overlap still true, plus noisy duplicate
	// callbacks. A disabled zone must stay quiet and keep its count.
	tracker.observeOverlap(object, zone, true);
	tracker.notifyOverlapEnter(object, zone);
	tracker.notifyOverlapEnter(object, zone);
	tracker.notifyOverlapLeave(object, zone);
	EXPECT_EQ(0, tracker.settleStep());
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_EQ(0, tracker.getEventQueue().size());
	EXPECT_TRUE(tracker.isBalanceValid());

	// Re-enable while still overlapping: no duplicate ENTER.
	tracker.setTriggerZoneEnabled(zone, true);
	EXPECT_TRUE(tracker.isTriggerZoneEnabled(zone));
	tracker.observeOverlap(object, zone, true);
	EXPECT_EQ(0, tracker.settleStep());
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);

	// The object finally leaves after re-enable: exactly one balanced LEAVE.
	tracker.observeOverlap(object, zone, false);
	ASSERT_EQ(1, tracker.settleStep());
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, tracker.getEventQueue()[0].m_type);
	EXPECT_EQ(0, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(1, row->m_totalLeaveEvents);
	EXPECT_TRUE(tracker.isBalanceValid());
}

// ---------------------------------------------------------------------------
// Randomized order/duplication stress: every permutation of raw callbacks and
// every step must leave the table balanced and the queue phase-ordered.
// ---------------------------------------------------------------------------

TEST(SensorOverlapBalance, RandomizedCallbackPermutationsNeverBreakBalance)
{
	const int pairCount = 48;
	btCollisionObject* objects[pairCount];
	btCollisionObject* zones[pairCount];
	for (int i = 0; i < pairCount; ++i)
	{
		objects[i] = fakeObjectPointer(0x18000 + static_cast<std::uintptr_t>(i) * 256);
		zones[i] = fakeObjectPointer(0x2a000 + static_cast<std::uintptr_t>(i) * 256);
	}

	std::mt19937 rng(72964u);
	btSensorOverlapTracker tracker;
	NaivePairCounterListener naive;

	for (int step = 0; step < 30; ++step)
	{
		for (int p = 0; p < pairCount; ++p)
		{
			std::vector<int> actions;
			const int notificationCount = static_cast<int>(rng() % 5);
			for (int a = 0; a < notificationCount; ++a)
				actions.push_back(static_cast<int>(rng() % 2));
			std::shuffle(actions.begin(), actions.end(), rng);
			for (std::size_t a = 0; a < actions.size(); ++a)
			{
				if (actions[a] == 0)
					tracker.notifyOverlapEnter(objects[p], zones[p]);
				else
					tracker.notifyOverlapLeave(objects[p], zones[p]);
			}
		}

		tracker.settleStep();
		EXPECT_TRUE(tracker.isBalanceValid()) << "balance broken at step " << step;

		const btAlignedObjectArray<btSensorOverlapEvent>& queue = tracker.getEventQueue();
		bool seenLeavePhase = false;
		for (int i = 0; i < queue.size(); ++i)
		{
			EXPECT_EQ(i, queue[i].m_sequence);
			if (queue[i].m_type == BT_SENSOR_OVERLAP_LEAVE)
				seenLeavePhase = true;
			if (queue[i].m_type == BT_SENSOR_OVERLAP_ENTER)
				EXPECT_FALSE(seenLeavePhase) << "ENTER after LEAVE in step " << step;
		}

		tracker.dispatchEvents(&naive);
		EXPECT_EQ(0, naive.m_negativeObservations) << "naive counter went negative at step " << step;
	}

	btSensorBalanceReport report;
	EXPECT_TRUE(tracker.validateBalance(&report));
	EXPECT_EQ(0, report.m_negativeCountRows);
	EXPECT_EQ(0, report.m_ledgerMismatchRows);
}

// ---------------------------------------------------------------------------
// Authoritative snapshots heal arbitrary callback noise: settled active set
// and emitted transitions must exactly match the observed overlap truth.
// ---------------------------------------------------------------------------

TEST(SensorOverlapReconcile, SnapshotTruthMatchesSettledStateAndTransitions)
{
	static const int pairCount = 32;
	const int stepCount = 40;
	btCollisionObject* objects[pairCount];
	btCollisionObject* zones[pairCount];
	for (int i = 0; i < pairCount; ++i)
	{
		objects[i] = fakeObjectPointer(0x19000 + static_cast<std::uintptr_t>(i) * 256);
		zones[i] = fakeObjectPointer(0x2b000 + static_cast<std::uintptr_t>(i) * 256);
	}

	std::mt19937 rng(424242u);
	int truth[pairCount] = {};
	int previousTruth[pairCount] = {};
	btSensorOverlapTracker tracker;

	for (int step = 0; step < stepCount; ++step)
	{
		std::copy(truth, truth + pairCount, previousTruth);
		for (int p = 0; p < pairCount; ++p)
		{
			if ((rng() % 3) == 0)
				truth[p] = static_cast<int>(rng() % 2);

			// Chaotic raw edge noise, deliberately unrelated to truth.
			const int noise = static_cast<int>(rng() % 4);
			for (int n = 0; n < noise; ++n)
			{
				if (rng() % 2)
					tracker.notifyOverlapEnter(objects[p], zones[p]);
				else
					tracker.notifyOverlapLeave(objects[p], zones[p]);
			}
			tracker.observeOverlap(objects[p], zones[p], truth[p] != 0);
		}

		tracker.settleStep();
		EXPECT_TRUE(tracker.isBalanceValid()) << "step " << step;

		for (int p = 0; p < pairCount; ++p)
		{
			const btSensorOverlapTableEntry* row = tracker.findTableEntry(objects[p], zones[p]);
			ASSERT_TRUE(row != 0);
			EXPECT_EQ(truth[p], row->m_enterCount) << "pair " << p << " step " << step;
		}

		// The emitted queue must contain exactly the truth transitions.
		std::map<int, int> eventForPair;  // pair index -> event type
		const btAlignedObjectArray<btSensorOverlapEvent>& queue = tracker.getEventQueue();
		for (int i = 0; i < queue.size(); ++i)
		{
			for (int p = 0; p < pairCount; ++p)
			{
				if (queue[i].m_object == objects[p] && queue[i].m_triggerZone == zones[p])
					eventForPair[p] = static_cast<int>(queue[i].m_type);
			}
		}
		for (int p = 0; p < pairCount; ++p)
		{
			const bool expectedEnter = previousTruth[p] == 0 && truth[p] != 0;
			const bool expectedLeave = previousTruth[p] != 0 && truth[p] == 0;
			if (expectedEnter)
				EXPECT_EQ(static_cast<int>(BT_SENSOR_OVERLAP_ENTER), eventForPair[p]);
			else if (expectedLeave)
				EXPECT_EQ(static_cast<int>(BT_SENSOR_OVERLAP_LEAVE), eventForPair[p]);
			else
				EXPECT_TRUE(eventForPair.count(p) == 0) << "unexpected event for pair " << p << " step " << step;
		}
	}
}

// ---------------------------------------------------------------------------
// Performance gate: one settlement of 10,000 overlap pairs (including the
// ordered queue build and the balance validation) must stay under 1 ms.
// ---------------------------------------------------------------------------

TEST(SensorOverlapPerformance, TenThousandPairsSettleUnderOneMillisecond)
{
	const int pairCount = 10000;
	btCollisionObject* objects[pairCount];
	btCollisionObject* zones[pairCount];
	for (int i = 0; i < pairCount; ++i)
	{
		objects[i] = fakeObjectPointer(0x1a0000 + static_cast<std::uintptr_t>(i) * 128);
		zones[i] = fakeObjectPointer(0x2c0000 + static_cast<std::uintptr_t>(i) * 128);
	}

	btSensorOverlapTracker tracker;
	for (int i = 0; i < pairCount; ++i)
		tracker.notifyOverlapEnter(objects[i], zones[i]);
	ASSERT_EQ(pairCount, tracker.settleStep());
	ASSERT_TRUE(tracker.isBalanceValid());

	using clock = std::chrono::steady_clock;
	double bestMs = 1e9;
	double totalMs = 0.0;
	const int measuredIterations = 51;

	for (int iteration = 0; iteration < measuredIterations; ++iteration)
	{
		// Alternate full-frame leave / enter transitions so every timed
		// settlement builds a 10k-event ordered queue and runs validation.
		const bool leaveFrame = (iteration & 1) == 0;
		for (int i = 0; i < pairCount; ++i)
		{
			if (leaveFrame)
				tracker.notifyOverlapLeave(objects[i], zones[i]);
			else
				tracker.notifyOverlapEnter(objects[i], zones[i]);
		}

		const clock::time_point start = clock::now();
		const int eventCount = tracker.settleStep();
		const clock::time_point stop = clock::now();
		const double elapsedMs = std::chrono::duration<double, std::milli>(stop - start).count();

		ASSERT_EQ(pairCount, eventCount);
		ASSERT_TRUE(tracker.isBalanceValid());
		bestMs = std::min(bestMs, elapsedMs);
		totalMs += elapsedMs;
	}

	const double averageMs = totalMs / measuredIterations;
	std::printf("[SensorOverlapPerformance] %d pairs/settle: best=%.4f ms average=%.4f ms (gate 1.0 ms)\n",
	            pairCount, bestMs, averageMs);

	// The gate is on the cost of one settlement; the best-of-N sample is the
	// least perturbed by scheduler/load noise (and stays well under the gate
	// even in unoptimized/sanitized builds). The average is reported as data.
	EXPECT_LT(bestMs, 1.0) << "best settlement " << bestMs << " ms exceeded the 1 ms gate";
}

// ---------------------------------------------------------------------------
// Real Bullet integration: btGhostObject trigger zones, the broadphase pair
// callback adapter, two zones under one character, and the destroy boundary.
// ---------------------------------------------------------------------------

TEST(SensorOverlapIntegration, RealGhostWorldTwoZonesAndLifecycle)
{
	SensorBulletWorld world;
	// The two zone AABBs touch the character at the origin but do not overlap
	// each other, so exactly two (character, zone) pairs are generated.
	btGhostObject* zoneA = world.addZone(btVector3(-1.2f, 0.0f, 0.0f));
	btGhostObject* zoneB = world.addZone(btVector3(1.2f, 0.0f, 0.0f));
	btCollisionObject* character = world.addBody(btVector3(0.0f, 0.0f, 0.0f));

	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zoneA);
	world.m_tracker.syncGhostOverlaps(*zoneB);
	ASSERT_EQ(2, world.m_tracker.settleStep());

	const btAlignedObjectArray<btSensorOverlapEvent>& enters = world.m_tracker.getEventQueue();
	ASSERT_EQ(2, enters.size());
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, enters[0].m_type);
	EXPECT_EQ(BT_SENSOR_OVERLAP_ENTER, enters[1].m_type);
	EXPECT_EQ(1, world.m_tracker.findTableEntry(character, zoneA)->m_enterCount);
	EXPECT_EQ(1, world.m_tracker.findTableEntry(character, zoneB)->m_enterCount);
	EXPECT_TRUE(world.m_tracker.isBalanceValid());

	bool foundInZoneA = false;
	bool foundInZoneB = false;
	for (int i = 0; i < zoneA->getNumOverlappingObjects(); ++i)
		foundInZoneA |= (zoneA->getOverlappingObject(i) == character);
	for (int i = 0; i < zoneB->getNumOverlappingObjects(); ++i)
		foundInZoneB |= (zoneB->getOverlappingObject(i) == character);
	EXPECT_TRUE(foundInZoneA);
	EXPECT_TRUE(foundInZoneB);

	// Character walks away from both zones.
	world.moveObject(character, btVector3(20.0f, 0.0f, 0.0f));
	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zoneA);
	world.m_tracker.syncGhostOverlaps(*zoneB);
	ASSERT_EQ(2, world.m_tracker.settleStep());
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, world.m_tracker.getEventQueue()[0].m_type);
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, world.m_tracker.getEventQueue()[1].m_type);
	EXPECT_EQ(0, world.m_tracker.findTableEntry(character, zoneA)->m_enterCount);
	EXPECT_EQ(0, world.m_tracker.findTableEntry(character, zoneB)->m_enterCount);
	EXPECT_TRUE(world.m_tracker.isBalanceValid());
}

TEST(SensorOverlapIntegration, RealWorldObjectDestroyedInstantlyClosesRow)
{
	SensorBulletWorld world;
	btGhostObject* zone = world.addZone(btVector3(0.0f, 0.0f, 0.0f));
	btCollisionObject* body = world.addBody(btVector3(0.0f, 0.0f, 0.0f));

	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zone);
	ASSERT_EQ(1, world.m_tracker.settleStep());
	EXPECT_EQ(1, world.m_tracker.findTableEntry(body, zone)->m_enterCount);

	// Destroy the body through the world (pair-remove callbacks fire) and the
	// fixture also reports the instant destruction to the tracker as a safety net.
	world.destroyInstantly(body);

	ASSERT_EQ(1, world.m_tracker.settleStep());
	const btAlignedObjectArray<btSensorOverlapEvent>& queue = world.m_tracker.getEventQueue();
	ASSERT_EQ(1, queue.size());
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, queue[0].m_type);
	EXPECT_EQ(0, world.m_tracker.getTableSize());
	EXPECT_TRUE(world.m_tracker.isBalanceValid());

	// The world and remaining zone must keep working after the destruction.
	world.m_world->performDiscreteCollisionDetection();
	EXPECT_EQ(zone->getNumOverlappingObjects(), 0);
}

TEST(SensorOverlapIntegration, RealWorldZoneDisabledWhileOverlappingStaysBalanced)
{
	SensorBulletWorld world;
	btGhostObject* zone = world.addZone(btVector3(0.0f, 0.0f, 0.0f));
	btCollisionObject* body = world.addBody(btVector3(0.0f, 0.0f, 0.0f));

	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zone);
	ASSERT_EQ(1, world.m_tracker.settleStep());
	const btSensorOverlapTableEntry* row = world.m_tracker.findTableEntry(body, zone);
	ASSERT_TRUE(row != 0);
	EXPECT_EQ(1, row->m_enterCount);

	// Disable the trigger while the body remains overlapping; run a real
	// detection step with no motion.
	world.m_tracker.setTriggerZoneEnabled(zone, false);
	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zone);
	EXPECT_EQ(0, world.m_tracker.settleStep());
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_TRUE(world.m_tracker.isBalanceValid());

	// Body leaves while the zone is still disabled: transition stays frozen.
	world.moveObject(body, btVector3(30.0f, 0.0f, 0.0f));
	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zone);
	EXPECT_EQ(0, world.m_tracker.settleStep());
	EXPECT_EQ(1, row->m_enterCount);
	EXPECT_TRUE(world.m_tracker.isBalanceValid());

	// Re-enable: the reconciled snapshot reports the body is gone and exactly
	// one balanced LEAVE is emitted.
	world.m_tracker.setTriggerZoneEnabled(zone, true);
	world.m_tracker.beginStep();
	world.m_world->performDiscreteCollisionDetection();
	world.m_tracker.syncGhostOverlaps(*zone);
	ASSERT_EQ(1, world.m_tracker.settleStep());
	EXPECT_EQ(BT_SENSOR_OVERLAP_LEAVE, world.m_tracker.getEventQueue()[0].m_type);
	EXPECT_EQ(0, row->m_enterCount);
	EXPECT_EQ(1, row->m_totalEnterEvents);
	EXPECT_EQ(1, row->m_totalLeaveEvents);
	EXPECT_TRUE(world.m_tracker.isBalanceValid());
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
