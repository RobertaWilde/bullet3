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

#include "btSensorOverlapTracker.h"

#include "BulletCollision/BroadphaseCollision/btBroadphaseProxy.h"
#include "BulletCollision/CollisionDispatch/btGhostObject.h"

namespace
{
btSensorOverlapEvent makeSettledEvent(btSensorOverlapEventType type,
                                      const btSensorOverlapTableEntry* entry,
                                      int stepIndex)
{
	btSensorOverlapEvent event;
	event.m_type = type;
	event.m_object = entry->m_object;
	event.m_triggerZone = entry->m_triggerZone;
	event.m_stepIndex = stepIndex;
	event.m_sequence = -1;
	event.m_mergedEnterCount = 1;
	event.m_enterCountAfter = (type == BT_SENSOR_OVERLAP_ENTER) ? 1 : 0;
	return event;
}
}  // namespace

btSensorOverlapTracker::btSensorOverlapTracker()
	: m_stepIndex(0),
	  m_mergeSameFrameEnters(true)
{
}

btSensorOverlapTracker::~btSensorOverlapTracker()
{
	for (int i = 0; i < m_table.size(); ++i)
	{
		delete *m_table.getAtIndex(i);
	}
	m_table.clear();
}

void btSensorOverlapTracker::registerTriggerZone(btCollisionObject* triggerZone, bool enabled)
{
	if (!triggerZone)
		return;
	m_zoneRegistry.insert(btHashPtr(triggerZone), enabled ? 1 : 0);
	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		if (entry->m_triggerZone == triggerZone)
		{
			entry->m_zoneEnabled = enabled ? 1 : 0;
		}
	}
}

void btSensorOverlapTracker::unregisterTriggerZone(btCollisionObject* triggerZone)
{
	if (!triggerZone)
		return;
	m_zoneRegistry.remove(btHashPtr(triggerZone));
}

void btSensorOverlapTracker::setTriggerZoneEnabled(btCollisionObject* triggerZone, bool enabled)
{
	if (!triggerZone)
		return;
	m_zoneRegistry.insert(btHashPtr(triggerZone), enabled ? 1 : 0);
	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		if (entry->m_triggerZone == triggerZone)
		{
			entry->m_zoneEnabled = enabled ? 1 : 0;
		}
	}
}

bool btSensorOverlapTracker::isTriggerZoneRegistered(btCollisionObject* triggerZone) const
{
	if (!triggerZone)
		return false;
	return m_zoneRegistry.find(btHashPtr(triggerZone)) != 0;
}

bool btSensorOverlapTracker::isTriggerZoneEnabled(btCollisionObject* triggerZone) const
{
	if (!triggerZone)
		return false;
	const int* enabled = m_zoneRegistry.find(btHashPtr(triggerZone));
	return enabled ? (*enabled != 0) : true;
}

btSensorOverlapTableEntry* btSensorOverlapTracker::getOrCreateEntry(btCollisionObject* object,
                                                                   btCollisionObject* triggerZone)
{
	btSensorOverlapPairKey key(object, triggerZone);
	btSensorOverlapTableEntry** existing = m_table.find(key);
	if (existing)
	{
		return *existing;
	}

	btSensorOverlapTableEntry* entry = new btSensorOverlapTableEntry();
	entry->m_object = object;
	entry->m_triggerZone = triggerZone;
	const int* enabled = m_zoneRegistry.find(btHashPtr(triggerZone));
	entry->m_zoneEnabled = (enabled != 0 && *enabled == 0) ? 0 : 1;
	m_table.insert(key, entry);
	return entry;
}

void btSensorOverlapTracker::resetStepStaging(btSensorOverlapTableEntry* entry)
{
	entry->m_stepEnterNotifications = 0;
	entry->m_stepLeaveNotifications = 0;
	entry->m_hasSnapshot = 0;
	entry->m_snapshotOverlapping = 0;
	entry->m_destroyedMask = 0;
}

void btSensorOverlapTracker::beginStep()
{
	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		entry->m_stepEnterNotifications = 0;
		entry->m_stepLeaveNotifications = 0;
		entry->m_hasSnapshot = 0;
		entry->m_snapshotOverlapping = 0;
		entry->m_eventQueue.resizeNoInitialize(0);
	}
}

void btSensorOverlapTracker::notifyOverlapEnter(btCollisionObject* object, btCollisionObject* triggerZone)
{
	if (!object || !triggerZone)
		return;
	btSensorOverlapTableEntry* entry = getOrCreateEntry(object, triggerZone);
	entry->m_stepEnterNotifications++;
	btSensorOverlapEvent raw = makeSettledEvent(BT_SENSOR_OVERLAP_ENTER, entry, m_stepIndex);
	raw.m_mergedEnterCount = 1;
	entry->m_eventQueue.push_back(raw);
}

void btSensorOverlapTracker::notifyOverlapLeave(btCollisionObject* object, btCollisionObject* triggerZone)
{
	if (!object || !triggerZone)
		return;
	btSensorOverlapTableEntry* entry = getOrCreateEntry(object, triggerZone);
	entry->m_stepLeaveNotifications++;
	btSensorOverlapEvent raw = makeSettledEvent(BT_SENSOR_OVERLAP_LEAVE, entry, m_stepIndex);
	raw.m_mergedEnterCount = 0;
	entry->m_eventQueue.push_back(raw);
}

void btSensorOverlapTracker::observeOverlap(btCollisionObject* object,
                                            btCollisionObject* triggerZone,
                                            bool overlapping)
{
	if (!object || !triggerZone)
		return;
	btSensorOverlapTableEntry* entry = getOrCreateEntry(object, triggerZone);
	entry->m_hasSnapshot = 1;
	entry->m_snapshotOverlapping = overlapping ? 1 : 0;
}

void btSensorOverlapTracker::syncGhostOverlaps(const btGhostObject& triggerGhost)
{
	btCollisionObject* zone = const_cast<btGhostObject*>(&triggerGhost);

	// The ghost list is the complete current overlap set of this zone:
	// first mark every known row of the zone as "not observed", then mark
	// the objects still in the ghost list as overlapping.
	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		if (entry->m_triggerZone == zone)
		{
			entry->m_hasSnapshot = 1;
			entry->m_snapshotOverlapping = 0;
		}
	}

	for (int i = 0; i < triggerGhost.getNumOverlappingObjects(); ++i)
	{
		const btCollisionObject* other = triggerGhost.getOverlappingObject(i);
		observeOverlap(const_cast<btCollisionObject*>(other), zone, true);
	}
}

void btSensorOverlapTracker::closeRowsForEndpoint(btCollisionObject* endpoint, bool endpointIsObject)
{
	if (!endpoint)
		return;
	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		const bool matches = endpointIsObject
		                          ? (entry->m_object == endpoint)
		                          : (entry->m_triggerZone == endpoint);
		if (matches)
		{
			entry->m_destroyedMask |= endpointIsObject ? 1 : 2;
			// A destroyed endpoint can no longer overlap: the next settlement
			// closes the row with a balanced LEAVE and removes it.
			entry->m_hasSnapshot = 1;
			entry->m_snapshotOverlapping = 0;
		}
	}
}

void btSensorOverlapTracker::notifyObjectDestroyed(btCollisionObject* object)
{
	closeRowsForEndpoint(object, true);
}

void btSensorOverlapTracker::notifyTriggerZoneDestroyed(btCollisionObject* triggerZone)
{
	closeRowsForEndpoint(triggerZone, false);
}

int btSensorOverlapTracker::settleStep()
{
	++m_stepIndex;

	m_orderedEventQueue.resizeNoInitialize(0);
	m_orderedEventQueue.reserve(m_table.size());

	btAlignedObjectArray<btSensorOverlapEvent> leavePhase;
	leavePhase.reserve(m_table.size());

	struct RemovedRow
	{
		btSensorOverlapPairKey m_key;
		btSensorOverlapTableEntry* m_entry;
	};
	btAlignedObjectArray<RemovedRow> removedRows;
	removedRows.reserve(8);

	for (int i = 0; i < m_table.size(); ++i)
	{
		btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);

		const int rawEnterCount = entry->m_stepEnterNotifications;
		const int rawLeaveCount = entry->m_stepLeaveNotifications;
		const bool hasSnapshot = entry->m_hasSnapshot != 0;
		const bool snapshotOverlapping = entry->m_snapshotOverlapping != 0;
		const bool wasActive = entry->m_enterCount > 0;
		const bool endpointDestroyed = entry->m_destroyedMask != 0;
		const bool zoneEnabled = entry->m_zoneEnabled != 0;

		// Replace the staged raw queue with the normalized per-row result.
		entry->m_eventQueue.resizeNoInitialize(0);

		if (!endpointDestroyed && !zoneEnabled)
		{
			// Disabled zone: preserve the overlap row and its count, report
			// no events; staging is dropped and reconciliation resumes on
			// re-enable.
			entry->m_lastMergedEnterCount = rawEnterCount;
			entry->m_lastStepIndex = m_stepIndex;
			resetStepStaging(entry);
			continue;
		}

		// Decide the authoritative target state for this step. Snapshot
		// observations win; otherwise the coalesced edge ledger is used with
		// the canonical enter-before-leave ordering.
		bool targetActive;
		if (endpointDestroyed)
		{
			targetActive = false;
		}
		else if (hasSnapshot)
		{
			targetActive = snapshotOverlapping;
		}
		else
		{
			int balancedCount = entry->m_enterCount + rawEnterCount - rawLeaveCount;
			if (balancedCount < 0)
			{
				// Unreachable for correctly ordered/coalesced accounting;
				// clamp defensively so a bad input sequence can never produce
				// a negative table count.
				balancedCount = 0;
			}
			targetActive = balancedCount > 0;
		}

		if (!wasActive && targetActive)
		{
			// Activation: all same-frame raw ENTERs for this pair merge into
			// the single ENTER event.
			btSensorOverlapEvent event = makeSettledEvent(BT_SENSOR_OVERLAP_ENTER, entry, m_stepIndex);
			event.m_mergedEnterCount = m_mergeSameFrameEnters ? (rawEnterCount > 0 ? rawEnterCount : 1) : 1;
			event.m_enterCountAfter = 1;

			entry->m_enterCount = 1;
			entry->m_totalEnterEvents += 1;
			entry->m_lastMergedEnterCount = event.m_mergedEnterCount;
			entry->m_lastStepIndex = m_stepIndex;

			entry->m_eventQueue.push_back(event);
			m_orderedEventQueue.push_back(event);
		}
		else if (wasActive && !targetActive)
		{
			// Deactivation: exactly one LEAVE for the pair.
			btSensorOverlapEvent event = makeSettledEvent(BT_SENSOR_OVERLAP_LEAVE, entry, m_stepIndex);
			event.m_mergedEnterCount = rawEnterCount;
			event.m_enterCountAfter = 0;

			entry->m_enterCount = 0;
			entry->m_totalLeaveEvents += 1;
			entry->m_lastMergedEnterCount = rawEnterCount;
			entry->m_lastStepIndex = m_stepIndex;

			entry->m_eventQueue.push_back(event);
			leavePhase.push_back(event);
		}
		else
		{
			// State unchanged: duplicate enters and same-frame enter+leave
			// churn are coalesced/absorbed without dispatching events.
			entry->m_lastMergedEnterCount = rawEnterCount;
			entry->m_lastStepIndex = m_stepIndex;
		}

		resetStepStaging(entry);

		if (endpointDestroyed)
		{
			RemovedRow removed;
			removed.m_key = btSensorOverlapPairKey(entry->m_object, entry->m_triggerZone);
			removed.m_entry = entry;
			removedRows.push_back(removed);
		}
	}

	// Global ordering guarantee: the complete ENTER phase is emitted before
	// the complete LEAVE phase. Phase order follows deterministic table order.
	for (int i = 0; i < leavePhase.size(); ++i)
	{
		m_orderedEventQueue.push_back(leavePhase[i]);
	}

	for (int i = 0; i < m_orderedEventQueue.size(); ++i)
	{
		m_orderedEventQueue[i].m_sequence = i;
	}

	// Mirror the finalized ordered events back into their per-row queues so
	// the table's event queues carry the same sequence numbers.
	for (int i = 0; i < m_orderedEventQueue.size(); ++i)
	{
		const btSensorOverlapEvent& ordered = m_orderedEventQueue[i];
		btSensorOverlapTableEntry* entry = findTableEntry(ordered.m_object, ordered.m_triggerZone);
		if (entry)
		{
			entry->m_eventQueue.resizeNoInitialize(0);
			entry->m_eventQueue.push_back(ordered);
		}
	}

	// Mandatory balance check after every settlement.
	validateBalance(&m_lastBalanceReport);

	// Drop rows whose endpoint was destroyed (after the balance check).
	for (int i = 0; i < removedRows.size(); ++i)
	{
		m_table.remove(removedRows[i].m_key);
		delete removedRows[i].m_entry;
	}

	return m_orderedEventQueue.size();
}

bool btSensorOverlapTracker::validateBalance(btSensorBalanceReport* report) const
{
	btSensorBalanceReport local;

	for (int i = 0; i < m_table.size(); ++i)
	{
		const btSensorOverlapTableEntry* entry = *m_table.getAtIndex(i);
		local.m_tableRows++;
		local.m_totalEnterCount += entry->m_enterCount;
		local.m_totalDispatchedEnters += entry->m_totalEnterEvents;
		local.m_totalDispatchedLeaves += entry->m_totalLeaveEvents;

		if (entry->m_enterCount > 0)
		{
			local.m_activeRows++;
		}

		bool rowViolation = false;
		if (entry->m_enterCount < 0)
		{
			local.m_negativeCountRows++;
			rowViolation = true;
		}

		const int ledgerBalance = entry->m_totalEnterEvents - entry->m_totalLeaveEvents;
		if (entry->m_enterCount != ledgerBalance)
		{
			local.m_ledgerMismatchRows++;
			rowViolation = true;
		}

		if (rowViolation)
		{
			local.m_balanced = false;
			local.m_violatingPairs.push_back(btSensorOverlapPairKey(entry->m_object, entry->m_triggerZone));
		}
	}

	if (local.m_totalEnterCount != local.m_totalDispatchedEnters - local.m_totalDispatchedLeaves)
	{
		local.m_balanced = false;
	}

	if (report)
	{
		*report = local;
	}
	return local.m_balanced;
}

void btSensorOverlapTracker::dispatchEvents(btSensorOverlapEventListener* listener) const
{
	if (!listener)
		return;
	for (int i = 0; i < m_orderedEventQueue.size(); ++i)
	{
		listener->onSensorOverlapEvent(m_orderedEventQueue[i]);
	}
}

int btSensorOverlapTracker::getTableSize() const
{
	return m_table.size();
}

const btSensorOverlapTableEntry* btSensorOverlapTracker::getTableEntry(int index) const
{
	if (index < 0 || index >= m_table.size())
		return 0;
	return *m_table.getAtIndex(index);
}

btSensorOverlapTableEntry* btSensorOverlapTracker::findTableEntry(btCollisionObject* object,
                                                                 btCollisionObject* triggerZone)
{
	btSensorOverlapPairKey key(object, triggerZone);
	btSensorOverlapTableEntry** found = m_table.find(key);
	return found ? *found : 0;
}

const btSensorOverlapTableEntry* btSensorOverlapTracker::findTableEntry(btCollisionObject* object,
                                                                        btCollisionObject* triggerZone) const
{
	btSensorOverlapPairKey key(object, triggerZone);
	const btSensorOverlapTableEntry* const* found = m_table.find(key);
	return found ? *found : 0;
}

btSensorOverlapGhostPairCallback::btSensorOverlapGhostPairCallback(btSensorOverlapTracker* tracker)
	: m_tracker(tracker)
{
}

btSensorOverlapGhostPairCallback::~btSensorOverlapGhostPairCallback()
{
}

btBroadphasePair* btSensorOverlapGhostPairCallback::addOverlappingPair(btBroadphaseProxy* proxy0,
                                                                       btBroadphaseProxy* proxy1)
{
	// Preserve the standard ghost overlap-list bookkeeping first.
	btBroadphasePair* result = btGhostPairCallback::addOverlappingPair(proxy0, proxy1);

	if (m_tracker && proxy0 && proxy1)
	{
		btCollisionObject* colObj0 = static_cast<btCollisionObject*>(proxy0->m_clientObject);
		btCollisionObject* colObj1 = static_cast<btCollisionObject*>(proxy1->m_clientObject);
		if (m_tracker->isTriggerZoneRegistered(colObj0))
		{
			m_tracker->notifyOverlapEnter(colObj1, colObj0);
		}
		if (m_tracker->isTriggerZoneRegistered(colObj1))
		{
			m_tracker->notifyOverlapEnter(colObj0, colObj1);
		}
	}
	return result;
}

void* btSensorOverlapGhostPairCallback::removeOverlappingPair(btBroadphaseProxy* proxy0,
                                                              btBroadphaseProxy* proxy1,
                                                              btDispatcher* dispatcher)
{
	// Preserve the standard ghost overlap-list bookkeeping first.
	void* result = btGhostPairCallback::removeOverlappingPair(proxy0, proxy1, dispatcher);

	if (m_tracker && proxy0 && proxy1)
	{
		btCollisionObject* colObj0 = static_cast<btCollisionObject*>(proxy0->m_clientObject);
		btCollisionObject* colObj1 = static_cast<btCollisionObject*>(proxy1->m_clientObject);
		if (m_tracker->isTriggerZoneRegistered(colObj0))
		{
			m_tracker->notifyOverlapLeave(colObj1, colObj0);
		}
		if (m_tracker->isTriggerZoneRegistered(colObj1))
		{
			m_tracker->notifyOverlapLeave(colObj0, colObj1);
		}
	}
	return result;
}

void btSensorOverlapGhostPairCallback::removeOverlappingPairsContainingProxy(btBroadphaseProxy* proxy0,
                                                                            btDispatcher* /*dispatcher*/)
{
	if (!m_tracker || !proxy0)
		return;
	btCollisionObject* clientObject = static_cast<btCollisionObject*>(proxy0->m_clientObject);
	if (m_tracker->isTriggerZoneRegistered(clientObject))
	{
		m_tracker->notifyTriggerZoneDestroyed(clientObject);
	}
	else
	{
		m_tracker->notifyObjectDestroyed(clientObject);
	}
}
