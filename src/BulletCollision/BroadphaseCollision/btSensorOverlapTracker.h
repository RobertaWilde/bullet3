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

#ifndef BT_SENSOR_OVERLAP_TRACKER_H
#define BT_SENSOR_OVERLAP_TRACKER_H

#include <stdint.h>

#include "LinearMath/btAlignedObjectArray.h"
#include "LinearMath/btHashMap.h"
#include "BulletCollision/CollisionDispatch/btGhostObject.h"

class btCollisionObject;
class btGhostObject;
class btBroadphaseProxy;
class btDispatcher;

/// Sensor overlap transition kind.
enum btSensorOverlapEventType
{
	BT_SENSOR_OVERLAP_ENTER = 0,
	BT_SENSOR_OVERLAP_LEAVE = 1,
	BT_SENSOR_OVERLAP_EVENT_KIND_COUNT
};

/// One normalized sensor overlap event.
///
/// Events are never dispatched while raw broadphase callbacks are still
/// arriving: the tracker stages them per step and only exposes the settled,
/// ordered queue after btSensorOverlapTracker::settleStep().
struct btSensorOverlapEvent
{
	btSensorOverlapEventType m_type;
	btCollisionObject* m_object;        ///< the moving body/character (物体)
	btCollisionObject* m_triggerZone;   ///< the sensor/trigger zone (触发区)
	int m_stepIndex;                     ///< settlement step that produced the event
	int m_sequence;                      ///< global order inside the settled queue
	int m_mergedEnterCount;              ///< raw ENTER notifications coalesced into this event
	int m_enterCountAfter;               ///< table enter-count of the row after applying the event

	btSensorOverlapEvent()
		: m_type(BT_SENSOR_OVERLAP_ENTER),
		  m_object(0),
		  m_triggerZone(0),
		  m_stepIndex(0),
		  m_sequence(-1),
		  m_mergedEnterCount(1),
		  m_enterCountAfter(0)
	{
	}
};

/// Identity of one row of the overlap table: (object, trigger zone).
struct btSensorOverlapPairKey
{
	btCollisionObject* m_object;
	btCollisionObject* m_triggerZone;

	btSensorOverlapPairKey()
		: m_object(0),
		  m_triggerZone(0)
	{
	}

	btSensorOverlapPairKey(btCollisionObject* object, btCollisionObject* triggerZone)
		: m_object(object),
		  m_triggerZone(triggerZone)
	{
	}

	bool equals(const btSensorOverlapPairKey& other) const
	{
		return m_object == other.m_object && m_triggerZone == other.m_triggerZone;
	}

	unsigned int getHash() const
	{
		unsigned int key = (unsigned int)(uintptr_t)m_object;
		unsigned int zone = (unsigned int)(uintptr_t)m_triggerZone;
		// Thomas Wang's 32 bit mix, combined for the two pointers.
		key += ~(key << 15);
		key ^= (key >> 10);
		key += (key << 3);
		key ^= (key >> 6);
		key += ~(key << 11);
		key ^= (key >> 16);
		zone += ~(zone << 15);
		zone ^= (zone >> 10);
		zone += (zone << 3);
		zone ^= (zone >> 6);
		zone += ~(zone << 11);
		zone ^= (zone >> 16);
		return key ^ (zone + 0x9e3779b9u + (key << 6) + (key >> 2));
	}
};

/// One row of the required "object - trigger zone - enter count - event queue"
/// table. The row owns its per-pair event queue.
struct btSensorOverlapTableEntry
{
	btCollisionObject* m_object;              ///< 物体
	btCollisionObject* m_triggerZone;         ///< 触发区

	int m_enterCount;                         ///< 进入计数: balanced active enter tokens, always >= 0 after settlement
	int m_totalEnterEvents;                   ///< cumulative normalized ENTER events (balance credit)
	int m_totalLeaveEvents;                   ///< cumulative normalized LEAVE events (balance debit)

	int m_stepEnterNotifications;             ///< raw ENTER notifications received in the current step (pre-merge)
	int m_stepLeaveNotifications;             ///< raw LEAVE notifications received in the current step
	int m_hasSnapshot;                        ///< an authoritative overlap snapshot was fed for this row this step
	int m_snapshotOverlapping;                ///< snapshot result for this step
	int m_zoneEnabled;                        ///< trigger zone enabled for event reporting
	int m_destroyedMask;                      ///< bit 1: object endpoint destroyed; bit 2: zone endpoint destroyed
	int m_lastMergedEnterCount;               ///< number of raw enters merged in the last settlement
	int m_lastStepIndex;                      ///< step that last settled this row

	/// Per-pair event queue. During ingestion it stages raw notifications;
	/// after settlement it contains the normalized event(s) of the step.
	btAlignedObjectArray<btSensorOverlapEvent> m_eventQueue;

	btSensorOverlapTableEntry()
		: m_object(0),
		  m_triggerZone(0),
		  m_enterCount(0),
		  m_totalEnterEvents(0),
		  m_totalLeaveEvents(0),
		  m_stepEnterNotifications(0),
		  m_stepLeaveNotifications(0),
		  m_hasSnapshot(0),
		  m_snapshotOverlapping(0),
		  m_zoneEnabled(1),
		  m_destroyedMask(0),
		  m_lastMergedEnterCount(0),
		  m_lastStepIndex(0)
	{
	}
};

/// Result of the post-settlement balance check.
struct btSensorBalanceReport
{
	int m_tableRows;                 ///< total rows in the table
	int m_activeRows;                ///< rows with m_enterCount > 0
	int m_negativeCountRows;         ///< rows with m_enterCount < 0
	int m_ledgerMismatchRows;        ///< rows where enterCount != totalEnter - totalLeave
	int m_zeroCountWithEventsRows;   ///< rows whose count is 0 but cumulative ledger disagrees
	int m_totalEnterCount;           ///< sum of all row enter counts
	int m_totalDispatchedEnters;    ///< sum of cumulative ENTER events
	int m_totalDispatchedLeaves;     ///< sum of cumulative LEAVE events
	bool m_balanced;                 ///< true iff every row is non-negative and ledger-balanced

	btAlignedObjectArray<btSensorOverlapPairKey> m_violatingPairs;

	btSensorBalanceReport()
		: m_tableRows(0),
		  m_activeRows(0),
		  m_negativeCountRows(0),
		  m_ledgerMismatchRows(0),
		  m_zeroCountWithEventsRows(0),
		  m_totalEnterCount(0),
		  m_totalDispatchedEnters(0),
		  m_totalDispatchedLeaves(0),
		  m_balanced(true)
	{
	}
};

/// Listener receives the settled events in guaranteed dispatch order.
class btSensorOverlapEventListener
{
public:
	virtual ~btSensorOverlapEventListener()
	{
	}

	virtual void onSensorOverlapEvent(const btSensorOverlapEvent& event) = 0;
};

/// btSensorOverlapTracker makes sensor/trigger overlap events deterministic
/// and self-balancing.
///
/// The problem it solves: broadphase/ghost pair callbacks report add/remove
/// overlap pairs in an order that depends on pair-cache iteration, so for a
/// character standing on several trigger zones (or entering and leaving a zone
/// inside one frame) a naive enter++/leave-- counter can be decremented
/// without a matching increment and go negative, and game logic observes
/// LEAVE before ENTER.
///
/// Contract:
///  - Raw notifications are staged per step; they never mutate dispatched
///    state directly.
///  - settleStep() reconciles the staged notifications (and optional
///    authoritative overlap snapshots) against the previously settled table.
///  - The settled queue is globally ordered: every ENTER precedes every
///    LEAVE; repeated ENTER notifications for the same (object, zone) within
///    one step are merged into a single ENTER.
///  - Same-step enter+leave churn that nets to no state change is coalesced
///    away, so the table count can never go negative.
///  - validateBalance() runs after every settlement and checks every row:
///    m_enterCount >= 0 and m_enterCount == totalEnterEvents - totalLeaveEvents.
class btSensorOverlapTracker
{
public:
	btSensorOverlapTracker();
	virtual ~btSensorOverlapTracker();

	// ---- trigger zone registration / enable state ----

	/// Register a trigger zone (usually a btGhostObject sensor). Rows are only
	/// created for pairs whose zone is registered.
	void registerTriggerZone(btCollisionObject* triggerZone, bool enabled = true);

	/// Remove a zone registration so the ghost callback no longer forwards
	/// events for it. Existing table rows are retained and stay balanced;
	/// use notifyTriggerZoneDestroyed() when the zone object is destroyed.
	void unregisterTriggerZone(btCollisionObject* triggerZone);

	/// Enable/disable a zone for event reporting. While disabled, overlapping
	/// rows and their enter counts are preserved and no ENTER/LEAVE is emitted;
	/// the overlap is still reconciled when the zone is re-enabled.
	void setTriggerZoneEnabled(btCollisionObject* triggerZone, bool enabled);

	bool isTriggerZoneRegistered(btCollisionObject* triggerZone) const;

	bool isTriggerZoneEnabled(btCollisionObject* triggerZone) const;

	// ---- per-step lifecycle ----

	/// Reset per-step staging. Call before the physics step that generates
	/// callbacks. settleStep() also consumes and resets staging, so calling
	/// beginStep() explicitly is optional but recommended.
	void beginStep();

	/// Reconcile all staged notifications/snapshots, build the ordered event
	/// queue and run the balance check. Returns the number of settled events.
	int settleStep();

	/// Dispatch the last settled queue to a listener in guaranteed order
	/// (all ENTERs first, then all LEAVEs).
	void dispatchEvents(btSensorOverlapEventListener* listener) const;

	/// The ordered queue produced by the last settleStep().
	const btAlignedObjectArray<btSensorOverlapEvent>& getEventQueue() const
	{
		return m_orderedEventQueue;
	}

	int getStepIndex() const
	{
		return m_stepIndex;
	}

	// ---- raw edge ingestion (forwarded from the broadphase pair callback) ----

	void notifyOverlapEnter(btCollisionObject* object, btCollisionObject* triggerZone);

	void notifyOverlapLeave(btCollisionObject* object, btCollisionObject* triggerZone);

	// ---- authoritative snapshot ingestion ----

	/// Report that (object, triggerZone) is currently overlapping (or not).
	/// Snapshot observations take precedence over raw edge counts during
	/// settlement and heal duplicated/lost/reordered callbacks.
	void observeOverlap(btCollisionObject* object, btCollisionObject* triggerZone, bool overlapping = true);

	/// Feed the complete current overlap set of a btGhostObject trigger zone
	/// (its getOverlappingObjects() list). Rows of this zone that are absent
	/// from the ghost list are marked as not overlapping for this step.
	void syncGhostOverlaps(const btGhostObject& triggerGhost);

	// ---- instant destruction / teardown ----

	/// Close every row involving an object that is being destroyed instantly.
	/// Active rows get a balanced LEAVE and are removed from the table;
	/// pending staging is discarded. Safe to call with the (possibly freed)
	/// pointer value: the key is only compared by address.
	void notifyObjectDestroyed(btCollisionObject* object);

	/// Close every row involving a trigger zone that is being destroyed.
	void notifyTriggerZoneDestroyed(btCollisionObject* triggerZone);

	// ---- required table inspection ----

	int getTableSize() const;

	const btSensorOverlapTableEntry* getTableEntry(int index) const;

	btSensorOverlapTableEntry* findTableEntry(btCollisionObject* object, btCollisionObject* triggerZone);

	const btSensorOverlapTableEntry* findTableEntry(btCollisionObject* object, btCollisionObject* triggerZone) const;

	/// The raw table (object - trigger zone - enter count - event queue).
	btHashMap<btSensorOverlapPairKey, btSensorOverlapTableEntry*>& getTable()
	{
		return m_table;
	}

	const btHashMap<btSensorOverlapPairKey, btSensorOverlapTableEntry*>& getTable() const
	{
		return m_table;
	}

	// ---- balance validation (automatically invoked by settleStep) ----

	bool validateBalance(btSensorBalanceReport* report = 0) const;

	const btSensorBalanceReport& getLastBalanceReport() const
	{
		return m_lastBalanceReport;
	}

	bool isBalanceValid() const
	{
		return m_lastBalanceReport.m_balanced;
	}

	/// When true (default), repeated ENTER notifications for the same pair in
	/// one step are merged into a single ENTER event.
	void setMergeSameFrameEnters(bool merge)
	{
		m_mergeSameFrameEnters = merge;
	}

	bool getMergeSameFrameEnters() const
	{
		return m_mergeSameFrameEnters;
	}

private:
	btSensorOverlapTableEntry* getOrCreateEntry(btCollisionObject* object, btCollisionObject* triggerZone);

	void resetStepStaging(btSensorOverlapTableEntry* entry);

	void closeRowsForEndpoint(btCollisionObject* endpoint, bool objectIsZone);

	btHashMap<btHashPtr, int> m_zoneRegistry;
	btHashMap<btSensorOverlapPairKey, btSensorOverlapTableEntry*> m_table;
	btAlignedObjectArray<btSensorOverlapEvent> m_orderedEventQueue;
	btSensorBalanceReport m_lastBalanceReport;

	int m_stepIndex;
	bool m_mergeSameFrameEnters;
};

/// btSensorOverlapGhostPairCallback forwards Bullet broadphase pair add/remove
/// notifications to a btSensorOverlapTracker while preserving the standard
/// btGhostObject overlap-list maintenance.
///
/// Install it on the broadphase pair cache exactly like btGhostPairCallback:
/// \code
/// tracker.registerTriggerZone(ghostZone);
/// btSensorOverlapGhostPairCallback* cb = new btSensorOverlapGhostPairCallback(&tracker);
/// world->getBroadphase()->getOverlappingPairCache()->setInternalGhostPairCallback(cb);
/// \endcode
class btSensorOverlapGhostPairCallback : public btGhostPairCallback
{
public:
	explicit btSensorOverlapGhostPairCallback(btSensorOverlapTracker* tracker);

	virtual ~btSensorOverlapGhostPairCallback();

	virtual btBroadphasePair* addOverlappingPair(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1);

	virtual void* removeOverlappingPair(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1, btDispatcher* dispatcher);

	virtual void removeOverlappingPairsContainingProxy(btBroadphaseProxy* proxy0, btDispatcher* dispatcher);

private:
	btSensorOverlapTracker* m_tracker;
};

#endif  //BT_SENSOR_OVERLAP_TRACKER_H
