/*
 * Bullet Continuous Collision Detection and Physics Library
 * Copyright (c) 2003-2006 Erwin Coumans  https://bulletphysics.org
 *
 * This software is provided 'as-is', without any express or implied warranty.
 * In no event will the authors be held liable for any damages arising from the use of this software.
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it freely,
 * subject to the following restrictions:
 *
 * 1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 */

#ifndef BT_CLOTH_STABILITY_SOLVER_H
#define BT_CLOTH_STABILITY_SOLVER_H

#include "LinearMath/btAlignedObjectArray.h"
#include "LinearMath/btVector3.h"

class btSoftBody;

struct btClothStabilitySettings
{
	btScalar m_stiffnessScale;
	btScalar m_sor;
	btScalar m_overlongRatio;
	btScalar m_maxCorrectionRestRatio;
	btScalar m_maxCorrectionLengthRatio;
	btScalar m_windJumpThreshold;
	btScalar m_residualEpsilon;
	unsigned int m_seed;
	int m_shuffleGroupOrder;
	int m_shuffleConstraintOrder;

	btClothStabilitySettings();
};

enum btClothConstraintRowFlag
{
	BT_CLOTH_ROW_FIXED_PARTICLE = 1 << 0,
	BT_CLOTH_ROW_FIXED_CONSTRAINT = 1 << 1,
	BT_CLOTH_ROW_CYCLE = 1 << 2,
	BT_CLOTH_ROW_OVERLONG = 1 << 3,
	BT_CLOTH_ROW_COMPRESSED = 1 << 4
};

struct btClothConstraintRow
{
	int m_particleIndex;
	int m_constraintIndex;
	int m_group;
	btScalar m_residualError;
	unsigned int m_flags;

	btClothConstraintRow()
		: m_particleIndex(-1),
		  m_constraintIndex(-1),
		  m_group(-1),
		  m_residualError(0),
		  m_flags(0)
	{
	}
};

struct btClothGroupStatistics
{
	int m_group;
	int m_constraintCount;
	int m_fixedEndpointCount;
	int m_overlongConstraintCount;
	btScalar m_maxResidual;
	btScalar m_rmsResidual;
	btScalar m_elasticEnergy;

	btClothGroupStatistics()
		: m_group(-1),
		  m_constraintCount(0),
		  m_fixedEndpointCount(0),
		  m_overlongConstraintCount(0),
		  m_maxResidual(0),
		  m_rmsResidual(0),
		  m_elasticEnergy(0)
	{
	}
};

struct btClothIterationStatistics
{
	int m_iteration;
	int m_groupCount;
	int m_tableRowCount;
	int m_overlongConstraintCount;
	btScalar m_maxResidual;
	btScalar m_meanResidual;
	btScalar m_rmsResidual;
	btScalar m_kineticEnergy;
	btScalar m_elasticEnergy;
	btScalar m_totalEnergy;
	btScalar m_energyDelta;
	btScalar m_elapsedMs;
	btAlignedObjectArray<btClothGroupStatistics> m_groups;

	btClothIterationStatistics()
		: m_iteration(-1),
		  m_groupCount(0),
		  m_tableRowCount(0),
		  m_overlongConstraintCount(0),
		  m_maxResidual(0),
		  m_meanResidual(0),
		  m_rmsResidual(0),
		  m_kineticEnergy(0),
		  m_elasticEnergy(0),
		  m_totalEnergy(0),
		  m_energyDelta(0),
		  m_elapsedMs(0)
	{
	}
};

struct btClothWindEvent
{
	int m_frame;
	btVector3 m_previousWind;
	btVector3 m_currentWind;
	btScalar m_speedDelta;

	btClothWindEvent()
		: m_frame(-1),
		  m_previousWind(0, 0, 0),
		  m_currentWind(0, 0, 0),
		  m_speedDelta(0)
	{
	}
};

struct btClothStepStatistics
{
	int m_frame;
	int m_iterationCount;
	int m_particleCount;
	int m_constraintCount;
	int m_groupCount;
	int m_fixedParticleCount;
	int m_cycleClosureCount;
	int m_degenerateConstraintCount;
	int m_overlongConstraintCount;
	int m_windSuddenChange;
	btScalar m_initialMaxResidual;
	btScalar m_finalMaxResidual;
	btScalar m_residualReduction;
	btScalar m_kineticEnergy;
	btScalar m_elasticEnergy;
	btScalar m_totalEnergy;
	btAlignedObjectArray<btClothIterationStatistics> m_iterations;
	btAlignedObjectArray<btClothWindEvent> m_windEvents;

	btClothStepStatistics()
		: m_frame(0),
		  m_iterationCount(0),
		  m_particleCount(0),
		  m_constraintCount(0),
		  m_groupCount(0),
		  m_fixedParticleCount(0),
		  m_cycleClosureCount(0),
		  m_degenerateConstraintCount(0),
		  m_overlongConstraintCount(0),
		  m_windSuddenChange(0),
		  m_initialMaxResidual(0),
		  m_finalMaxResidual(0),
		  m_residualReduction(0),
		  m_kineticEnergy(0),
		  m_elasticEnergy(0),
		  m_totalEnergy(0)
	{
	}
};

class btClothStabilitySolver
{
public:
	btClothStabilitySolver();
	virtual ~btClothStabilitySolver();

	void setSettings(const btClothStabilitySettings& settings);
	const btClothStabilitySettings& getSettings() const;

	void resetDiagnostics();
	void syncTopology(const btSoftBody& body);
	void beginStep(btSoftBody& body);
	void solveIteration(btSoftBody& body, btScalar stiffnessScale = btScalar(1.0));
	void finalizeStep(btSoftBody& body);

	const btAlignedObjectArray<btClothConstraintRow>& getTable() const;
	const btClothStepStatistics& getStepStatistics() const;
	int getGroupCount() const;
	int getCycleClosureCount() const;
	int getFixedParticleCount() const;

	static btScalar computeKineticEnergy(const btSoftBody& body);
	static btScalar computeElasticEnergy(const btSoftBody& body,
										 const btAlignedObjectArray<btScalar>* residuals = 0);

private:
	struct RandomGenerator
	{
		unsigned int m_state;

		explicit RandomGenerator(unsigned int seed = 243703u) : m_state(seed)
		{
		}

		unsigned int nextU32()
		{
			m_state = m_state * 1664525u + 1013904223u;
			return m_state;
		}

		int nextInt(int range)
		{
			if (range <= 0)
				return 0;
			return static_cast<int>(nextU32() % static_cast<unsigned int>(range));
		}

		void shuffleRange(int* values, int count)
		{
			for (int i = count - 1; i > 0; --i)
			{
				const int j = nextInt(i + 1);
				const int temporary = values[i];
				values[i] = values[j];
				values[j] = temporary;
			}
		}

		void shuffleArray(btAlignedObjectArray<int>& values)
		{
			if (values.size() > 1)
				shuffleRange(&values[0], values.size());
		}
	};

	void syncTopologyIfNeeded(const btSoftBody& body);
	void buildGroups(const btSoftBody& body);
	void observeWind(btSoftBody& body);
	btScalar measureInitialResidual(const btSoftBody& body) const;
	void collectIterationStatistics(const btSoftBody& body,
									int iterationIndex,
									btScalar elapsedMs,
									btClothIterationStatistics& statistics);
	void updateStepSummary(const btClothIterationStatistics& lastStatistics);

	btClothStabilitySettings m_settings;
	btAlignedObjectArray<btClothConstraintRow> m_table;
	btAlignedObjectArray<int> m_linkParticleA;
	btAlignedObjectArray<int> m_linkParticleB;
	btAlignedObjectArray<unsigned int> m_cycleFlags;
	btAlignedObjectArray<int> m_groupOfConstraint;
	btAlignedObjectArray<int> m_groupMembers;
	btAlignedObjectArray<int> m_groupOffset;
	btAlignedObjectArray<int> m_groupOrder;
	btAlignedObjectArray<int> m_groupPermutation;
	btAlignedObjectArray<int> m_nodeLinkOffset;
	btAlignedObjectArray<int> m_nodeLinkIndices;

	btClothStepStatistics m_step;
	RandomGenerator m_random;
	btVector3 m_lastWind;
	unsigned int m_topologySignature;
	int m_topologyNodeCount;
	int m_topologyLinkCount;
	int m_frame;
	int m_groupCount;
	int m_cycleClosureCount;
	int m_degenerateConstraintCount;
	int m_fixedParticleCount;
	btScalar m_previousTotalEnergy;
	bool m_hasLastWind;
	bool m_stepActive;
};

#endif
