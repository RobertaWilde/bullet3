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

#include "btClothStabilitySolver.h"

#include "btSoftBody.h"
#include "LinearMath/btQuickprof.h"
#include "LinearMath/btScalar.h"

#include <chrono>
#include <cstddef>

btClothStabilitySettings::btClothStabilitySettings()
	: m_stiffnessScale(btScalar(1.0)),
	  m_sor(btScalar(1.0)),
	  m_overlongRatio(btScalar(3.0)),
	  m_maxCorrectionRestRatio(btScalar(64.0)),
	  m_maxCorrectionLengthRatio(btScalar(0.5)),
	  m_windJumpThreshold(btScalar(5.0)),
	  m_residualEpsilon(SIMD_EPSILON),
	  m_seed(243703u),
	  m_shuffleGroupOrder(1),
	  m_shuffleConstraintOrder(1)
{
}

namespace
{
unsigned int clothHashCombine(unsigned int hash, int value)
{
	unsigned int mixed = static_cast<unsigned int>(value) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
	hash ^= mixed;
	return hash;
}

int clothFindRoot(btAlignedObjectArray<int>& parent, int node)
{
	int root = node;
	while (parent[root] != root)
		root = parent[root];
	while (parent[node] != node)
	{
		const int next = parent[node];
		parent[node] = root;
		node = next;
	}
	return root;
}

btScalar clothLinkResidual(const btSoftBody::Link& link, const btVector3& delta, btScalar& lengthOut)
{
	lengthOut = btSqrt(delta.length2());
	btScalar restLength = link.m_rl;
	if (restLength <= SIMD_EPSILON)
		restLength = btSqrt(link.m_c1);
	return lengthOut - restLength;
}

btScalar clothMaterialStiffness(const btSoftBody::Link& link)
{
	btScalar stiffness = link.m_material ? link.m_material->m_kLST : btScalar(1.0);
	return btClamped(stiffness, btScalar(0.0), btScalar(1.0));
}
}  // namespace

btClothStabilitySolver::btClothStabilitySolver()
	: m_settings(),
	  m_random(m_settings.m_seed),
	  m_lastWind(0, 0, 0),
	  m_topologySignature(0),
	  m_topologyNodeCount(-1),
	  m_topologyLinkCount(-1),
	  m_frame(0),
	  m_groupCount(0),
	  m_cycleClosureCount(0),
	  m_degenerateConstraintCount(0),
	  m_fixedParticleCount(0),
	  m_previousTotalEnergy(0),
	  m_hasLastWind(false),
	  m_stepActive(false)
{
}

btClothStabilitySolver::~btClothStabilitySolver()
{
}

void btClothStabilitySolver::setSettings(const btClothStabilitySettings& settings)
{
	m_settings = settings;
	m_random.m_state = m_settings.m_seed;
}

const btClothStabilitySettings& btClothStabilitySolver::getSettings() const
{
	return m_settings;
}

void btClothStabilitySolver::resetDiagnostics()
{
	m_step = btClothStepStatistics();
	m_stepActive = false;
	m_hasLastWind = false;
	m_lastWind = btVector3(0, 0, 0);
	m_frame = 0;
	m_previousTotalEnergy = 0;
	m_random.m_state = m_settings.m_seed;
}

const btAlignedObjectArray<btClothConstraintRow>& btClothStabilitySolver::getTable() const
{
	return m_table;
}

const btClothStepStatistics& btClothStabilitySolver::getStepStatistics() const
{
	return m_step;
}

int btClothStabilitySolver::getGroupCount() const
{
	return m_groupCount;
}

int btClothStabilitySolver::getCycleClosureCount() const
{
	return m_cycleClosureCount;
}

int btClothStabilitySolver::getFixedParticleCount() const
{
	return m_fixedParticleCount;
}

btScalar btClothStabilitySolver::computeKineticEnergy(const btSoftBody& body)
{
	btScalar energy = 0;
	for (int i = 0; i < body.m_nodes.size(); ++i)
	{
		const btSoftBody::Node& node = body.m_nodes[i];
		if (node.m_im > 0)
		{
			const btScalar mass = btScalar(1.0) / node.m_im;
			energy += btScalar(0.5) * mass * node.m_v.length2();
		}
	}
	return energy;
}

btScalar btClothStabilitySolver::computeElasticEnergy(const btSoftBody& body,
													  const btAlignedObjectArray<btScalar>* residuals)
{
	btScalar energy = 0;
	for (int i = 0; i < body.m_links.size(); ++i)
	{
		const btSoftBody::Link& link = body.m_links[i];
		btScalar residual = 0;
		if (residuals && i < residuals->size())
		{
			residual = (*residuals)[i];
		}
		else
		{
			const btVector3 delta = link.m_n[1]->m_x - link.m_n[0]->m_x;
			btScalar length = 0;
			residual = clothLinkResidual(link, delta, length);
		}
		const btScalar stiffness = clothMaterialStiffness(link);
		energy += btScalar(0.5) * stiffness * residual * residual;
	}
	return energy;
}

void btClothStabilitySolver::syncTopologyIfNeeded(const btSoftBody& body)
{
	const int nodeCount = body.m_nodes.size();
	const int linkCount = body.m_links.size();
	unsigned int signature = 0x12345678u;
	signature = clothHashCombine(signature, nodeCount);
	signature = clothHashCombine(signature, linkCount);
	for (int i = 0; i < linkCount; ++i)
	{
		const btSoftBody::Link& link = body.m_links[i];
		const int nodeA = static_cast<int>(link.m_n[0] - &body.m_nodes[0]);
		const int nodeB = static_cast<int>(link.m_n[1] - &body.m_nodes[0]);
		signature = clothHashCombine(signature, nodeA);
		signature = clothHashCombine(signature, nodeB);
		signature = clothHashCombine(signature, static_cast<int>(reinterpret_cast<std::size_t>(link.m_material) & 0x7fffffff));
	}

	if (nodeCount == m_topologyNodeCount && linkCount == m_topologyLinkCount && signature == m_topologySignature)
		return;

	syncTopology(body);
}

void btClothStabilitySolver::syncTopology(const btSoftBody& body)
{
	BT_PROFILE("btClothStabilitySolver::syncTopology");
	const int nodeCount = body.m_nodes.size();
	const int linkCount = body.m_links.size();

	m_topologyNodeCount = nodeCount;
	m_topologyLinkCount = linkCount;
	m_topologySignature = 0x12345678u;
	m_topologySignature = clothHashCombine(m_topologySignature, nodeCount);
	m_topologySignature = clothHashCombine(m_topologySignature, linkCount);

	m_fixedParticleCount = 0;
	for (int node = 0; node < nodeCount; ++node)
	{
		if (body.m_nodes[node].m_im <= 0)
			++m_fixedParticleCount;
	}

	m_linkParticleA.resize(linkCount);
	m_linkParticleB.resize(linkCount);
	m_cycleFlags.resize(linkCount);
	for (int link = 0; link < linkCount; ++link)
		m_cycleFlags[link] = 0;

	btAlignedObjectArray<int> parent;
	parent.resize(nodeCount);
	for (int node = 0; node < nodeCount; ++node)
		parent[node] = node;

	btAlignedObjectArray<int> degree;
	degree.resize(nodeCount);
	for (int node = 0; node < nodeCount; ++node)
		degree[node] = 0;

	m_cycleClosureCount = 0;
	m_degenerateConstraintCount = 0;

	for (int link = 0; link < linkCount; ++link)
	{
		const btSoftBody::Link& current = body.m_links[link];
		const int nodeA = static_cast<int>(current.m_n[0] - &body.m_nodes[0]);
		const int nodeB = static_cast<int>(current.m_n[1] - &body.m_nodes[0]);
		m_linkParticleA[link] = nodeA;
		m_linkParticleB[link] = nodeB;
		m_topologySignature = clothHashCombine(m_topologySignature, nodeA);
		m_topologySignature = clothHashCombine(m_topologySignature, nodeB);
		m_topologySignature = clothHashCombine(m_topologySignature,
											   static_cast<int>(reinterpret_cast<std::size_t>(current.m_material) & 0x7fffffff));

		if (nodeA == nodeB)
		{
			++m_degenerateConstraintCount;
			continue;
		}

		++degree[nodeA];
		++degree[nodeB];

		const int rootA = clothFindRoot(parent, nodeA);
		const int rootB = clothFindRoot(parent, nodeB);
		if (rootA == rootB)
		{
			++m_cycleClosureCount;
			m_cycleFlags[link] |= BT_CLOTH_ROW_CYCLE;
		}
		else
		{
			parent[rootB] = rootA;
		}
	}

	m_nodeLinkOffset.resize(nodeCount + 1);
	m_nodeLinkOffset[0] = 0;
	for (int node = 0; node < nodeCount; ++node)
		m_nodeLinkOffset[node + 1] = m_nodeLinkOffset[node] + degree[node];

	m_nodeLinkIndices.resize(linkCount * 2);
	btAlignedObjectArray<int> cursor;
	cursor.resize(nodeCount);
	for (int node = 0; node < nodeCount; ++node)
		cursor[node] = m_nodeLinkOffset[node];

	for (int link = 0; link < linkCount; ++link)
	{
		const int nodeA = m_linkParticleA[link];
		const int nodeB = m_linkParticleB[link];
		if (nodeA != nodeB)
		{
			m_nodeLinkIndices[cursor[nodeA]++] = link;
			m_nodeLinkIndices[cursor[nodeB]++] = link;
		}
	}

	m_groupOfConstraint.resize(linkCount);
	for (int link = 0; link < linkCount; ++link)
		m_groupOfConstraint[link] = -1;
	btAlignedObjectArray<int> colorMark;
	colorMark.resize(linkCount);
	for (int group = 0; group < linkCount; ++group)
		colorMark[group] = 0;
	m_groupCount = 0;

	for (int link = 0; link < linkCount; ++link)
	{
		const int stamp = link + 1;
		const int endpoints[2] = {m_linkParticleA[link], m_linkParticleB[link]};
		for (int endpointIndex = 0; endpointIndex < 2; ++endpointIndex)
		{
			const int node = endpoints[endpointIndex];
			if (node < 0 || node >= nodeCount)
				continue;
			for (int index = m_nodeLinkOffset[node]; index < m_nodeLinkOffset[node + 1]; ++index)
			{
				const int adjacent = m_nodeLinkIndices[index];
				const int adjacentGroup = m_groupOfConstraint[adjacent];
				if (adjacentGroup >= 0 && adjacentGroup < linkCount)
					colorMark[adjacentGroup] = stamp;
			}
		}

		int group = 0;
		while (group < linkCount && colorMark[group] == stamp)
			++group;
		m_groupOfConstraint[link] = group;
		m_groupCount = btMax(m_groupCount, group + 1);
	}

	btAlignedObjectArray<int> groupSizes;
	groupSizes.resize(m_groupCount);
	for (int group = 0; group < m_groupCount; ++group)
		groupSizes[group] = 0;
	for (int link = 0; link < linkCount; ++link)
		++groupSizes[m_groupOfConstraint[link]];

	m_groupOffset.resize(m_groupCount + 1);
	m_groupOffset[0] = 0;
	for (int group = 0; group < m_groupCount; ++group)
		m_groupOffset[group + 1] = m_groupOffset[group] + groupSizes[group];

	m_groupMembers.resize(linkCount);
	cursor.resize(m_groupCount);
	for (int group = 0; group < m_groupCount; ++group)
		cursor[group] = m_groupOffset[group];
	for (int link = 0; link < linkCount; ++link)
	{
		const int group = m_groupOfConstraint[link];
		m_groupMembers[cursor[group]++] = link;
	}

	m_groupOrder.resize(m_groupCount);
	for (int group = 0; group < m_groupCount; ++group)
		m_groupOrder[group] = group;
	m_groupPermutation.resize(linkCount);

	m_table.resize(linkCount * 2);
	for (int link = 0; link < linkCount; ++link)
	{
		const int group = m_groupOfConstraint[link];
		m_table[link * 2].m_particleIndex = m_linkParticleA[link];
		m_table[link * 2].m_constraintIndex = link;
		m_table[link * 2].m_group = group;
		m_table[link * 2].m_residualError = 0;
		m_table[link * 2].m_flags = m_cycleFlags[link];

		m_table[link * 2 + 1].m_particleIndex = m_linkParticleB[link];
		m_table[link * 2 + 1].m_constraintIndex = link;
		m_table[link * 2 + 1].m_group = group;
		m_table[link * 2 + 1].m_residualError = 0;
		m_table[link * 2 + 1].m_flags = m_cycleFlags[link];
	}
}

void btClothStabilitySolver::observeWind(btSoftBody& body)
{
	const btVector3 currentWind = body.getWindVelocity();
	if (!m_hasLastWind)
	{
		m_lastWind = btVector3(0, 0, 0);
		m_hasLastWind = true;
	}

	const btVector3 windDelta = currentWind - m_lastWind;
	const btScalar speedDelta = windDelta.length();
	if (speedDelta >= m_settings.m_windJumpThreshold)
	{
		btClothWindEvent event;
		event.m_frame = m_step.m_frame;
		event.m_previousWind = m_lastWind;
		event.m_currentWind = currentWind;
		event.m_speedDelta = speedDelta;
		m_step.m_windEvents.push_back(event);
		m_step.m_windSuddenChange = 1;
	}
	m_lastWind = currentWind;
}

btScalar btClothStabilitySolver::measureInitialResidual(const btSoftBody& body) const
{
	btScalar maximum = 0;
	for (int link = 0; link < body.m_links.size(); ++link)
	{
		const btSoftBody::Link& current = body.m_links[link];
		const btVector3 delta = current.m_n[1]->m_x - current.m_n[0]->m_x;
		btScalar length = 0;
		const btScalar residual = clothLinkResidual(current, delta, length);
		maximum = btMax(maximum, btFabs(residual));
	}
	return maximum;
}

void btClothStabilitySolver::beginStep(btSoftBody& body)
{
	syncTopologyIfNeeded(body);

	m_step = btClothStepStatistics();
	m_step.m_frame = m_frame;
	++m_frame;
	m_step.m_particleCount = body.m_nodes.size();
	m_step.m_constraintCount = body.m_links.size();
	m_step.m_groupCount = m_groupCount;
	m_step.m_fixedParticleCount = m_fixedParticleCount;
	m_step.m_cycleClosureCount = m_cycleClosureCount;
	m_step.m_degenerateConstraintCount = m_degenerateConstraintCount;

	m_random.m_state = m_settings.m_seed ^ static_cast<unsigned int>(m_step.m_frame + 1) * 2654435761u;

	observeWind(body);

	m_previousTotalEnergy = computeKineticEnergy(body) + computeElasticEnergy(body);
	m_step.m_initialMaxResidual = measureInitialResidual(body);
	m_step.m_iterationCount = 0;
	m_stepActive = true;
}

void btClothStabilitySolver::solveIteration(btSoftBody& body, btScalar stiffnessScale)
{
	BT_PROFILE("btClothStabilitySolver::solveIteration");
	if (!m_stepActive)
		beginStep(body);

	const auto startTime = std::chrono::steady_clock::now();
	const int iterationIndex = m_step.m_iterations.size();

	for (int group = 0; group < m_groupCount; ++group)
		m_groupOrder[group] = group;
	if (m_settings.m_shuffleGroupOrder && m_groupCount > 1)
		m_random.shuffleArray(m_groupOrder);

	for (int orderIndex = 0; orderIndex < m_groupCount; ++orderIndex)
	{
		const int group = m_groupOrder[orderIndex];
		const int start = m_groupOffset[group];
		const int end = m_groupOffset[group + 1];
		const int count = end - start;

		if (m_settings.m_shuffleConstraintOrder && count > 1)
		{
			for (int index = start; index < end; ++index)
				m_groupPermutation[index] = m_groupMembers[index];
			m_random.shuffleRange(&m_groupPermutation[start], count);
		}

		for (int localIndex = 0; localIndex < count; ++localIndex)
		{
			const int link = m_settings.m_shuffleConstraintOrder && count > 1
								 ? m_groupPermutation[start + localIndex]
								 : m_groupMembers[start + localIndex];
			btSoftBody::Link& current = body.m_links[link];
			btSoftBody::Node& nodeA = *current.m_n[0];
			btSoftBody::Node& nodeB = *current.m_n[1];

			const btScalar invMassA = nodeA.m_im;
			const btScalar invMassB = nodeB.m_im;
			const btScalar invMassSum = invMassA + invMassB;
			if (invMassSum <= btScalar(0))
				continue;

			const btVector3 delta = nodeB.m_x - nodeA.m_x;
			const btScalar length2 = delta.length2();
			btScalar length = btSqrt(length2);
			btVector3 normal(btScalar(1), 0, 0);
			if (length > SIMD_EPSILON)
				normal = delta / length;
			else
				length = 0;

			btScalar restLength = current.m_rl;
			if (restLength <= SIMD_EPSILON)
				restLength = btSqrt(current.m_c1);
			const btScalar residual = length - restLength;
			const btScalar restScale = restLength > SIMD_EPSILON ? restLength : btScalar(1.0);

			const btScalar materialStiffness = clothMaterialStiffness(current);
			btScalar strength = materialStiffness * m_settings.m_stiffnessScale * m_settings.m_sor * stiffnessScale;
			strength = btClamped(strength, btScalar(0), btScalar(1));

			btScalar correction = residual * strength;
			btScalar maximumCorrection = m_settings.m_maxCorrectionRestRatio * restScale;
			if (residual > 0)
				maximumCorrection = btMin(maximumCorrection, m_settings.m_maxCorrectionLengthRatio * length);
			correction = btClamped(correction, -maximumCorrection, maximumCorrection);

			const btScalar weightA = invMassA / invMassSum;
			const btScalar weightB = invMassB / invMassSum;
			nodeA.m_x += normal * (correction * weightA);
			nodeB.m_x -= normal * (correction * weightB);
		}
	}

	const auto endTime = std::chrono::steady_clock::now();
	const btScalar elapsedMs = static_cast<btScalar>(
		std::chrono::duration<double, std::milli>(endTime - startTime).count());

	btClothIterationStatistics statistics;
	collectIterationStatistics(body, iterationIndex, elapsedMs, statistics);
	m_step.m_iterations.push_back(statistics);
	m_step.m_iterationCount = m_step.m_iterations.size();
	updateStepSummary(m_step.m_iterations[m_step.m_iterations.size() - 1]);
	m_previousTotalEnergy = statistics.m_totalEnergy;
}

void btClothStabilitySolver::collectIterationStatistics(const btSoftBody& body,
													   int iterationIndex,
													   btScalar elapsedMs,
													   btClothIterationStatistics& statistics)
{
	statistics.m_iteration = iterationIndex;
	statistics.m_groupCount = m_groupCount;
	statistics.m_tableRowCount = m_table.size();
	statistics.m_groups.resize(m_groupCount);
	for (int group = 0; group < m_groupCount; ++group)
		statistics.m_groups[group].m_group = group;

	btScalar sumAbsoluteResidual = 0;
	btScalar sumResidualSquared = 0;
	btScalar sumSignedResidual = 0;
	btScalar maximumResidual = 0;
	btScalar elasticEnergy = 0;
	int overlongCount = 0;

	for (int link = 0; link < body.m_links.size(); ++link)
	{
		const btSoftBody::Link& current = body.m_links[link];
		const btSoftBody::Node& nodeA = *current.m_n[0];
		const btSoftBody::Node& nodeB = *current.m_n[1];
		const int group = m_groupOfConstraint[link];
		const btVector3 delta = nodeB.m_x - nodeA.m_x;
		btScalar length = 0;
		const btScalar residual = clothLinkResidual(current, delta, length);
		const btScalar absoluteResidual = btFabs(residual);
		const btScalar restLength = current.m_rl > SIMD_EPSILON ? current.m_rl : btSqrt(current.m_c1);
		const bool overlong = restLength > SIMD_EPSILON &&
							  length >= m_settings.m_overlongRatio * restLength;
		const bool fixedA = nodeA.m_im <= 0;
		const bool fixedB = nodeB.m_im <= 0;
		const bool fixedConstraint = fixedA && fixedB;

		unsigned int baseFlags = m_cycleFlags[link];
		if (overlong)
		{
			baseFlags |= BT_CLOTH_ROW_OVERLONG;
			++overlongCount;
		}
		if (residual < -m_settings.m_residualEpsilon)
			baseFlags |= BT_CLOTH_ROW_COMPRESSED;

		btClothConstraintRow& rowA = m_table[link * 2];
		btClothConstraintRow& rowB = m_table[link * 2 + 1];
		rowA.m_residualError = residual;
		rowB.m_residualError = residual;
		rowA.m_flags = baseFlags | (fixedA ? BT_CLOTH_ROW_FIXED_PARTICLE : 0) |
					   (fixedConstraint ? BT_CLOTH_ROW_FIXED_CONSTRAINT : 0);
		rowB.m_flags = baseFlags | (fixedB ? BT_CLOTH_ROW_FIXED_PARTICLE : 0) |
					   (fixedConstraint ? BT_CLOTH_ROW_FIXED_CONSTRAINT : 0);

		sumAbsoluteResidual += absoluteResidual;
		sumResidualSquared += residual * residual;
		sumSignedResidual += residual;
		maximumResidual = btMax(maximumResidual, absoluteResidual);
		elasticEnergy += btScalar(0.5) * clothMaterialStiffness(current) * residual * residual;

		btClothGroupStatistics& groupStatistics = statistics.m_groups[group];
		++groupStatistics.m_constraintCount;
		groupStatistics.m_fixedEndpointCount += static_cast<int>(fixedA) + static_cast<int>(fixedB);
		groupStatistics.m_overlongConstraintCount += static_cast<int>(overlong);
		groupStatistics.m_maxResidual = btMax(groupStatistics.m_maxResidual, absoluteResidual);
		groupStatistics.m_rmsResidual += residual * residual;
		groupStatistics.m_elasticEnergy += btScalar(0.5) * clothMaterialStiffness(current) * residual * residual;
	}

	const int constraintCount = body.m_links.size();
	statistics.m_maxResidual = maximumResidual;
	statistics.m_meanResidual = constraintCount > 0 ? sumSignedResidual / constraintCount : 0;
	statistics.m_rmsResidual = constraintCount > 0 ? btSqrt(sumResidualSquared / constraintCount) : 0;
	statistics.m_overlongConstraintCount = overlongCount;
	statistics.m_kineticEnergy = computeKineticEnergy(body);
	statistics.m_elasticEnergy = elasticEnergy;
	statistics.m_totalEnergy = statistics.m_kineticEnergy + statistics.m_elasticEnergy;
	statistics.m_energyDelta = statistics.m_totalEnergy - m_previousTotalEnergy;
	statistics.m_elapsedMs = elapsedMs;

	for (int group = 0; group < m_groupCount; ++group)
	{
		btClothGroupStatistics& groupStatistics = statistics.m_groups[group];
		if (groupStatistics.m_constraintCount > 0)
			groupStatistics.m_rmsResidual = btSqrt(groupStatistics.m_rmsResidual / groupStatistics.m_constraintCount);
	}
}

void btClothStabilitySolver::updateStepSummary(const btClothIterationStatistics& lastStatistics)
{
	m_step.m_finalMaxResidual = lastStatistics.m_maxResidual;
	m_step.m_overlongConstraintCount = lastStatistics.m_overlongConstraintCount;
	m_step.m_elasticEnergy = lastStatistics.m_elasticEnergy;
	m_step.m_totalEnergy = lastStatistics.m_totalEnergy;
	m_step.m_residualReduction = m_step.m_initialMaxResidual - lastStatistics.m_maxResidual;
}

void btClothStabilitySolver::finalizeStep(btSoftBody& body)
{
	if (m_step.m_iterations.size() > 0)
	{
		btClothIterationStatistics& last = m_step.m_iterations[m_step.m_iterations.size() - 1];
		const btScalar kineticEnergy = computeKineticEnergy(body);
		last.m_kineticEnergy = kineticEnergy;
		last.m_totalEnergy = kineticEnergy + last.m_elasticEnergy;
		m_step.m_kineticEnergy = kineticEnergy;
		m_step.m_elasticEnergy = last.m_elasticEnergy;
		m_step.m_totalEnergy = last.m_totalEnergy;
		m_step.m_finalMaxResidual = last.m_maxResidual;
		m_step.m_residualReduction = m_step.m_initialMaxResidual - last.m_maxResidual;
	}
	m_stepActive = false;
}
