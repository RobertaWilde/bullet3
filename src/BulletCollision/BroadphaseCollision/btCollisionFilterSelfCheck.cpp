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

#include "btCollisionFilterSelfCheck.h"

#include <string.h>

btCollisionFilterSelfCheck::btCollisionFilterSelfCheck()
	: m_defaultExpectedRelation(BT_FILTER_RELATION_UNDECLARED),
	  m_numConflictingPairs(0),
	  m_validated(false)
{
}

btCollisionFilterSelfCheck::btCollisionFilterSelfCheck(
	const btAlignedObjectArray<btCollisionFilterLayer>& layers,
	btCollisionFilterRelation expectedRelationForAllPairs)
	: m_defaultExpectedRelation(BT_FILTER_RELATION_UNDECLARED),
	  m_numConflictingPairs(0),
	  m_validated(false)
{
	initialize(layers, expectedRelationForAllPairs);
}

btCollisionFilterSelfCheck::btCollisionFilterSelfCheck(
	const btCollisionFilterLayer* layers,
	int numLayers,
	btCollisionFilterRelation expectedRelationForAllPairs)
	: m_defaultExpectedRelation(BT_FILTER_RELATION_UNDECLARED),
	  m_numConflictingPairs(0),
	  m_validated(false)
{
	initialize(layers, numLayers, expectedRelationForAllPairs);
}

void btCollisionFilterSelfCheck::clear()
{
	m_layers.resize(0);
	m_expectedPairs.resize(0);
	m_table.resize(0);
	m_expectedMatrix.resize(0);
	m_numConflictingPairs = 0;
	m_validated = false;
}

void btCollisionFilterSelfCheck::initialize(
	const btAlignedObjectArray<btCollisionFilterLayer>& layers,
	btCollisionFilterRelation expectedRelationForAllPairs)
{
	initialize(layers.size() ? &layers[0] : 0, layers.size(), expectedRelationForAllPairs);
}

void btCollisionFilterSelfCheck::initialize(
	const btCollisionFilterLayer* layers,
	int numLayers,
	btCollisionFilterRelation expectedRelationForAllPairs)
{
	clear();
	m_defaultExpectedRelation = expectedRelationForAllPairs;
	if (numLayers > 0)
	{
		m_layers.reserve(numLayers);
		for (int i = 0; i < numLayers; ++i)
		{
			m_layers.push_back(layers[i]);
		}
	}
	validate();
}

int btCollisionFilterSelfCheck::addLayer(int layer, int mask)
{
	int index = m_layers.size();
	m_layers.push_back(btCollisionFilterLayer(layer, mask));
	markDirty();
	return index;
}

void btCollisionFilterSelfCheck::setLayerMask(int index, int mask)
{
	m_layers[index].m_mask = mask;
	markDirty();
}

void btCollisionFilterSelfCheck::setLayer(int index, int layer, int mask)
{
	m_layers[index].m_layer = layer;
	m_layers[index].m_mask = mask;
	markDirty();
}

void btCollisionFilterSelfCheck::setExpectedRelation(
	int indexA,
	int indexB,
	btCollisionFilterRelation expectedRelation)
{
	if (indexA > indexB)
	{
		int tmp = indexA;
		indexA = indexB;
		indexB = tmp;
	}

	for (int i = 0; i < m_expectedPairs.size(); ++i)
	{
		if (m_expectedPairs[i].m_indexA == indexA &&
			m_expectedPairs[i].m_indexB == indexB)
		{
			m_expectedPairs[i].m_expectedRelation = expectedRelation;
			markDirty();
			return;
		}
	}

	ExpectedPair expectedPair;
	expectedPair.m_indexA = indexA;
	expectedPair.m_indexB = indexB;
	expectedPair.m_expectedRelation = expectedRelation;
	m_expectedPairs.push_back(expectedPair);
	markDirty();
}

void btCollisionFilterSelfCheck::setExpectedRelationForAllPairs(
	btCollisionFilterRelation expectedRelation)
{
	m_defaultExpectedRelation = expectedRelation;
	m_expectedPairs.resize(0);
	markDirty();
}

void btCollisionFilterSelfCheck::markDirty()
{
	m_validated = false;
	m_numConflictingPairs = 0;
}

btCollisionFilterRelation btCollisionFilterSelfCheck::evaluateReachability(
	int layerA,
	int maskA,
	int layerB,
	int maskB)
{
	int relation = BT_FILTER_RELATION_NONE;
	if ((layerB & maskA) != 0)
	{
		relation |= BT_FILTER_RELATION_A_TO_B;
	}
	if ((layerA & maskB) != 0)
	{
		relation |= BT_FILTER_RELATION_B_TO_A;
	}
	return static_cast<btCollisionFilterRelation>(relation);
}

btCollisionFilterRelation btCollisionFilterSelfCheck::observeBroadphasePair(
	const btBroadphaseProxy& proxyA,
	const btBroadphaseProxy& proxyB)
{
	return evaluateReachability(
		proxyA.m_collisionFilterGroup,
		proxyA.m_collisionFilterMask,
		proxyB.m_collisionFilterGroup,
		proxyB.m_collisionFilterMask);
}

btCollisionFilterRelation btCollisionFilterSelfCheck::observeLayerPair(
	int indexA,
	int indexB) const
{
	const btCollisionFilterLayer& layerA = m_layers[indexA];
	const btCollisionFilterLayer& layerB = m_layers[indexB];
	return evaluateReachability(layerA.m_layer, layerA.m_mask, layerB.m_layer, layerB.m_mask);
}

btCollisionFilterRelation btCollisionFilterSelfCheck::getExpectedRelation(
	int indexA,
	int indexB) const
{
	if (m_expectedMatrix.size() == m_layers.size() * m_layers.size())
	{
		return static_cast<btCollisionFilterRelation>(
			m_expectedMatrix[indexA * m_layers.size() + indexB]);
	}

	for (int i = 0; i < m_expectedPairs.size(); ++i)
	{
		if (m_expectedPairs[i].m_indexA == indexA &&
			m_expectedPairs[i].m_indexB == indexB)
		{
			return m_expectedPairs[i].m_expectedRelation;
		}
	}

	return m_defaultExpectedRelation;
}

unsigned int btCollisionFilterSelfCheck::evaluateIssues(
	btCollisionFilterRelation expectedRelation,
	btCollisionFilterRelation actualRelation) const
{
	unsigned int issues = BT_FILTER_ISSUE_NONE;

	int actualDirectionBits = static_cast<int>(actualRelation);
	if ((actualDirectionBits & BT_FILTER_RELATION_A_TO_B) != 0 &&
		(actualDirectionBits & BT_FILTER_RELATION_B_TO_A) == 0)
	{
		issues |= BT_FILTER_ISSUE_ONE_WAY_REACHABILITY;
	}
	else if ((actualDirectionBits & BT_FILTER_RELATION_B_TO_A) != 0 &&
			 (actualDirectionBits & BT_FILTER_RELATION_A_TO_B) == 0)
	{
		issues |= BT_FILTER_ISSUE_ONE_WAY_REACHABILITY;
	}

	if (expectedRelation == BT_FILTER_RELATION_UNDECLARED)
	{
		return issues;
	}

	if (expectedRelation != actualRelation)
	{
		issues |= BT_FILTER_ISSUE_EXPECTATION_MISMATCH;
	}

	if (expectedRelation == BT_FILTER_RELATION_NONE &&
		actualRelation == BT_FILTER_RELATION_BOTH)
	{
		issues |= BT_FILTER_ISSUE_UNEXPECTED_COLLISION;
	}

	if (expectedRelation == BT_FILTER_RELATION_BOTH &&
		actualRelation != BT_FILTER_RELATION_BOTH)
	{
		issues |= BT_FILTER_ISSUE_MUTUAL_PASS_THROUGH;
	}

	if (expectedRelation != BT_FILTER_RELATION_NONE &&
		actualRelation == BT_FILTER_RELATION_NONE)
	{
		issues |= BT_FILTER_ISSUE_UNREACHABLE_COMBINATION;
	}

	return issues;
}

bool btCollisionFilterSelfCheck::validate()
{
	const int numLayers = m_layers.size();
	const int numPairs = numLayers * (numLayers - 1) / 2;

	m_table.resize(numPairs);
	m_numConflictingPairs = 0;

	if (numLayers > 1)
	{
		const int matrixSize = numLayers * numLayers;
		m_expectedMatrix.resize(matrixSize);
		unsigned char expectedValue = static_cast<unsigned char>(m_defaultExpectedRelation);
		memset(&m_expectedMatrix[0], expectedValue, matrixSize);

		for (int i = 0; i < m_expectedPairs.size(); ++i)
		{
			const ExpectedPair& expectedPair = m_expectedPairs[i];
			m_expectedMatrix[expectedPair.m_indexA * numLayers + expectedPair.m_indexB] =
				static_cast<unsigned char>(expectedPair.m_expectedRelation);
			m_expectedMatrix[expectedPair.m_indexB * numLayers + expectedPair.m_indexA] =
				static_cast<unsigned char>(expectedPair.m_expectedRelation);
		}
	}

	int tableIndex = 0;
	for (int i = 0; i < numLayers; ++i)
	{
		const btCollisionFilterLayer& layerA = m_layers[i];
		for (int j = i + 1; j < numLayers; ++j)
		{
			const btCollisionFilterLayer& layerB = m_layers[j];
			btCollisionFilterRelation actualRelation = evaluateReachability(
				layerA.m_layer,
				layerA.m_mask,
				layerB.m_layer,
				layerB.m_mask);
			btCollisionFilterRelation expectedRelation = getExpectedRelation(i, j);
			unsigned int issues = evaluateIssues(expectedRelation, actualRelation);

			btCollisionFilterTableEntry& entry = m_table[tableIndex++];
			entry.m_layerA = layerA.m_layer;
			entry.m_maskA = layerA.m_mask;
			entry.m_layerB = layerB.m_layer;
			entry.m_maskB = layerB.m_mask;
			entry.m_expectedRelation = expectedRelation;
			entry.m_actualObservation = actualRelation;
			entry.m_issues = issues;

			if (issues != BT_FILTER_ISSUE_NONE)
			{
				++m_numConflictingPairs;
			}
		}
	}

	//Keep the matrix only for a validated table. The next mutation invalidates
	//the table and rebuilds it from the sparse expectation list.
	m_expectedMatrix.resize(0);
	m_validated = true;
	return m_numConflictingPairs == 0;
}

const char* btCollisionFilterSelfCheck::getRelationName(
	btCollisionFilterRelation relation)
{
	switch (relation)
	{
		case BT_FILTER_RELATION_NONE:
			return "none";
		case BT_FILTER_RELATION_A_TO_B:
			return "A->B";
		case BT_FILTER_RELATION_B_TO_A:
			return "B->A";
		case BT_FILTER_RELATION_BOTH:
			return "both";
		case BT_FILTER_RELATION_UNDECLARED:
			return "undeclared";
		default:
			return "invalid";
	}
}

static void printIssueNames(FILE* output, unsigned int issues)
{
	if (issues == BT_FILTER_ISSUE_NONE)
	{
		fprintf(output, "none");
		return;
	}

	bool first = true;
	if ((issues & BT_FILTER_ISSUE_UNREACHABLE_COMBINATION) != 0)
	{
		fprintf(output, "unreachable");
		first = false;
	}
	if ((issues & BT_FILTER_ISSUE_ONE_WAY_REACHABILITY) != 0)
	{
		fprintf(output, "%sone-way", first ? "" : "|");
		first = false;
	}
	if ((issues & BT_FILTER_ISSUE_MUTUAL_PASS_THROUGH) != 0)
	{
		fprintf(output, "%spass-through", first ? "" : "|");
		first = false;
	}
	if ((issues & BT_FILTER_ISSUE_UNEXPECTED_COLLISION) != 0)
	{
		fprintf(output, "%sunexpected-collision", first ? "" : "|");
		first = false;
	}
	if ((issues & BT_FILTER_ISSUE_EXPECTATION_MISMATCH) != 0)
	{
		fprintf(output, "%sexpectation-mismatch", first ? "" : "|");
	}
}

void btCollisionFilterSelfCheck::printTable(FILE* output) const
{
	if (output == 0)
	{
		output = stdout;
	}

	fprintf(output, "layer A\tmask A\tlayer B\tmask B\texpected\tactual\tissues\tissue names\n");
	for (int i = 0; i < m_table.size(); ++i)
	{
		const btCollisionFilterTableEntry& entry = m_table[i];
		fprintf(output,
				"0x%08x\t0x%08x\t0x%08x\t0x%08x\t%s\t%s\t0x%08x\t",
				entry.m_layerA,
				entry.m_maskA,
				entry.m_layerB,
				entry.m_maskB,
				getRelationName(entry.m_expectedRelation),
				getRelationName(entry.m_actualObservation),
				entry.m_issues);
		printIssueNames(output, entry.m_issues);
		fprintf(output, "\n");
	}
}
