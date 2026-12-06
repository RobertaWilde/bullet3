#include <gtest/gtest.h>

#include "BulletSoftBody/btClothStabilitySolver.h"
#include "BulletSoftBody/btSoftBody.h"
#include "BulletSoftBody/btSoftBodyHelpers.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
bool scalarIsFinite(btScalar value)
{
	return std::isfinite(static_cast<double>(value));
}

bool vectorIsFinite(const btVector3& value)
{
	return scalarIsFinite(value.getX()) && scalarIsFinite(value.getY()) && scalarIsFinite(value.getZ());
}

void runTenIterations(btSoftBody& body, btClothStabilitySolver& solver)
{
	solver.beginStep(body);
	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(body);
	solver.finalizeStep(body);
}

bool allPositionsFinite(const btSoftBody& body)
{
	for (int i = 0; i < body.m_nodes.size(); ++i)
	{
		if (!vectorIsFinite(body.m_nodes[i].m_x) || !vectorIsFinite(body.m_nodes[i].m_v))
			return false;
	}
	return true;
}

btScalar rmsLinkResidual(const btSoftBody& body)
{
	double sumSquared = 0;
	for (int i = 0; i < body.m_links.size(); ++i)
	{
		const btSoftBody::Link& link = body.m_links[i];
		const btVector3 delta = link.m_n[1]->m_x - link.m_n[0]->m_x;
		const btScalar residual = delta.length() - link.m_rl;
		sumSquared += static_cast<double>(residual) * static_cast<double>(residual);
	}
	return static_cast<btScalar>(std::sqrt(sumSquared / btMax(1, body.m_links.size())));
}
}  // namespace

TEST(ClothStability, TableContainsParticleConstraintGroupAndResidual)
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[2] = {btVector3(0, 0, 0), btVector3(1, 0, 0)};
	btScalar masses[2] = {1, 1};
	btSoftBody body(&worldInfo, 2, positions, masses);
	body.appendLink(0, 1);

	btClothStabilitySolver solver;
	runTenIterations(body, solver);

	const btAlignedObjectArray<btClothConstraintRow>& table = solver.getTable();
	ASSERT_EQ(table.size(), 2 * body.m_links.size());

	for (int row = 0; row < table.size(); ++row)
	{
		const btClothConstraintRow& record = table[row];
		EXPECT_GE(record.m_particleIndex, 0);
		EXPECT_LT(record.m_particleIndex, body.m_nodes.size());
		EXPECT_GE(record.m_constraintIndex, 0);
		EXPECT_LT(record.m_constraintIndex, body.m_links.size());
		EXPECT_GE(record.m_group, 0);
		EXPECT_LT(record.m_group, solver.getGroupCount());
		EXPECT_TRUE(scalarIsFinite(record.m_residualError));
	}

	const btClothStepStatistics& statistics = solver.getStepStatistics();
	ASSERT_EQ(statistics.m_iterations.size(), 10);
	for (int iteration = 0; iteration < 10; ++iteration)
	{
		const btClothIterationStatistics& report = statistics.m_iterations[iteration];
		EXPECT_EQ(report.m_iteration, iteration);
		EXPECT_EQ(report.m_groups.size(), solver.getGroupCount());
		EXPECT_TRUE(scalarIsFinite(report.m_maxResidual));
		EXPECT_TRUE(scalarIsFinite(report.m_rmsResidual));
		EXPECT_TRUE(scalarIsFinite(report.m_totalEnergy));
	}
}

TEST(ClothStability, CyclicConstraintRingIsColoredAndConverges)
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[4] = {
		btVector3(0, 0, 0), btVector3(1, 0, 0), btVector3(1, 1, 0), btVector3(0, 1, 0)};
	btScalar masses[4] = {1, 1, 1, 1};
	btSoftBody body(&worldInfo, 4, positions, masses);
	body.appendLink(0, 1);
	body.appendLink(1, 2);
	body.appendLink(2, 3);
	body.appendLink(3, 0);

	body.m_nodes[1].m_x = btVector3(4, 0, 0);
	body.m_nodes[2].m_x = btVector3(4, 2, 0);

	btClothStabilitySolver solver;
	runTenIterations(body, solver);

	EXPECT_GE(solver.getCycleClosureCount(), 1);
	EXPECT_GE(solver.getGroupCount(), 2);

	bool cycleRowFound = false;
	for (int i = 0; i < solver.getTable().size(); ++i)
		cycleRowFound |= (solver.getTable()[i].m_flags & BT_CLOTH_ROW_CYCLE) != 0;
	EXPECT_TRUE(cycleRowFound);

	const btClothStepStatistics& statistics = solver.getStepStatistics();
	EXPECT_LT(statistics.m_finalMaxResidual, statistics.m_initialMaxResidual);
	EXPECT_NEAR(statistics.m_finalMaxResidual, 0, 1e-4);
	EXPECT_TRUE(allPositionsFinite(body));
}

TEST(ClothStability, FixedParticleIsNotMovedAndIsMarked)
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[2] = {btVector3(0, 0, 0), btVector3(1, 0, 0)};
	btScalar masses[2] = {0, 1};
	btSoftBody body(&worldInfo, 2, positions, masses);
	body.appendLink(0, 1);
	body.m_nodes[1].m_x = btVector3(6, 0, 0);

	btClothStabilitySolver solver;
	runTenIterations(body, solver);

	EXPECT_EQ(solver.getFixedParticleCount(), 1);
	EXPECT_FLOAT_EQ(body.m_nodes[0].m_x.getX(), 0.0f);
	EXPECT_FLOAT_EQ(body.m_nodes[0].m_x.getY(), 0.0f);
	EXPECT_FLOAT_EQ(body.m_nodes[0].m_x.getZ(), 0.0f);
	EXPECT_TRUE((solver.getTable()[0].m_flags & BT_CLOTH_ROW_FIXED_PARTICLE) != 0);
	EXPECT_GT(solver.getStepStatistics().m_iterations[0].m_overlongConstraintCount, 0);
	EXPECT_NEAR((body.m_nodes[1].m_x - body.m_nodes[0].m_x).length(), 1.0f, 1e-3);
	EXPECT_TRUE(allPositionsFinite(body));
}

TEST(ClothStability, OverlongConstraintRemainsStableAndReducesResidual)
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[2] = {btVector3(0, 0, 0), btVector3(1, 0, 0)};
	btScalar masses[2] = {1, 1};
	btSoftBody body(&worldInfo, 2, positions, masses);
	body.appendLink(0, 1);
	body.m_nodes[1].m_x = btVector3(10, 0, 0);

	btClothStabilitySolver solver;
	runTenIterations(body, solver);

	const btClothStepStatistics& statistics = solver.getStepStatistics();
	EXPECT_GT(statistics.m_iterations[0].m_overlongConstraintCount, 0);
	EXPECT_LT(statistics.m_finalMaxResidual, statistics.m_initialMaxResidual);
	EXPECT_LT(statistics.m_finalMaxResidual, 1e-2f);
	EXPECT_TRUE(allPositionsFinite(body));
}

TEST(ClothStability, SuddenWindChangeIsRecordedAndSolverStaysFinite)
{
	btSoftBodyWorldInfo worldInfo;
	btSoftBody* cloth = btSoftBodyHelpers::CreatePatch(
		worldInfo, btVector3(-2, 0, -2), btVector3(2, 0, -2),
		btVector3(-2, 0, 2), btVector3(2, 0, 2), 10, 10, 0, true, 0.0f);

	btClothStabilitySolver solver;
	solver.beginStep(*cloth);

	cloth->setWindVelocity(btVector3(140, 0, 0));
	for (int i = 0; i < cloth->m_nodes.size(); ++i)
	{
		btSoftBody::Node& node = cloth->m_nodes[i];
		node.m_x.setX(node.m_x.getX() * 1.5f);
		node.m_v = btVector3(120, 0, 0);
	}

	solver.beginStep(*cloth);
	EXPECT_TRUE(solver.getStepStatistics().m_windSuddenChange);
	ASSERT_EQ(solver.getStepStatistics().m_windEvents.size(), 1);
	EXPECT_GT(solver.getStepStatistics().m_windEvents[0].m_speedDelta, 100.0f);
	const btScalar initialRms = rmsLinkResidual(*cloth);

	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(*cloth);
	solver.finalizeStep(*cloth);

	EXPECT_EQ(solver.getStepStatistics().m_iterations.size(), 10);
	const btScalar finalRms = solver.getStepStatistics().m_iterations[solver.getStepStatistics().m_iterations.size() - 1].m_rmsResidual;
	EXPECT_LT(finalRms, initialRms);
	EXPECT_LT(finalRms, initialRms * btScalar(0.75));
	EXPECT_TRUE(allPositionsFinite(*cloth));
	delete cloth;
}

TEST(ClothStability, SuddenWindBeforeFirstStepIsRecorded)
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[2] = {btVector3(0, 0, 0), btVector3(1, 0, 0)};
	btScalar masses[2] = {1, 1};
	btSoftBody body(&worldInfo, 2, positions, masses);
	body.appendLink(0, 1);
	body.setWindVelocity(btVector3(100, 0, 0));

	btClothStabilitySolver solver;
	solver.beginStep(body);

	EXPECT_TRUE(solver.getStepStatistics().m_windSuddenChange);
	ASSERT_EQ(solver.getStepStatistics().m_windEvents.size(), 1);
	EXPECT_NEAR(solver.getStepStatistics().m_windEvents[0].m_speedDelta, 100.0f, 1e-3f);
}

TEST(ClothStability, BtSoftBodySolveConstraintsUsesDiagnosticSolver)
{
	btSoftBodyWorldInfo worldInfo;
	btSoftBody* cloth = btSoftBodyHelpers::CreatePatch(
		worldInfo, btVector3(-1, 0, -1), btVector3(1, 0, -1),
		btVector3(-1, 0, 1), btVector3(1, 0, 1), 6, 6, 15, true, 0.0f);
	cloth->m_cfg.piterations = 10;
	cloth->setClothStabilitySolverEnabled(true);
	cloth->m_sst.sdt = btScalar(1.0) / btScalar(60.0);
	cloth->m_sst.isdt = btScalar(60.0);

	cloth->solveConstraints();

	btClothStabilitySolver* solver = cloth->getClothStabilitySolver();
	ASSERT_TRUE(solver != 0);
	EXPECT_EQ(solver->getStepStatistics().m_iterations.size(), 10);
	EXPECT_EQ(solver->getTable().size(), 2 * cloth->m_links.size());
	EXPECT_TRUE(allPositionsFinite(*cloth));
	delete cloth;
}

TEST(ClothStability, TenThousandParticlesTenIterationsUnderEightMilliseconds)
{
	btSoftBodyWorldInfo worldInfo;
	btSoftBody* cloth = btSoftBodyHelpers::CreatePatch(
		worldInfo, btVector3(-5, 0, -5), btVector3(5, 0, -5),
		btVector3(-5, 0, 5), btVector3(5, 0, 5), 100, 100, 0, true, 0.0f);
	ASSERT_EQ(cloth->m_nodes.size(), 10000);

	btAlignedObjectArray<btVector3> savedPositions;
	savedPositions.resize(cloth->m_nodes.size(), btVector3(0, 0, 0));
	for (int i = 0; i < cloth->m_nodes.size(); ++i)
	{
		btSoftBody::Node& node = cloth->m_nodes[i];
		node.m_x.setX(node.m_x.getX() * 4.0f);
		node.m_v = btVector3(35, 0, 0);
		savedPositions[i] = node.m_x;
	}

	btClothStabilitySolver solver;
	double bestMs = std::numeric_limits<double>::max();
	for (int round = 0; round < 3; ++round)
	{
		for (int i = 0; i < cloth->m_nodes.size(); ++i)
		{
			cloth->m_nodes[i].m_x = savedPositions[i];
			cloth->m_nodes[i].m_v = btVector3(35, 0, 0);
		}
		solver.beginStep(*cloth);

		const auto start = std::chrono::steady_clock::now();
		for (int iteration = 0; iteration < 10; ++iteration)
			solver.solveIteration(*cloth);
		const auto end = std::chrono::steady_clock::now();
		const double elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
		bestMs = btMin(bestMs, elapsedMs);
	}

	std::printf("[ClothStability] 10000 particles / %d links / 10 iterations best=%.4f ms\n",
				cloth->m_links.size(), bestMs);
	EXPECT_LT(bestMs, 8.0);
	EXPECT_TRUE(allPositionsFinite(*cloth));
	delete cloth;
}

int main(int argc, char** argv)
{
	::testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
