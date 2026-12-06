#include "BulletSoftBody/btClothStabilitySolver.h"
#include "BulletSoftBody/btSoftBody.h"
#include "BulletSoftBody/btSoftBodyHelpers.h"

#include <chrono>
#include <cmath>
#include <cstdio>

namespace
{
bool isFiniteVector(const btVector3& value)
{
	return std::isfinite(static_cast<double>(value.getX())) &&
		   std::isfinite(static_cast<double>(value.getY())) &&
		   std::isfinite(static_cast<double>(value.getZ()));
}

void printIterationTable(const btClothStabilitySolver& solver, int maxRows = 8)
{
	const btAlignedObjectArray<btClothConstraintRow>& table = solver.getTable();
	std::printf("table first rows (particle, constraint, group, residual):\n");
	const int count = btMin(maxRows, table.size());
	for (int i = 0; i < count; ++i)
	{
		const btClothConstraintRow& row = table[i];
		std::printf("  row=%02d particle=%4d constraint=%5d group=%3d residual=% .6f flags=0x%02x\n",
					i, row.m_particleIndex, row.m_constraintIndex, row.m_group,
					static_cast<double>(row.m_residualError), row.m_flags);
	}
}

bool runRingCycleCase()
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[4] = {btVector3(0, 0, 0), btVector3(1, 0, 0), btVector3(1, 1, 0), btVector3(0, 1, 0)};
	btScalar masses[4] = {1, 1, 1, 1};
	btSoftBody body(&worldInfo, 4, positions, masses);
	body.appendLink(0, 1);
	body.appendLink(1, 2);
	body.appendLink(2, 3);
	body.appendLink(3, 0);

	body.m_nodes[1].m_x = btVector3(4, 0, 0);
	body.m_nodes[2].m_x = btVector3(4, 2, 0);

	btClothStabilitySolver solver;
	solver.beginStep(body);
	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(body);
	solver.finalizeStep(body);

	const btClothStepStatistics& step = solver.getStepStatistics();
	bool hasCycleRow = false;
	for (int i = 0; i < solver.getTable().size(); ++i)
		hasCycleRow |= (solver.getTable()[i].m_flags & BT_CLOTH_ROW_CYCLE) != 0;

	bool finite = true;
	for (int i = 0; i < body.m_nodes.size(); ++i)
	{
		if (!isFiniteVector(body.m_nodes[i].m_x))
		{
			finite = false;
			return false;
		}
	}

	std::printf("[ring-cycle] links=%d groups=%d cycleClosures=%d reports=%d initial=%.6f final=%.6f cycleRow=%s finite=%s\n",
				body.m_links.size(), solver.getGroupCount(), solver.getCycleClosureCount(),
				step.m_iterations.size(), static_cast<double>(step.m_initialMaxResidual),
				static_cast<double>(step.m_finalMaxResidual), hasCycleRow ? "yes" : "no", finite ? "yes" : "no");

	return solver.getCycleClosureCount() >= 1 && solver.getGroupCount() >= 2 &&
		   step.m_iterations.size() == 10 && hasCycleRow &&
		   step.m_finalMaxResidual < step.m_initialMaxResidual && finite;
}

bool runFixedParticleCase()
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[2] = {btVector3(0, 0, 0), btVector3(1, 0, 0)};
	btScalar masses[2] = {0, 1};
	btSoftBody body(&worldInfo, 2, positions, masses);
	body.appendLink(0, 1);
	body.m_nodes[1].m_x = btVector3(6, 0, 0);

	btClothStabilitySolver solver;
	solver.beginStep(body);
	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(body);
	solver.finalizeStep(body);

	const btScalar fixedX = body.m_nodes[0].m_x.getX();
	const btScalar distance = (body.m_nodes[1].m_x - body.m_nodes[0].m_x).length();
	const bool fixedRowFlag = (solver.getTable()[0].m_flags & BT_CLOTH_ROW_FIXED_PARTICLE) != 0;
	const bool firstIterationSawOverlong = solver.getStepStatistics().m_iterations[0].m_overlongConstraintCount > 0;

	std::printf("[fixed-particle] fixedCount=%d fixedX=%.9f finalDistance=%.6f fixedRow=%s overlongSeen=%s finalMax=%.8f\n",
				solver.getFixedParticleCount(), static_cast<double>(fixedX), static_cast<double>(distance),
				fixedRowFlag ? "yes" : "no", firstIterationSawOverlong ? "yes" : "no",
				static_cast<double>(solver.getStepStatistics().m_finalMaxResidual));
	printIterationTable(solver, 4);

	return solver.getFixedParticleCount() == 1 && btFabs(fixedX) < 1e-9f && fixedRowFlag &&
		   firstIterationSawOverlong && btFabs(distance - 1) < 1e-3f;
}

bool runOverlongChainCase()
{
	btSoftBodyWorldInfo worldInfo;
	btVector3 positions[3] = {btVector3(0, 0, 0), btVector3(1, 0, 0), btVector3(2, 0, 0)};
	btScalar masses[3] = {1, 1, 1};
	btSoftBody body(&worldInfo, 3, positions, masses);
	body.appendLink(0, 1);
	body.appendLink(1, 2);
	body.m_nodes[1].m_x = btVector3(10, 0, 0);
	body.m_nodes[2].m_x = btVector3(20, 0, 0);

	btClothStabilitySolver solver;
	solver.beginStep(body);
	const btScalar initial = solver.getStepStatistics().m_initialMaxResidual;
	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(body);
	solver.finalizeStep(body);

	bool finite = true;
	for (int i = 0; i < body.m_nodes.size(); ++i)
		finite &= isFiniteVector(body.m_nodes[i].m_x);

	std::printf("[overlong-chain] initialMax=%.6f finalMax=%.6f reduction=%.6f finite=%s\n",
				static_cast<double>(initial),
				static_cast<double>(solver.getStepStatistics().m_finalMaxResidual),
				static_cast<double>(solver.getStepStatistics().m_residualReduction), finite ? "yes" : "no");

	return finite && solver.getStepStatistics().m_finalMaxResidual < initial;
}

bool runSuddenWindCase()
{
	btSoftBodyWorldInfo worldInfo;
	btSoftBody* cloth = btSoftBodyHelpers::CreatePatch(worldInfo,
													   btVector3(-2, 0, -2), btVector3(2, 0, -2),
													   btVector3(-2, 0, 2), btVector3(2, 0, 2),
													   12, 12, 15, true, 0.0f);
	btClothStabilitySolver solver;
	solver.beginStep(*cloth);

	cloth->setWindVelocity(btVector3(160, 0, 0));
	for (int i = 0; i < cloth->m_nodes.size(); ++i)
	{
		btSoftBody::Node& node = cloth->m_nodes[i];
		if (node.m_im > 0)
		{
			const btScalar normalizedX = btClamped((node.m_x.getX() + 2) / 4, btScalar(0), btScalar(1));
			node.m_x.setX(node.m_x.getX() + btScalar(22) * normalizedX);
			node.m_v = btVector3(140, 0, 0);
		}
	}

	solver.beginStep(*cloth);
	const btClothStepStatistics& windyStep = solver.getStepStatistics();
	for (int iteration = 0; iteration < 10; ++iteration)
		solver.solveIteration(*cloth);
	solver.finalizeStep(*cloth);

	bool finite = true;
	for (int i = 0; i < cloth->m_nodes.size(); ++i)
		finite &= isFiniteVector(cloth->m_nodes[i].m_x) && isFiniteVector(cloth->m_nodes[i].m_v);

	const bool windDetected = windyStep.m_windSuddenChange && windyStep.m_windEvents.size() == 1 &&
							  windyStep.m_windEvents[0].m_speedDelta > 100;
	const bool converged = solver.getStepStatistics().m_finalMaxResidual <
						   solver.getStepStatistics().m_initialMaxResidual;

	std::printf("[sudden-wind] nodes=%d links=%d windEvents=%d delta=%.3f initial=%.6f final=%.6f energy=%.3f finite=%s detected=%s\n",
				cloth->m_nodes.size(), cloth->m_links.size(),
				static_cast<int>(windyStep.m_windEvents.size()),
				windyStep.m_windEvents.size() ? static_cast<double>(windyStep.m_windEvents[0].m_speedDelta) : 0.0,
				static_cast<double>(solver.getStepStatistics().m_initialMaxResidual),
				static_cast<double>(solver.getStepStatistics().m_finalMaxResidual),
				static_cast<double>(solver.getStepStatistics().m_totalEnergy), finite ? "yes" : "no",
				windDetected ? "yes" : "no");
	printIterationTable(solver, 6);

	delete cloth;
	return windDetected && converged && finite && solver.getStepStatistics().m_iterations.size() == 10;
}

double runPerformanceBenchmark()
{
	btSoftBodyWorldInfo worldInfo;
	btSoftBody* cloth = btSoftBodyHelpers::CreatePatch(worldInfo,
													   btVector3(-5, 0, -5), btVector3(5, 0, -5),
													   btVector3(-5, 0, 5), btVector3(5, 0, 5),
													   100, 100, 0, true, 0.0f);
	const int particleCount = cloth->m_nodes.size();
	const int constraintCount = cloth->m_links.size();
	btAlignedObjectArray<btVector3> stretchedPositions;
	stretchedPositions.resize(particleCount, btVector3(0, 0, 0));
	btAlignedObjectArray<btVector3> stretchedVelocities;
	stretchedVelocities.resize(particleCount, btVector3(0, 0, 0));

	for (int i = 0; i < particleCount; ++i)
	{
		btSoftBody::Node& node = cloth->m_nodes[i];
		node.m_x.setX(node.m_x.getX() * btScalar(4.0));
		node.m_v = btVector3(35, 0, 0);
		stretchedPositions[i] = node.m_x;
		stretchedVelocities[i] = node.m_v;
	}

	btClothStabilitySolver solver;
	solver.syncTopology(*cloth);
	solver.beginStep(*cloth);
	for (int i = 0; i < 10; ++i)
		solver.solveIteration(*cloth);
	solver.finalizeStep(*cloth);

	double bestMs = 1e9;
	double totalMs = 0;
	const int rounds = 5;
	for (int round = 0; round < rounds; ++round)
	{
		for (int i = 0; i < particleCount; ++i)
		{
			cloth->m_nodes[i].m_x = stretchedPositions[i];
			cloth->m_nodes[i].m_v = stretchedVelocities[i];
		}
		solver.beginStep(*cloth);

		const auto start = std::chrono::steady_clock::now();
		for (int iteration = 0; iteration < 10; ++iteration)
			solver.solveIteration(*cloth);
		const auto end = std::chrono::steady_clock::now();
		const double ms = std::chrono::duration<double, std::milli>(end - start).count();
		bestMs = btMin(bestMs, ms);
		totalMs += ms;
		std::printf("[benchmark] round=%d tenIterations=%.4f ms finalMaxResidual=%.6f rmsLast=%.6f\n",
					round, ms,
					static_cast<double>(solver.getStepStatistics().m_finalMaxResidual),
					static_cast<double>(solver.getStepStatistics().m_iterations[9].m_rmsResidual));
	}

	std::printf("[benchmark-summary] particles=%d constraints=%d tableRows=%d groups=%d best10Iterations=%.4f ms average=%.4f ms threshold=8.0000 ms\n",
				particleCount, constraintCount, solver.getTable().size(), solver.getGroupCount(),
				bestMs, totalMs / rounds);
	printIterationTable(solver, 6);

	delete cloth;
	return bestMs;
}
}  // namespace

int main()
{
	int failures = 0;
	failures += runRingCycleCase() ? 0 : 1;
	failures += runFixedParticleCase() ? 0 : 1;
	failures += runOverlongChainCase() ? 0 : 1;
	failures += runSuddenWindCase() ? 0 : 1;
	const double bestMs = runPerformanceBenchmark();
	if (bestMs > 8.0)
	{
		std::printf("PERFORMANCE_FAIL best=%.4f ms > 8 ms\n", bestMs);
		++failures;
	}
	else
	{
		std::printf("PERFORMANCE_PASS best=%.4f ms <= 8 ms\n", bestMs);
	}

	std::printf(failures == 0 ? "CLOTH_STABILITY_CHECK_PASS\n" : "CLOTH_STABILITY_CHECK_FAIL failures=%d\n", failures);
	return failures == 0 ? 0 : 1;
}
