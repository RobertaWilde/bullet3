INCLUDE_DIRECTORIES(
	"${PROJECT_SOURCE_DIR}/src"
	"${PROJECT_SOURCE_DIR}/test/gtest-1.7.0/include"
)

ADD_DEFINITIONS(-DUSE_GTEST)
ADD_DEFINITIONS(-D_VARIADIC_MAX=10)

IF (NOT WIN32)
	FIND_PACKAGE(Threads)
ENDIF()

ADD_EXECUTABLE(Test_btClothStability test_btClothStability.cpp)
TARGET_LINK_LIBRARIES(Test_btClothStability
	BulletSoftBody
	BulletDynamics
	BulletCollision
	LinearMath
	gtest
	${CMAKE_THREAD_LIBS_INIT}
)
ADD_TEST(Test_btClothStability_PASS Test_btClothStability)

ADD_EXECUTABLE(btClothStabilityBenchmark btClothStabilityBenchmark.cpp)
TARGET_LINK_LIBRARIES(btClothStabilityBenchmark
	BulletSoftBody
	BulletDynamics
	BulletCollision
	LinearMath
	Bullet3Common
	${CMAKE_THREAD_LIBS_INIT}
)
