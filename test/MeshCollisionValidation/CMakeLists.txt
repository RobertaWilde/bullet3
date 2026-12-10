INCLUDE_DIRECTORIES("${PROJECT_SOURCE_DIR}/src")

IF(NOT WIN32)
	FIND_PACKAGE(Threads REQUIRED)
ENDIF()

ADD_EXECUTABLE(MeshCollisionValidatorTest
	btMeshCollisionValidator_test.cpp
	"${PROJECT_SOURCE_DIR}/src/BulletCollision/CollisionShapes/btMeshCollisionValidator.cpp"
)
IF(NOT WIN32)
	TARGET_LINK_LIBRARIES(MeshCollisionValidatorTest PRIVATE ${CMAKE_THREAD_LIBS_INIT})
ENDIF()
ADD_TEST(NAME MeshCollisionValidatorTest COMMAND MeshCollisionValidatorTest)

ADD_EXECUTABLE(MeshCollisionOverheadBench
	btMeshCollisionOverheadBench.cpp
	"${PROJECT_SOURCE_DIR}/src/BulletCollision/CollisionShapes/btMeshCollisionValidator.cpp"
)
IF(NOT WIN32)
	TARGET_LINK_LIBRARIES(MeshCollisionOverheadBench PRIVATE ${CMAKE_THREAD_LIBS_INIT})
ENDIF()
ADD_TEST(NAME MeshCollisionOverheadBench COMMAND MeshCollisionOverheadBench)

ADD_EXECUTABLE(MeshCollisionBuildGuardTest
	btMeshCollisionBuildGuard_test.cpp
)
TARGET_LINK_LIBRARIES(MeshCollisionBuildGuardTest
	BulletCollision
	LinearMath
	Bullet3Common
)
IF(NOT WIN32)
	TARGET_LINK_LIBRARIES(MeshCollisionBuildGuardTest PRIVATE ${CMAKE_THREAD_LIBS_INIT})
ENDIF()
ADD_TEST(NAME MeshCollisionBuildGuardTest COMMAND MeshCollisionBuildGuardTest)

ADD_EXECUTABLE(MeshCollisionPerformanceBench
	btMeshCollisionPerformanceBench.cpp
)
TARGET_LINK_LIBRARIES(MeshCollisionPerformanceBench
	BulletCollision
	LinearMath
	Bullet3Common
)
IF(NOT WIN32)
	TARGET_LINK_LIBRARIES(MeshCollisionPerformanceBench PRIVATE ${CMAKE_THREAD_LIBS_INIT})
ENDIF()

# The benchmark compares validation time with the existing btBvhTriangleMeshShape
# construction path. It exits non-zero when validation exceeds the 1.1x budget.
ADD_TEST(NAME MeshCollisionPerformanceBench COMMAND MeshCollisionPerformanceBench 256 20)
