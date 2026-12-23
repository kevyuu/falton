add_library(falton STATIC
    src/collision/broadphase/ftDynamicBVH.cpp
    src/collision/broadphase/ftHierarchicalGrid.cpp
    src/collision/broadphase/ftNSquaredBroadphase.cpp
    src/collision/broadphase/ftQuadTree.cpp
    src/collision/broadphase/ftToroidalGrid.cpp
    src/collision/ftCollisionSystem.cpp
    src/collision/ftContact.cpp
    src/collision/ftManifoldComputer.cpp
    src/container/ftBitSet.cpp
    src/container/ftIntQueue.cpp
    src/container/ftRHHashTable.cpp
    src/dynamic/ftBody.cpp
    src/dynamic/ftConstraintSolver.cpp
    src/dynamic/ftIslandSystem.cpp
    src/dynamic/ftJoint.cpp
    src/dynamic/ftJointSolver.cpp
    src/dynamic/ftMassComputer.cpp
    src/dynamic/ftPhysicsSystem.cpp
    src/shape/ftCircle.cpp
    src/shape/ftPolygon.cpp
    src/shape/ftShapeBuffer.cpp
)
target_compile_features(falton PUBLIC cxx_std_14)
target_include_directories(falton PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
