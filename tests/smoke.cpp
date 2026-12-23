#include <falton/physics.h>
#include <falton/collision/ftManifoldComputer.h>

#include <cmath>
#include <iostream>
#include <string>

static bool gravity(ftPhysicsSystem& world) {
    ftBody* body = world.createDynamicBody({0, 5}, 0, 1, 1);
    world.step(1.0f / 60);
    return std::abs(body->velocity.y + 10.0f / 60) < 1e-5f
        && body->transform.center.y < 5;
}

static bool regionQuery(ftPhysicsSystem& world) {
    ftCircle circle;
    circle.setRadius(1);
    auto* nearBody = world.createStaticBody({0, 0}, 0);
    auto* farBody = world.createStaticBody({25, 0}, 0);
    auto* expected = world.createCollider(nearBody, &circle, {0, 0}, 0);
    world.createCollider(farBody, &circle, {0, 0}, 0);

    ftVectorArray<ftCollider*> hits;
    hits.init(4);
    world.regionQuery(ftAABB::Create({-2, -2}, {2, 2}), &hits);
    bool ok = hits.getSize() == 1 && hits[0] == expected;
    hits.cleanup();
    return ok;
}

static bool circleContact() {
    ftCircle circle;
    circle.setRadius(1);
    ftCollisionShape a{}, b{};
    a.shape = b.shape = &circle;
    b.transform.center = {1.5f, 0};
    ftManifold manifold;
    ftManifoldComputer::Collide(a, b, &manifold);
    if (manifold.numContact != 1 || manifold.penetrationDepth[0] != 0.5f)
        return false;

    b.transform.center = {3, 0};
    ftManifoldComputer::Collide(a, b, &manifold);
    return manifold.numContact == 0;
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string test = argv[1];
    if (test == "circle_contact") return circleContact() ? 0 : 1;
    ftPhysicsSystem world;
    world.setConfiguration(ftPhysicsSystem::ftConfig{});
    world.init();
    bool ok = (test == "gravity" && gravity(world))
           || (test == "region_query" && regionQuery(world));
    world.shutdown();
    if (!ok) std::cerr << "Failed test: " << test << '\n';
    return ok ? 0 : 1;
}
