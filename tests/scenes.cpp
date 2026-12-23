#include "phyvis_entity.h"
#include "starter_projects.h"
#include <fstream>
#include <iostream>
#include <sstream>

using namespace Phyvis;

static bool checkScene(std::istream& input, int bodies, int colliders, int joints) {
    Entity::Database db{};
    Entity::Init(&db);
    const bool loaded = Entity::Load(&db, input);
    const bool matches = loaded && db.bodies.size == bodies &&
        db.colliders.size == colliders && db.joints.size == joints;
    Entity::Cleanup(&db);
    return matches;
}

int main(int argc, char** argv) {
    if (argc == 1) {
        // No working-directory or graphics dependencies for built-in projects.
        std::istringstream domino(Starters::domino);
        std::istringstream walker(Starters::theoJansen);
        std::istringstream crank(Starters::crank);
        if (!checkScene(domino, 44, 46, 5)) return 1;
        if (!checkScene(walker, 17, 17, 32)) return 2;
        if (!checkScene(crank, 5, 5, 5)) return 3;
    }
    for (int i = 1; i < argc; ++i) {
        std::ifstream file(argv[i]);
        int bodies, colliders, joints;
        if (!(file >> bodies >> colliders >> joints)) return 1;
        file.seekg(0);
        if (!checkScene(file, bodies, colliders, joints)) {
            std::cerr << "Failed to load " << argv[i] << '\n';
            return 1;
        }
    }
    return 0;
}
