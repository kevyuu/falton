// Canvas interaction for creation tools. All positions stored across frames
// are world coordinates, so a pan or zoom never moves a pending anchor.
static Entity::Body* PickBody(Context* context, ftVector2 point) {
    int id;
    auto* db = &context->database;
    if (Entity::PointQueryBody(db, point, 10 / context->camera.scale, &id))
        return Entity::GetBody(db, id);
    if (Entity::PointQueryCollider(db, point, &id))
        return Entity::GetCollider(db, id)->body;
    return nullptr;
}

static void JointPlacement(Context* context, const MouseInput& mouse, bool overCanvas) {
    auto& draft = context->placement;
    auto* db = &context->database;
    const auto type = context->toolsConfig.jointType;
    const int steps = JointSteps(type);
    ftVector2 centers[2];
    for (int i = 0; i < draft.bodyCount; ++i) {
        HighlightBody(context, draft.bodies[i], context->style.hightlightColors[
            i ? Style::HIGHLIGHT_COLOR_JOINT_BODY_B : Style::HIGHLIGHT_COLOR_JOINT_BODY_A]);
        centers[i] = WorldToScreenSpace(&context->camera, Entity::GetBody(db, draft.bodies[i])->transform.center);
        Overlay::ReferencePoint(centers[i]);
    }
    if (!overCanvas) return;
    const ftVector2 cursor = WorldToScreenSpace(&context->camera, mouse.worldPos);
    if (draft.bodyCount == 1) Overlay::JointToBodyLinkA(cursor, centers[0]);
    if (draft.bodyCount == 2) {
        const ftVector2 first = draft.hasAnchor ? WorldToScreenSpace(&context->camera, draft.firstAnchor) : cursor;
        Overlay::JointToBodyLinkA(first, centers[0]);
        Overlay::JointToBodyLinkB(cursor, centers[1]);
        if (draft.hasAnchor) {
            Overlay::ReferencePoint(first);
            if ((cursor - first).magnitude() > 40) {
                if (type == Entity::JOINT_TYPE_SPRING) Overlay::SpringJointLink(first, cursor, 0.1f);
                else Overlay::DistanceJointLink(first, cursor);
            } else {
                Overlay::JointToBodyLinkA(first, cursor);
            }
        }
        if (type == Entity::JOINT_TYPE_HINGE) Overlay::HingeSigil(cursor);
        else if (type == Entity::JOINT_TYPE_PISTON) Overlay::PistonSigil(cursor);
        else Overlay::ReferencePoint(cursor);
    }
    if (!mouse.isReleased[MouseInput::LEFT_BUTTON]) return;
    if (draft.bodyCount < 2) {
        const auto* body = PickBody(context, mouse.worldPos);
        if (!body || body->bodyID == draft.bodies[0]) return;
        draft.bodies[draft.bodyCount++] = body->bodyID;
        if (draft.bodyCount < 2 || steps > 2) return;
    } else if (steps == 4 && !draft.hasAnchor) {
        draft.firstAnchor = mouse.worldPos;
        draft.hasAnchor = true;
        return;
    }

    const int a = draft.bodies[0], b = draft.bodies[1];
    const ftVector2 localA = Entity::GetBody(db, a)->transform.invTransform(
        draft.hasAnchor ? draft.firstAnchor : mouse.worldPos);
    const ftVector2 localB = Entity::GetBody(db, b)->transform.invTransform(mouse.worldPos);
    switch (type) {
    case Entity::JOINT_TYPE_DYNAMO: Entity::CreateDynamoJoint(db, a, b, 0, 0); break;
    case Entity::JOINT_TYPE_HINGE: Entity::CreateHingeJoint(db, a, b, mouse.worldPos); break;
    case Entity::JOINT_TYPE_PISTON: Entity::CreatePistonJoint(db, a, b, localA, localB, ftVector2(1, 1).unit()); break;
    case Entity::JOINT_TYPE_DISTANCE: Entity::CreateDistanceJoint(db, a, b, localA, localB); break;
    case Entity::JOINT_TYPE_SPRING: {
        const int id = Entity::CreateSpringJoint(db, a, b, localA, localB);
        auto& spring = Entity::GetJoint(db, id)->spring;
        spring.restLength = -1;
        spring.stiffness = 1;
        break;
    }
    default: break;
    }
    draft = {};
}

static void ShapePlacement(Context* context, const MouseInput& mouse, bool overCanvas) {
    auto& draft = context->placement;
    const auto& tools = context->toolsConfig;
    const bool attach = tools.toolType == TOOL_TYPE_ADD_COLLIDER;
    const bool rightClick = mouse.isReleased[MouseInput::RIGHT_BUTTON];
    const bool leftClick = mouse.isReleased[MouseInput::LEFT_BUTTON];
    if (attach && rightClick && draft.vertexCount == 0) {
        draft.target = PickBody(context, mouse.worldPos);
        return;
    }
    if (draft.target) {
        ftAABB box = GetBodyAABB(draft.target);
        Overlay::SelectBox(WorldToScreenSpace(&context->camera, box.min), WorldToScreenSpace(&context->camera, box.max));
    }
    const Render::Color color = context->style.bodyColors[draft.target ? draft.target->bodyType : tools.bodyType];
    const ftVector2 origin = mouse.clickWorldPos[MouseInput::LEFT_BUTTON];
    ftVector2 delta = mouse.worldPos - origin;
    ftVector2 center;
    float angle = 0, mass = 1;
    ftShape* shape = nullptr;
    if (tools.shapeType == Entity::SHAPE_TYPE_POLYGON) {
        if (leftClick && draft.vertexCount < Placement::maxVertices) {
            bool duplicate = false;
            for (int i = 0; i < draft.vertexCount; ++i)
                if (draft.vertices[i] == mouse.worldPos) duplicate = true;
            if (!duplicate) draft.vertices[draft.vertexCount++] = mouse.worldPos;
        }
        for (int i = 0; i < draft.vertexCount; ++i) {
            const ftVector2 vertex = draft.vertices[i];
            Overlay::ReferencePoint(WorldToScreenSpace(&context->camera, vertex));
            if (i) Render::DrawLine(&context->renderContext, draft.vertices[i - 1], vertex, color);
        }
        if (overCanvas && draft.vertexCount > 0) {
            Render::DrawLine(&context->renderContext, draft.vertices[draft.vertexCount - 1], mouse.worldPos, color);
            if (draft.vertexCount > 1) Render::DrawLine(&context->renderContext, mouse.worldPos, draft.vertices[0], color);
        }
        if (!rightClick || !ValidPolygon(draft)) return;
        auto* polygon = ftPolygon::create(draft.vertexCount, draft.vertices);
        const auto properties = ftMassComputer::computeForPolygon(*polygon, 1, {0, 0});
        center = properties.centerOfMass;
        if (!attach) mass = properties.mass;
        for (int i = 0; i < polygon->numVertex; ++i) polygon->vertices[i] -= center;
        shape = polygon;
        draft.vertexCount = 0;
    } else if (tools.shapeType == Entity::SHAPE_TYPE_CIRCLE) {
        const float radius = delta.magnitude();
        if (mouse.isDragging[MouseInput::LEFT_BUTTON])
            Render::DrawOutlineCircle(&context->renderContext, origin, radius, color);
        if (!leftClick || radius == 0) return;
        center = origin;
        angle = ftRotation::Direction(delta).angle;
        shape = ftCircle::create(radius);
    } else {
        if (ImGui::GetIO().KeyShift) delta.x = delta.x * delta.y < 0 ? -delta.y : delta.y;
        center = origin + delta / 2;
        if (mouse.isDragging[MouseInput::LEFT_BUTTON])
            Render::DrawOutlineRect(&context->renderContext, origin, origin + delta, color);
        if (!leftClick || delta.x == 0 || delta.y == 0) return;
        shape = ftPolygon::createBox({-delta.x / 2, delta.y / 2}, {delta.x / 2, -delta.y / 2});
    }

    auto* body = draft.target;
    if (!body) {
        // A free collider starts a compound body. Keep it targeted for subsequent shapes.
        const ftVector2 position = attach && tools.shapeType == Entity::SHAPE_TYPE_CIRCLE ? mouse.worldPos : center;
        int id = Entity::AddBody(&context->database, ftTransform(position, angle));
        body = Entity::GetBody(&context->database, id);
        body->bodyType = tools.bodyType;
        body->mass = mass;
        if (attach) draft.target = body;
    }
    Entity::AddCollider(&context->database, body->bodyID,
        ftTransform(body->transform.invTransform(center), angle - body->transform.rotation.angle), shape);
}
