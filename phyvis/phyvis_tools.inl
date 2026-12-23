// Included by phyvis.cpp inside namespace Phyvis. The palette, popup and
// keyboard all use this list and the same transition into an editing mode.
enum Glyph {
    Pointer, Hand, Body, Collider, Link, Pivot,
    Circle, Box, Polygon, Distance, Motor, Hinge, Piston, Spring, Swatch,
    CollapseTools, ExpandTools
};

struct Tool {
    ToolType type;
    EditorState state;
    const char* label;
    char key;
    Glyph icon;
};

static const Tool toolList[] = {
    { TOOL_TYPE_SELECT,       EDITOR_STATE_EDIT_BODY,    "Select",       'V', Pointer },
    { TOOL_TYPE_MOVE_CAMERA,  EDITOR_STATE_MOVE_CAMERA,  "Pan",          'H', Hand },
    { TOOL_TYPE_ADD_BODY,     EDITOR_STATE_ADD_BODY,     "Add body",     'B', Body },
    { TOOL_TYPE_ADD_COLLIDER, EDITOR_STATE_ADD_COLLIDER, "Add collider", 'C', Collider },
    { TOOL_TYPE_ADD_JOINT,    EDITOR_STATE_ADD_JOINT,    "Add joint",    'J', Link },
    { TOOL_TYPE_EDIT_JOINT,   EDITOR_STATE_EDIT_JOINT,   "Edit joint",   'E', Pivot }
};

static const Tool& ActiveTool(const Context* context) {
    for (const auto& tool : toolList)
        if (tool.type == context->toolsConfig.toolType) return tool;
    return toolList[0];
}

static void SelectTool(Context* context, ToolType type) {
    context->toolsConfig.toolType = type;
    context->editorState = ActiveTool(context).state;
    context->selectedJoint = -1;
    context->placement = {};
    if (type == TOOL_TYPE_ADD_COLLIDER && context->selectedBodies.getSize() == 1)
        context->placement.target = Entity::GetBody(&context->database, context->selectedBodies[0]);
}

static void HandleToolShortcuts(Context* context) {
    if (ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false)) {
        SelectTool(context, TOOL_TYPE_SELECT);
        return;
    }
    for (const auto& tool : toolList) {
        if (ImGui::IsKeyPressed(tool.key, false)) {
            SelectTool(context, tool.type);
            return;
        }
    }

    // A remapped key or a tap between frames can deliver only the character.
    // Ignore repeat characters from keys already handled on press.
    for (ImWchar ch : ImGui::GetIO().InputCharacters) {
        if (!ch) break;
        if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
        for (const auto& tool : toolList) {
            if (ch == tool.key && !ImGui::IsKeyDown(ch) && !ImGui::IsKeyReleased(ch)) {
                SelectTool(context, tool.type);
                return;
            }
        }
    }
}

static float ToolsWidth(const Context* context, float width) {
    if (IsSimulating(context->editorState)) return 0;
    if (context->toolsCollapsed) return 56;
    return width < 960 ? 188 : 212;
}

// Small line icons drawn in logical pixels, without an icon font dependency.
static void DrawGlyph(Glyph glyph, ImVec2 center, ImU32 ink) {
    ImDrawList* draw = ImGui::GetWindowDrawList();
    auto p = [=](float x, float y) { return ImVec2(center.x + x, center.y + y); };
    auto line = [&](float x, float y, float x2, float y2) {
        draw->AddLine(p(x,y), p(x2,y2), ink, 1.6f);
    };
    auto ring = [&](float x, float y, float r) {
        draw->AddCircle(p(x,y), r, ink, 20, 1.6f);
    };
    switch (glyph) {
    case CollapseTools:
    case ExpandTools:
        for (int x : {-4, 4}) {
            const int d = glyph == ExpandTools ? 1 : -1;
            line(x - 2*d, -5, x + 3*d, 0);
            line(x + 3*d, 0, x - 2*d, 5);
        }
        break;
    case Pointer:
        line(-6,-8,7,1); line(7,1,1,2); line(1,2,-2,8); line(-2,8,-6,-8);
        break;
    case Hand:
        line(-8,0,8,0); line(0,-8,0,8);
        for (int s : {-1,1}) {
            line(8*s,0,5*s,-3); line(8*s,0,5*s,3);
            line(0,8*s,-3,5*s); line(0,8*s,3,5*s);
        }
        break;
    case Body:
        ring(-2,-2,6); line(6,1,6,9); line(2,5,10,5);
        break;
    case Collider:
        draw->AddRect(p(-9,-6),p(3,6),ink,1,15,1.5f); ring(4,0,5);
        break;
    case Link:
        ring(-6,5,3); ring(6,-5,3); line(-4,3,4,-3);
        break;
    case Pivot:
        ring(0,0,5); line(-9,0,9,0); line(0,-9,0,9);
        break;
    case Circle: ring(0,0,8); break;
    case Box: draw->AddRect(p(-9,-6),p(9,6),ink,1,15,1.6f); break;
    case Polygon:
        line(-9,-2,-1,-8); line(-1,-8,8,-4); line(8,-4,6,7);
        line(6,7,-6,7); line(-6,7,-9,-2);
        break;
    case Distance: ring(-8,0,2.5f); ring(8,0,2.5f); line(-5,0,5,0); break;
    case Motor:
        ring(0,0,7); draw->AddTriangleFilled(p(3,-10),p(9,-4),p(2,-3),ink); break;
    case Hinge: line(-9,5,-3,0); line(3,0,9,5); ring(0,-2,3); break;
    case Piston:
        draw->AddRect(p(-6,-4),p(3,4),ink,0,15,1.6f); line(3,0,10,0); line(-10,0,-6,0); break;
    case Spring:
        line(-10,0,-7,0); line(-7,0,-5,-5); line(-5,-5,-2,5);
        line(-2,5,2,-5); line(2,-5,5,5); line(5,5,7,0); line(7,0,10,0);
        break;
    case Swatch: draw->AddCircleFilled(center, 5, ink, 16); break;
    }
}

static bool ToolButton(const char* label, Glyph glyph, bool selected, float width,
                       char key = 0, bool stacked = false, const Render::Color* swatch = nullptr) {
    const float height = stacked ? 50 : 30;
    const bool clicked = ImGui::InvisibleButton(label, ImVec2(width, height));
    const bool hover = ImGui::IsItemHovered();
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    const ImU32 ink = selected ? ImColor(theme->accent) : ImColor(theme->text);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    if (selected || hover || stacked)
        draw->AddRectFilled(a, b, selected ? ImColor(Mix(theme->surface, theme->accent, 0.16f)) :
            hover ? ImColor(Mix(theme->surface, theme->text, 0.12f)) : ImColor(Mix(theme->surface, theme->text, 0.06f)), 5);
    if (selected) draw->AddRect(a, b, ImColor(Mix(theme->surface, theme->accent, 0.6f)), 5);
    const float mid = (a.x + b.x) / 2;
    DrawGlyph(glyph, ImVec2(stacked ? mid : a.x + 19, a.y + 15),
        swatch ? ImU32(ImColor(swatch->r, swatch->g, swatch->b)) : ink);
    const float x = stacked ? mid - ImGui::CalcTextSize(label).x / 2 : a.x + 38;
    draw->AddText(ImVec2(x, a.y + (stacked ? 27 : 6)), ink, label);
    if (key) {
        const char text[] = { key, 0 };
        draw->AddRect(ImVec2(b.x - 28, a.y + 5), ImVec2(b.x - 8, a.y + 25), ImColor(theme->divider), 4);
        draw->AddText(ImVec2(b.x - 18 - ImGui::CalcTextSize(text).x / 2, a.y + 6), ImColor(theme->subdued), text);
    }
    return clicked;
}

static bool ToolButtons(Context* context, bool popup) {
    const bool collapsed = !popup && context->toolsCollapsed;
    const bool compact = !popup && ImGui::GetIO().DisplaySize.y < 620;
    const float width = popup ? 184 : ImGui::GetContentRegionAvailWidth();
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6, 3));
    const Tool* clicked = nullptr;
    int index = 0;
    for (const Tool& tool : toolList) {
        const bool active = context->toolsConfig.toolType == tool.type;
        if (collapsed || compact) {
            if (collapsed) {
                if (tool.type == TOOL_TYPE_ADD_BODY || tool.type == TOOL_TYPE_EDIT_JOINT) {
                    ImGui::Spacing();
                    ImGui::Separator();
                    ImGui::Spacing();
                }
            } else if (index++ % 3) ImGui::SameLine();
            const ImVec2 size = collapsed ? ImVec2(width, 40) : ImVec2((width - 12) / 3, 30);
            ImGui::PushStyleColor(ImGuiCol_Button, active ? ImColor(Mix(theme->surface, theme->accent, 0.18f)) : ImColor(Mix(theme->surface, theme->text, 0.07f)));
            ImGui::PushID(tool.label);
            if (ImGui::Button("##Tool", size)) clicked = &tool;
            ImGui::PopID();
            ImGui::PopStyleColor();
            const ImVec2 a = ImGui::GetItemRectMin();
            if (collapsed && active)
                ImGui::GetWindowDrawList()->AddRect(a, ImGui::GetItemRectMax(), ImColor(theme->accent), 5);
            DrawGlyph(tool.icon, ImVec2(a.x + size.x / 2, a.y + size.y / 2), ImColor(active ? theme->accent : theme->subdued));
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s  [%c]", tool.label, tool.key);
            continue;
        }
        if (tool.type == TOOL_TYPE_ADD_BODY || tool.type == TOOL_TYPE_EDIT_JOINT) {
            if (popup || ImGui::GetIO().DisplaySize.y < 680) ImGui::Separator();
            else ImGui::TextDisabled(tool.type == TOOL_TYPE_ADD_BODY ? "CREATE" : "MODIFY");
        } else if (tool.type == TOOL_TYPE_SELECT && !popup && ImGui::GetIO().DisplaySize.y >= 680) {
            ImGui::TextDisabled("NAVIGATE");
        }
        if (ToolButton(tool.label, tool.icon, active, width, tool.key)) clicked = &tool;
    }
    ImGui::PopStyleVar();
    if (clicked) SelectTool(context, clicked->type);
    return clicked != nullptr;
}

static bool ValidPolygon(const Placement& draft) {
    if (draft.vertexCount < 3) return false;
    const ftVector2 edge = draft.vertices[1] - draft.vertices[0];
    for (int i = 2; i < draft.vertexCount; ++i)
        if (edge.cross(draft.vertices[i] - draft.vertices[0]) != 0) return true;
    return false;
}

static int JointSteps(Entity::JointType type) {
    if (type == Entity::JOINT_TYPE_DYNAMO) return 2;
    if (type == Entity::JOINT_TYPE_DISTANCE || type == Entity::JOINT_TYPE_SPRING) return 4;
    return 3;
}

static const char* ToolHint(const Context* context) {
    const Placement& draft = context->placement;
    const ToolsConfig& config = context->toolsConfig;
    switch (context->editorState) {
    case EDITOR_STATE_ADD_JOINT:
        if (draft.bodyCount == 0) return "Click the first body.";
        if (draft.bodyCount == 1) return "Click a different body.";
        if (JointSteps(config.jointType) == 3) return "Click to place the joint anchor.";
        return draft.hasAnchor ? "Place the second anchor." : "Place the first anchor.";
    case EDITOR_STATE_ADD_BODY:
    case EDITOR_STATE_ADD_COLLIDER:
        if (config.shapeType == Entity::SHAPE_TYPE_POLYGON) {
            if (draft.vertexCount == Placement::maxVertices) return ValidPolygon(draft) ? "Right-click to finish." : "Invalid polygon. Press Esc to cancel.";
            if (ValidPolygon(draft)) return "Add vertices or right-click to finish.";
            return "Click three or more corners to draw a polygon.";
        }
        return config.shapeType == Entity::SHAPE_TYPE_CIRCLE ?
            "Drag from the center to set the radius." : "Drag between opposite corners.";
    case EDITOR_STATE_EDIT_BODY: return "Click a body center or drag a selection box. Shift adds to the selection.";
    case EDITOR_STATE_MOVE_CAMERA: return "Drag to pan. Scroll to zoom. Press Home to fit the scene.";
    case EDITOR_STATE_EDIT_JOINT: return "Click a joint marker to inspect its properties.";
    case EDITOR_STATE_TRANSLATE_BODY: return "Drag to move the selection.";
    case EDITOR_STATE_ROTATE_BODY: return "Drag to rotate the selection.";
    case EDITOR_STATE_COPY_BODY: return "Click to place the copy.";
    case EDITOR_STATE_SWIPE_COPY: return "Scroll to adjust the count. Click to place the copies.";
    default: return "Edit joint properties in the Inspector.";
    }
}

static void ShapeOptions(Context* context) {
    auto& tools = context->toolsConfig;
    auto& draft = context->placement;
    ImGui::TextDisabled("SHAPE");
    const float third = (ImGui::GetContentRegionAvailWidth() - 8) / 3;
    const char* labels[] = { "Circle", "Box", "Polygon" };
    const Glyph icons[] = { Circle, Box, Polygon };
    for (int i = 0; i < Entity::SHAPE_TYPE_TOTAL; ++i) {
        if (i) ImGui::SameLine(0, 4);
        if (ToolButton(labels[i], icons[i], tools.shapeType == i, third, 0, true) && tools.shapeType != i) {
            tools.shapeType = static_cast<Entity::ShapeType>(i);
            draft.vertexCount = 0;
        }
    }
    if (tools.toolType == TOOL_TYPE_ADD_BODY) {
        ImGui::Spacing();
        ImGui::TextDisabled("BODY TYPE");
        for (int i = 0; i < Entity::BODY_TYPE_TOTAL; ++i) {
            if (ToolButton(Entity::BODY_TYPE_LABELS[i], Swatch, tools.bodyType == i,
                           ImGui::GetContentRegionAvailWidth(), 0, false, &context->style.bodyColors[i]))
                tools.bodyType = static_cast<Entity::BodyType>(i);
        }
    } else {
        ImGui::TextDisabled("TARGET");
        if (draft.target) {
            ImGui::Text("%.20s", draft.target->alias);
            Hint(draft.target->alias);
        } else {
            ImGui::Text("New %s body", Entity::BODY_TYPE_LABELS[tools.bodyType]);
        }
        if (!draft.vertexCount) ImGui::TextWrapped("Right-click a body to attach the shape to it.");
    }
    if (draft.vertexCount) ImGui::TextDisabled("%d %s", draft.vertexCount, draft.vertexCount == 1 ? "vertex" : "vertices");
}

static void JointOptions(Context* context) {
    auto& type = context->toolsConfig.jointType;
    auto& draft = context->placement;
    ImGui::TextDisabled("JOINT TYPE");
    const Glyph icons[] = { Distance, Motor, Hinge, Piston, Spring };
    const char* descriptions[] = {
        "Keep two anchors a fixed distance apart.", "Drive relative rotation with a motor.",
        "Rotate about a shared pivot.", "Slide along an axis.", "Connect two anchors with a spring."
    };
    for (int i = 0; i < Entity::JOINT_TYPE_TOTAL; ++i) {
        if (ToolButton(Entity::JOINT_TYPE_LABELS[i], icons[i], type == i, ImGui::GetContentRegionAvailWidth()) && type != i) {
            type = static_cast<Entity::JointType>(i);
            draft = {};
        }
        Hint(descriptions[i]);
    }
    const int step = draft.bodyCount + (draft.hasAnchor ? 1 : 0);
    const int count = JointSteps(type);
    ImGui::Spacing();
    ImGui::TextColored(theme->accent, "Step %d of %d", step + 1, count);
    const float segment = (ImGui::GetContentRegionAvailWidth() + 4) / count;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    for (int i = 0; i < count; ++i) {
        const float x = origin.x + segment * i;
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(x, origin.y), ImVec2(x + segment - 4, origin.y + 3),
            ImColor(i <= step ? theme->accent : theme->divider), 1);
    }
    ImGui::Dummy(ImVec2(0, 5));
}

static SelectAction ExpandedTools(Context* context) {
    ImGui::BeginChild("Palette");
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 3));
    ToolButtons(context, false);
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();
    SelectAction action = SELECT_ACTION_NONE;
    switch (context->toolsConfig.toolType) {
    case TOOL_TYPE_ADD_BODY:
    case TOOL_TYPE_ADD_COLLIDER: ShapeOptions(context); break;
    case TOOL_TYPE_ADD_JOINT: JointOptions(context); break;
    case TOOL_TYPE_SELECT:
        if (context->editorState == EDITOR_STATE_EDIT_BODY && context->selectedBodies.getSize()) {
            ImGui::TextDisabled("SELECTION (%d)", context->selectedBodies.getSize());
            action = SelectActionGUI();
        }
        break;
    case TOOL_TYPE_EDIT_JOINT:
        if (context->selectedJoint != -1) {
            const auto* joint = Entity::GetJoint(&context->database, context->selectedJoint);
            ImGui::TextDisabled("%s", Entity::JOINT_TYPE_LABELS[joint->jointType]);
            ImGui::Text("%.20s", joint->alias);
            if (ImGui::Button("Show properties", ImVec2(-1, 28))) {
                context->showInspector = true;
                context->showConfig = false;
            }
        }
        break;
    default: break;
    }
    ImGui::Spacing();
    ImGui::TextWrapped("%s", ToolHint(context));
    if (context->editorState != EDITOR_STATE_EDIT_BODY && ImGui::GetIO().DisplaySize.y >= 520)
        ImGui::TextDisabled("Esc   Return to Select");
    ImGui::PopStyleVar();
    ImGui::EndChild();
    return action;
}

static SelectAction ToolsPanel(Context* context) {
    const ImVec2 size = ImGui::GetIO().DisplaySize;
    const float width = ToolsWidth(context, size.x);
    if (!width) return SELECT_ACTION_NONE;
    const bool collapsed = context->toolsCollapsed;
    BeginPanel("##Tools", ImVec2(0, toolbarHeight), ImVec2(width, size.y - toolbarHeight - statusHeight),
               ImVec2(collapsed ? 8 : 12, 12));
    ImGui::GetWindowDrawList()->AddLine(ImVec2(width - 1, toolbarHeight),
        ImVec2(width - 1, size.y - statusHeight), ImColor(theme->divider));

    // Keep the toggle visible even when the tool options scroll.
    const float buttonWidth = collapsed ? ImGui::GetContentRegionAvailWidth() : 32;
    if (!collapsed) {
        ImGui::PushFont(headingFont);
        ImGui::TextUnformatted(size.y < 620 ? ActiveTool(context).label : "Tools");
        ImGui::PopFont();
        ImGui::SameLine(width - 12 - buttonWidth);
    }
    const bool toggle = ImGui::Button("##ToggleTools", ImVec2(buttonWidth, 24));
    const ImVec2 a = ImGui::GetItemRectMin();
    DrawGlyph(collapsed ? ExpandTools : CollapseTools, ImVec2(a.x + buttonWidth / 2, a.y + 12), ImColor(theme->text));
    Hint(collapsed ? "Expand tools" : "Collapse tools");

    SelectAction action = SELECT_ACTION_NONE;
    if (collapsed) ToolButtons(context, false);
    else action = ExpandedTools(context);
    EndPanel();
    if (toggle) context->toolsCollapsed = !collapsed;
    return action;
}
