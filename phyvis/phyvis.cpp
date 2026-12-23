#include "phyvis.h"
#include "phyvis_overlay.h"
#include <IMGUI/imgui.h>
#include <IMGUI/imgui_internal.h>
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <chrono>
#include <algorithm>
#include <string>
#include <vector>

namespace Phyvis {

    static ftVector2 WorldToScreenSpace(const Camera* camera, ftVector2 point) {
        const ftVector2 offset = point - camera->center;
        return { (camera->halfWidth + offset.x) * camera->scale,
                 (camera->halfHeight - offset.y) * camera->scale };
    }

    static ftVector2 ScreenToWorldSpaceDir(const Camera* camera, ftVector2 direction) {
        return { direction.x / camera->scale, -direction.y / camera->scale };
    }

    static ftVector2 ScreenToWorldSpace(const Camera* camera, ftVector2 point) {
        return camera->center + ftVector2(point.x / camera->scale - camera->halfWidth,
                                          camera->halfHeight - point.y / camera->scale);
    }

    static void GetProjectionMat(const Camera* camera, float* projectionMat) {
        projectionMat[0] = 1 / camera->halfWidth;
        projectionMat[1] = 0.0f;
        projectionMat[2] = 0.0f;
        projectionMat[3] = 0.0f;

        projectionMat[4] = 0.0f;
        projectionMat[5] = 1 / camera->halfHeight;
        projectionMat[6] = 0.0f;
        projectionMat[7] = 0.0f;

        projectionMat[8] = 0.0f;
        projectionMat[9] = 0.0f;
        projectionMat[10] = 0.0f;
        projectionMat[11] = 0.0f;

        projectionMat[12] = -camera->center.x / camera->halfWidth;
        projectionMat[13] = -camera->center.y / camera->halfHeight;
        projectionMat[14] = 0.0f;
        projectionMat[15] = 1.0f;
    }


    // Keep UI layout and camera framing in the same logical pixels on scaled displays.
    static const float toolbarHeight = 56;
    static const float statusHeight = 38;
    static const ImGuiWindowFlags panelFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove
        | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse;
    static const ImVec4 accent = ImColor(90, 220, 196);
    static const ImVec4 subdued = ImColor(157, 175, 195);
    static const ImVec4 surface = ImColor(26, 34, 46);
    static const ImVec4 divider = ImColor(52, 65, 82);
    static ImFont* headingFont;
    static ImFont* labelFont;

    static float InspectorWidth(const Context* context, float width) {
        return context->showInspector ? ftMin(356, ftMax(320, width * 0.27f)) : 0;
    }

    static void SetupImGuiStyle() {
        ImGuiStyle& style = ImGui::GetStyle();
        style.WindowPadding = ImVec2(16, 14);
        style.FramePadding = ImVec2(8, 5);
        style.ItemSpacing = ImVec2(8, 7);
        style.ItemInnerSpacing = ImVec2(7, 5);
        style.WindowRounding = 5;
        style.FrameRounding = 4;
        style.ScrollbarSize = 12;
        style.ScrollbarRounding = 6;
        style.GrabMinSize = 10;
        style.GrabRounding = 3;

        ImVec4* colors = style.Colors;
        colors[ImGuiCol_Text] = ImColor(232, 239, 248);
        colors[ImGuiCol_TextDisabled] = subdued;
        colors[ImGuiCol_WindowBg] = surface;
        colors[ImGuiCol_ChildWindowBg] = surface;
        colors[ImGuiCol_PopupBg] = ImColor(32, 42, 56);
        colors[ImGuiCol_Border] = divider;
        colors[ImGuiCol_BorderShadow] = ImColor(0, 0, 0, 0);
        colors[ImGuiCol_TitleBg] = colors[ImGuiCol_TitleBgActive] = ImColor(40, 54, 71);
        colors[ImGuiCol_TitleBgCollapsed] = surface;
        colors[ImGuiCol_MenuBarBg] = surface;
        colors[ImGuiCol_FrameBg] = ImColor(15, 22, 32);
        colors[ImGuiCol_FrameBgHovered] = ImColor(36, 58, 74);
        colors[ImGuiCol_FrameBgActive] = ImColor(38, 69, 83);
        colors[ImGuiCol_ComboBg] = colors[ImGuiCol_PopupBg];
        colors[ImGuiCol_Button] = ImColor(45, 59, 77);
        colors[ImGuiCol_ButtonHovered] = ImColor(58, 80, 101);
        colors[ImGuiCol_ButtonActive] = ImColor(38, 87, 92);
        colors[ImGuiCol_Header] = ImColor(39, 57, 73);
        colors[ImGuiCol_HeaderHovered] = ImColor(46, 76, 92);
        colors[ImGuiCol_HeaderActive] = ImColor(39, 94, 96);
        colors[ImGuiCol_CheckMark] = colors[ImGuiCol_SliderGrab] = accent;
        colors[ImGuiCol_SliderGrabActive] = ImColor(153, 245, 227);
        colors[ImGuiCol_TextSelectedBg] = ImColor(38, 105, 118);
        colors[ImGuiCol_Column] = colors[ImGuiCol_ScrollbarBg] = divider;
        colors[ImGuiCol_ScrollbarGrab] = ImColor(83, 103, 126);
        colors[ImGuiCol_ScrollbarGrabHovered] = colors[ImGuiCol_ScrollbarGrabActive] = subdued;
        colors[ImGuiCol_PlotLines] = accent;
        colors[ImGuiCol_PlotLinesHovered] = ImColor(255, 192, 118);
        colors[ImGuiCol_ModalWindowDarkening] = ImColor(4, 8, 17, 164);

        // Use the system font when installed. The embedded ImGui font is the fallback.
        ImFontAtlas* fonts = ImGui::GetIO().Fonts;
        const char* windows = std::getenv("WINDIR");
        auto loadFont = [fonts, windows](const char* filename, float size) -> ImFont* {
            if (!windows) return nullptr;
            std::string path = std::string(windows) + "/Fonts/" + filename;
            FILE* file = fopen(path.c_str(), "rb");
            if (!file) return nullptr;
            fclose(file);
            return fonts->AddFontFromFileTTF(path.c_str(), size);
        };
        if (!loadFont("segoeui.ttf", 17)) fonts->AddFontDefault();
        labelFont = loadFont("seguisb.ttf", 17);
        headingFont = loadFont("seguisb.ttf", 23);
    }

    static void SectionTitle(const char* text) {
        ImGui::Spacing();
        ImGui::PushFont(labelFont);
        ImGui::TextColored(accent, "%s", text);
        ImGui::PopFont();
        ImGui::Separator();
    }

    static void BeginAccentButton() {
        ImGui::PushStyleColor(ImGuiCol_Text, ImColor(9, 36, 38));
        ImGui::PushStyleColor(ImGuiCol_Button, accent);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImColor(125, 236, 215));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImColor(65, 201, 177));
    }

	static void InitStyle(Style* style) {
        style->bodyColors[Entity::BODY_TYPE_STATIC] = { 0.98f, 0.69f, 0.39f, 1 };
        style->bodyColors[Entity::BODY_TYPE_KINEMATIC] = { 0.74f, 0.61f, 1, 1 };
        style->bodyColors[Entity::BODY_TYPE_DYNAMIC] = { 0.33f, 0.78f, 0.98f, 1 };
        style->gridColor = { 0.14f, 0.19f, 0.25f, 1 };

        style->hightlightColors[Style::HIGHLIGHT_COLOR_SELECT_BODY] = { 0.32f, 0.92f, 0.77f, 0.55f };
        style->hightlightColors[Style::HIGHLIGHT_COLOR_HOVER_BODY] = { 0.45f, 0.78f, 1, 0.24f };
		style->hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_A] = { 1.0f, 0.0f, 0.0f, 0.7f };
		style->hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_B] = { 0.0f, 1.0f, 0.0f, 0.7f };

		Overlay::g_Style.colors[Overlay::COLOR_ID_SELECTION] = { 0.87f, 0.46f, 0.03f, 1.0 };
		Overlay::g_Style.colors[Overlay::COLOR_ID_BODY_X_AXIS] = { 0.8f, 0.0f, 0.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_BODY_Y_AXIS] = { 0.0f, 0.8f, 0.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_SNAP] = { 1.0f, 1.0f, 1.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_SWIPE_COPY_LINE] = { 0.8f, 0.8f, 0.8f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_CONTACT] = { 0.4f, 0.6f, 0.4f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_REF_X_AXIS] = { 1.0f, 0.0f, 0.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_REF_Y_AXIS] = { 0.0f, 1.0f, 0.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_REF_POINT] = { 0.0f, 0.0f, 1.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_JOINT_SIGIL] = { 1.0f, 1.0f, 1.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_JOINT_LINK_A] = { 1.0f, 0.0f, 0.0f, 1.0f };
		Overlay::g_Style.colors[Overlay::COLOR_ID_JOINT_LINK_B] = { 0.0f, 1.0f, 0.0f, 1.0f };

		style->dashLength = 0.1f;
	}

    void Init(Context* context, GLFWwindow* window) {
		Overlay::Init();
        Render::Init(&context->renderContext);
        Entity::Init(&context->database);
		InitStyle(&context->style);

        strcpy(context->projectName, "NewProject");
        context->editorState = EDITOR_STATE_EDIT_BODY;
        context->toolsConfig.toolType = TOOL_TYPE_SELECT;
        context->toolsConfig.shapeType = Entity::SHAPE_TYPE_CIRCLE;
		context->toolsConfig.bodyType = Entity::BODY_TYPE_DYNAMIC;
		context->toolsConfig.jointType = Entity::JOINT_TYPE_HINGE;
        context->startPaused = false;
        context->selectedBodies.init(128);

        context->faltonInfo.selectedColliders.init(128);
		context->selectedJoint = -1;

		context->camera.center = { 0, 0 };
		context->camera.scale = 100;
        context->camera.fitRequested = true;

		context->window = window;

		context->gridSize = 1;

        SetupImGuiStyle();
    }

    static bool IsSimulating(EditorState state) {
        return state == EDITOR_STATE_SIMULATION_RUNNING || state == EDITOR_STATE_SIMULATION_PAUSED;
    }

    static void ShutdownFalton(Context* context) {
        // Inspector selections point into the runtime world.
        context->faltonInfo.selectedColliders.removeAll();
        context->physicsSystem.shutdown();
    }

    void Cleanup(Context* context) {
        if (IsSimulating(context->editorState)) ShutdownFalton(context);
        Render::Cleanup(&context->renderContext);
		Entity::Cleanup(&context->database);
		Overlay::Cleanup();
        context->selectedBodies.cleanup();
		context->faltonInfo.selectedColliders.cleanup();
    }

    static bool OverCanvas(Context* context);

    static bool ShortcutsEnabled() {
        return !ImGui::GetIO().WantCaptureKeyboard && !ImGui::IsAnyItemActive()
            && GImGui->OpenPopupStack.Size == 0;
    }

    static void Hint(const char* message) {
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", message);
    }

    static void BeginPanel(const char* id, ImVec2 pos, ImVec2 size, ImVec2 padding) {
        ImGui::SetNextWindowPos(pos, ImGuiSetCond_Always);
        ImGui::SetNextWindowSize(size, ImGuiSetCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, padding);
        ImGui::Begin(id, nullptr, panelFlags | ImGuiWindowFlags_NoScrollbar);
    }

    static void EndPanel() {
        ImGui::End();
        ImGui::PopStyleVar(2);
    }

    static bool MenuButton(const char* label, float width) {
        const bool clicked = ImGui::Button(label, ImVec2(width, 32));
        const ImVec2 p = ImGui::GetItemRectMax();
        ImGui::GetWindowDrawList()->AddTriangleFilled(ImVec2(p.x - 18, p.y - 18),
            ImVec2(p.x - 10, p.y - 18), ImVec2(p.x - 14, p.y - 14), ImColor(subdued));
        return clicked;
    }

    static const char* toolNames[] = { "Select", "Add body", "Add collider", "Edit joint", "Add joint", "Pan" };

    static void SelectTool(Context* context, ToolType tool) {
        static const EditorState states[] = {
            EDITOR_STATE_EDIT_BODY, EDITOR_STATE_ADD_BODY, EDITOR_STATE_ADD_COLLIDER,
            EDITOR_STATE_EDIT_JOINT, EDITOR_STATE_ADD_JOINT, EDITOR_STATE_MOVE_CAMERA
        };
        context->toolsConfig.toolType = tool;
        context->editorState = states[tool];
        context->selectedJoint = -1;
    }

    bool ToolsGUI(ToolsConfig* config) {
        ImGui::PushItemWidth(176);
        ImGui::Combo("Shape", (int*)&config->shapeType, Entity::SHAPE_TYPE_LABELS, Entity::SHAPE_TYPE_TOTAL);
        ImGui::Combo("Body", (int*)&config->bodyType, Entity::BODY_TYPE_LABELS, Entity::BODY_TYPE_TOTAL);
        ImGui::Combo("Joint", (int*)&config->jointType, Entity::JOINT_TYPE_LABELS, Entity::JOINT_TYPE_TOTAL);
        ImGui::PopItemWidth();
        ImGui::Separator();
        for (int i = 0; i < TOOL_TYPE_TOTAL; ++i) {
            if (i % 2) ImGui::SameLine();
            const bool selected = config->toolType == i;
            if (selected) ImGui::PushStyleColor(ImGuiCol_Text, accent);
            const bool clicked = ImGui::Button(toolNames[i], ImVec2(118, 30));
            if (selected) ImGui::PopStyleColor();
            if (clicked) {
                config->toolType = (ToolType)i;
                return true;
            }
        }
        return false;
    }

    static void OpenScene(Context* context, const char* name = nullptr) {
        context->selectedBodies.removeAll();
        SelectTool(context, TOOL_TYPE_SELECT);
        context->showConfig = true;
        Entity::Cleanup(&context->database);
        Entity::Init(&context->database);
        if (name) {
            const std::string path = std::string("./demo/") + name + ".pvs";
            Entity::Load(&context->database, path.c_str());
        }
        snprintf(context->projectName, sizeof(context->projectName), "%s", name ? name : "NewProject");
        context->camera.fitRequested = true;
    }

    static void ProjectDialogs(Context* context, bool save) {
        static std::vector<std::string> projects;
        static int selected = 0;
        if (context->openProject) {
            context->openProject = false;
            projects.clear();
            selected = 0;
            if (DIR* dir = opendir("./demo")) {
                while (dirent* entry = readdir(dir)) {
                    std::string name(entry->d_name);
                    const size_t dot = name.rfind('.');
                    if (dot > 0 && dot < sizeof(context->projectName) && name.substr(dot) == ".pvs")
                        projects.push_back(name);
                }
                closedir(dir);
            }
            std::sort(projects.begin(), projects.end());
            ImGui::OpenPopup("Open Project");
        }
        ImGui::SetNextWindowPosCenter(ImGuiSetCond_Appearing);
        if (ImGui::BeginPopupModal("Open Project", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            bool open = false;
            ImGui::TextDisabled("Select a scene from the demo folder");
            ImGui::BeginChild("Scenes", ImVec2(340, 232), true);
            if (projects.empty()) ImGui::TextWrapped("No .pvs scenes found in ./demo.");
            for (int i = 0; i < (int)projects.size(); ++i) {
                if (ImGui::Selectable(projects[i].c_str(), i == selected,
                    ImGuiSelectableFlags_DontClosePopups | ImGuiSelectableFlags_AllowDoubleClick)) {
                    selected = i;
                    open = ImGui::IsMouseDoubleClicked(0);
                }
            }
            ImGui::EndChild();
            if (!projects.empty()) {
                BeginAccentButton();
                open |= ImGui::Button("Open", ImVec2(166, 32)) || ImGui::IsKeyPressed(GLFW_KEY_ENTER, false);
                ImGui::PopStyleColor(4);
                if (open) {
                    const auto& file = projects[selected];
                    OpenScene(context, file.substr(0, file.size() - 4).c_str());
                    ImGui::CloseCurrentPopup();
                }
                ImGui::SameLine();
            }
            if (ImGui::Button("Cancel", ImVec2(166, 32)) || ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false))
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }

        static char name[sizeof(context->projectName)];
        if (save) {
            strcpy(name, context->projectName);
            ImGui::OpenPopup("Save Project");
        }
        ImGui::SetNextWindowPosCenter(ImGuiSetCond_Appearing);
        if (ImGui::BeginPopupModal("Save Project", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::TextDisabled("Project name");
            ImGui::PushItemWidth(340);
            ImGui::InputText("##name", name, sizeof(name));
            ImGui::PopItemWidth();
            if (name[0] && !strpbrk(name, "/\\:*?\"<>|")) {
                BeginAccentButton();
                if (ImGui::Button("Save", ImVec2(166, 32))) {
                    const std::string path = std::string("./demo/") + name + ".pvs";
                    Entity::Save(&context->database, path.c_str());
                    strcpy(context->projectName, name);
                    ImGui::CloseCurrentPopup();
                }
                ImGui::PopStyleColor(4);
                ImGui::SameLine();
            } else {
                ImGui::TextDisabled("Enter a valid file name.");
            }
            if (ImGui::Button("Cancel", ImVec2(166, 32)) || ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false))
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
    }

    void ControlsGUI(Context* context) {
        const bool active = IsSimulating(context->editorState);
        const bool playing = context->editorState == EDITOR_STATE_SIMULATION_RUNNING;
        const char* label = !active ? "    Play" : (playing ? "    Pause" : "    Resume");
        BeginAccentButton();
        const bool toggle = ImGui::Button(label, ImVec2(94, 32))
            || (ShortcutsEnabled() && ImGui::IsKeyPressed(GLFW_KEY_SPACE, false));
        ImGui::PopStyleColor(4);
        const ImVec2 start = ImGui::GetItemRectMin();
        const float x = start.x + (94 - ImGui::CalcTextSize(label).x) / 2 - 2;
        const float y = start.y + 16;
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const ImU32 ink = ImColor(9, 36, 38);
        if (playing) {
            draw->AddRectFilled(ImVec2(x, y - 5), ImVec2(x + 3, y + 5), ink);
            draw->AddRectFilled(ImVec2(x + 6, y - 5), ImVec2(x + 9, y + 5), ink);
        } else {
            draw->AddTriangleFilled(ImVec2(x, y - 6), ImVec2(x + 10, y), ImVec2(x, y + 6), ink);
        }
        Hint("Space to play or pause");
        if (toggle) {
            if (!active) {
                InitFalton(context);
                context->showConfig = false;
                context->editorState = context->startPaused ? EDITOR_STATE_SIMULATION_PAUSED
                                                           : EDITOR_STATE_SIMULATION_RUNNING;
            } else {
                context->editorState = playing ? EDITOR_STATE_SIMULATION_PAUSED
                                               : EDITOR_STATE_SIMULATION_RUNNING;
            }
        }

        const ImGuiButtonFlags disabled = active ? 0 : ImGuiButtonFlags_Disabled;
        if (!active) ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.45f);
        ImGui::SameLine();
        if (ImGui::ButtonEx("Restart", ImVec2(84, 32), disabled)) {
            ShutdownFalton(context);
            InitFalton(context);
        }
        ImGui::SameLine();
        if (ImGui::ButtonEx("Stop", ImVec2(66, 32), disabled)) {
            ShutdownFalton(context);
            SelectTool(context, TOOL_TYPE_SELECT);
            context->showConfig = true;
        }
        if (!active) ImGui::PopStyleVar();
    }

    static void EmptySceneGUI(Context* context, ImVec2 size) {
        const float x = (size.x - InspectorWidth(context, size.x) - 344) / 2;
        const float y = (size.y + toolbarHeight - statusHeight - 208) / 2;
        ImGui::SetNextWindowPos(ImVec2(x, y));
        ImGui::SetNextWindowSize(ImVec2(344, 208));
        ImGui::Begin("##Welcome", nullptr, panelFlags | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_ShowBorders);
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetWindowPos();
        draw->AddCircleFilled(ImVec2(p.x + 154, p.y + 43), 18, ImColor(86, 193, 245), 32);
        draw->AddRectFilled(ImVec2(p.x + 177, p.y + 31), ImVec2(p.x + 207, p.y + 61),
                            ImColor(255, 181, 104), 4);
        draw->AddLine(ImVec2(p.x + 116, p.y + 66), ImVec2(p.x + 228, p.y + 66), ImColor(accent), 2);
        ImGui::PushFont(headingFont);
        const char* title = "Empty scene";
        ImGui::SetCursorPos(ImVec2((344 - ImGui::CalcTextSize(title).x) / 2, 81));
        ImGui::TextUnformatted(title);
        ImGui::PopFont();
        const char* message = "Explore a demo or create your first body.";
        ImGui::SetCursorPos(ImVec2((344 - ImGui::CalcTextSize(message).x) / 2, 112));
        ImGui::TextDisabled("%s", message);
        ImGui::SetCursorPos(ImVec2(24, 151));
        BeginAccentButton();
        if (ImGui::Button("Open project", ImVec2(144, 34))) context->openProject = true;
        ImGui::PopStyleColor(4);
        ImGui::SameLine();
        if (ImGui::Button("Add body", ImVec2(144, 34))) SelectTool(context, TOOL_TYPE_ADD_BODY);
        ImGui::End();
    }

    void MenuBarGUI(Context* context) {
        const ImGuiIO& io = ImGui::GetIO();
        const float width = io.DisplaySize.x;
        const bool editing = !IsSimulating(context->editorState);
        const bool shortcuts = ShortcutsEnabled();
        if (editing && shortcuts && ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false))
            SelectTool(context, TOOL_TYPE_SELECT);

        BeginPanel("##Toolbar", ImVec2(0, 0), ImVec2(width, toolbarHeight), ImVec2(16, 12));
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddLine(ImVec2(0, toolbarHeight - 1), ImVec2(width, toolbarHeight - 1), ImColor(divider));
        if (width >= 900) {
            const ImVec2 a(21, 33), b(32, 19), c(43, 35);
            draw->AddLine(a, b, ImColor(accent), 3);
            draw->AddLine(b, c, ImColor(accent), 3);
            draw->AddCircleFilled(a, 5, ImColor(accent));
            draw->AddCircleFilled(b, 5, ImColor(accent));
            draw->AddCircleFilled(c, 5, ImColor(255, 183, 105));
            ImGui::PushFont(headingFont);
            ImGui::SetCursorPos(ImVec2(57, 16));
            ImGui::TextUnformatted("Phyvis");
            ImGui::PopFont();
            ImGui::SetCursorPos(ImVec2(142, 12));
        }

        if (MenuButton("Project    ", 88)) ImGui::OpenPopup("Project menu");
        ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMin().x, toolbarHeight - 4));
        bool save = false;
        if (ImGui::BeginPopup("Project menu")) {
            if (ImGui::MenuItem("New", nullptr, false, editing)) OpenScene(context);
            if (ImGui::MenuItem("Open", "Ctrl+O", false, editing)) context->openProject = true;
            save = ImGui::MenuItem("Save");
            if (ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false)) ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
        ImGui::SameLine();
        if (editing) {
            const bool middleClick = OverCanvas(context) && !io.MouseDownOwned[2] && ImGui::IsMouseReleased(2)
                && io.MouseDragMaxDistanceSqr[2] < io.MouseDragThreshold * io.MouseDragThreshold;
            const bool toolsClicked = MenuButton("Tools    ", 76);
            if (toolsClicked || middleClick) ImGui::OpenPopup("Tools menu");
            if (toolsClicked) ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMin().x, toolbarHeight - 4));
            Hint("Middle-click in the scene to choose a tool");
            if (ImGui::BeginPopup("Tools menu")) {
                if (ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false)) ImGui::CloseCurrentPopup();
                if (ToolsGUI(&context->toolsConfig)) {
                    SelectTool(context, context->toolsConfig.toolType);
                    ImGui::CloseCurrentPopup();
                }
                ImGui::EndPopup();
            }
            if (shortcuts && io.KeyCtrl && ImGui::IsKeyPressed(GLFW_KEY_O, false)) context->openProject = true;
        }
        ImGui::SetCursorPos(ImVec2(width / 2 - 130, 12));
        ControlsGUI(context);
        ImGui::SetCursorPos(ImVec2(width - 220, 12));
        if (ImGui::Button("Fit scene", ImVec2(94, 32)) ||
            (shortcuts && ImGui::IsKeyPressed(GLFW_KEY_HOME, false))) context->camera.fitRequested = true;
        Hint("Home to fit all bodies and joints");
        ImGui::SameLine();
        if (context->showInspector) ImGui::PushStyleColor(ImGuiCol_Text, accent);
        const bool toggleInspector = ImGui::Button("Inspector", ImVec2(102, 32));
        if (context->showInspector) ImGui::PopStyleColor();
        if (toggleInspector) context->showInspector = !context->showInspector;
        ProjectDialogs(context, save);
        EndPanel();

        if (!context->database.bodies.size && context->editorState == EDITOR_STATE_EDIT_BODY)
            EmptySceneGUI(context, io.DisplaySize);
    }

    static void ImGui_InputBitMask(const char* label, uint32* bitmask) {
        for (int i = 0; i < 32; ++i) {
            char checkBoxLabel[100];
            sprintf(checkBoxLabel, "###%s%d", label, i);
            bool isBitOn = (*bitmask >> i) & 0x0001;
            ImGui::Checkbox(checkBoxLabel, &isBitOn);
            if (isBitOn)
                *bitmask = (*bitmask) | (1u << i);
            else
                *bitmask = (*bitmask) & (~ (1u << i));
            
            if (i%8 != 7) ImGui::SameLine();

        }
    }

	static ftAABB GetBodyAABB(Entity::Body* body) {
		Entity::Collider* collider = body->collider;
		ftAABB sumAABB = ftAABB::Create(body->transform.center, body->transform.center);
		while (collider != nullptr) {
			ftAABB aabb = collider->shape->constructAABB(body->transform * collider->transform);
			sumAABB = ftAABB::combine(aabb, sumAABB);
			collider = collider->next;
		}
		return sumAABB;
	}

    static void StatusBarGUI(Context* context) {
        const ImVec2 size = ImGui::GetIO().DisplaySize;
        BeginPanel("##Status", ImVec2(0, size.y - statusHeight), ImVec2(size.x, statusHeight), ImVec2(16, 5));
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddLine(ImVec2(0, size.y - statusHeight), ImVec2(size.x, size.y - statusHeight), ImColor(divider));
        const bool paused = context->editorState == EDITOR_STATE_SIMULATION_PAUSED;
        const ImVec4 color = paused ? ImVec4(ImColor(255, 187, 105)) : accent;
        const char* tool = toolNames[context->toolsConfig.toolType];
        switch (context->editorState) {
        case EDITOR_STATE_SIMULATION_RUNNING: tool = "Running"; break;
        case EDITOR_STATE_SIMULATION_PAUSED: tool = "Paused"; break;
        case EDITOR_STATE_TRANSLATE_BODY: tool = "Move"; break;
        case EDITOR_STATE_ROTATE_BODY: tool = "Rotate"; break;
        case EDITOR_STATE_COPY_BODY: tool = "Copy"; break;
        case EDITOR_STATE_SWIPE_COPY: tool = "Swipe copy"; break;
        default: break;
        }
        draw->AddCircleFilled(ImVec2(21, size.y - statusHeight / 2), 4, ImColor(color));
        ImGui::SetCursorPos(ImVec2(35, 10));
        ImGui::TextColored(color, "%s", tool);
        if (!IsSimulating(context->editorState)) Hint("Esc to return to Select");
        ImGui::SameLine(134);
        ImGui::Text("%.19s%s", context->projectName, strlen(context->projectName) > 19 ? "..." : "");
        Hint(context->projectName);
        if (size.x >= 930) {
            ImGui::SameLine(316);
            const int bodies = context->database.bodies.size, joints = context->database.joints.size;
            ImGui::TextDisabled("%d %s    %d %s", bodies, bodies == 1 ? "body" : "bodies",
                                joints, joints == 1 ? "joint" : "joints");
        }
        if (size.x >= 1190) {
            ImGui::SameLine(502);
            if (OverCanvas(context)) {
                const ImVec2 mouse = ImGui::GetIO().MousePos;
                const ftVector2 point = ScreenToWorldSpace(&context->camera, { mouse.x, mouse.y });
                ImGui::TextDisabled("X  %.2f     Y  %.2f", point.x, point.y);
            } else {
                ImGui::TextDisabled("Wheel to zoom    Middle-drag to pan");
            }
        }
        ImGui::SetCursorPos(ImVec2(size.x - 346, 5));
        ImGui::Checkbox("Grid", &context->showGrid);
        ImGui::SameLine();
        ImGui::PushItemWidth(72);
        float spacing = context->gridSize;
        if (ImGui::InputFloat("##Grid size", &spacing, 0, 0, 3) && spacing > 0 && std::isfinite(spacing))
            context->gridSize = spacing;
        Hint("Grid spacing in world units. Ctrl + wheel adjusts spacing.");
        ImGui::PopItemWidth();
        ImGui::SameLine();
        ImGui::Checkbox("Guides", &context->showGuides);
        Hint("Show body axes, joint symbols and contact markers");
        ImGui::SameLine();
        ImGui::TextDisabled("%.3g px/u", context->camera.scale);
        Hint("Pixels per world unit. Use the wheel to zoom, middle-drag to pan.");
        EndPanel();
    }

	static void EditJointGUI(Context* context, Entity::Joint* joint) {
		if (ImGui::CollapsingHeader(joint->alias)) {
			switch(joint->jointType) {
				case Entity::JOINT_TYPE_HINGE:{
					ImGui::InputFloat("Torque Friction", &joint->hinge.torqueFriction);
					ImGui::InputFloat2("Anchor Position", (float*)&joint->hinge.anchorPoint);
					ImGui::Checkbox("Enable Limit", &joint->hinge.enableLimit);
					ImGui::InputFloat("Lower Limit", &joint->hinge.lowerLimit);
					ImGui::InputFloat("Upper Limit", &joint->hinge.upperLimit);
					break;
				}
				case Entity::JOINT_TYPE_DYNAMO: {
					ImGui::InputFloat("Target Rate", &joint->dynamo.targetRate);
					ImGui::InputFloat("Max Torque", &joint->dynamo.maxTorque);
					break;
				}
				case Entity::JOINT_TYPE_PISTON: {
					ImGui::InputFloat2("Local Anchor A", (float*) &joint->piston.localAnchorA);
					ImGui::InputFloat2("Local Anchor B", (float*) &joint->piston.localAnchorB);
					ImGui::InputFloat2("Axis", (float*) &joint->piston.axis);
					break;
				}
				case Entity::JOINT_TYPE_DISTANCE: {
					ImGui::InputFloat2("Local Anchor A", (float*)&joint->distance.localAnchorA);
					ImGui::InputFloat2("Local Anchor B", (float*)&joint->distance.localAnchorB);
					ImGui::Checkbox("##Is Custom Distance", &joint->distance.isCustomDistance);
					ImGui::SameLine();
					ImGui::InputFloat("Distance", &joint->distance.distance);
					break;
				}
				case Entity::JOINT_TYPE_SPRING: {
					ImGui::InputFloat2("Local Anchor A", (float*) &joint->spring.localAnchorA);
					ImGui::InputFloat2("Local Anchor B", (float*) &joint->spring.localAnchorB);
					ImGui::InputFloat("Rest Length", &joint->spring.restLength);
					ImGui::InputFloat("Stiffness", &joint->spring.stiffness);
					break;
				}
			}
			if (ImGui::Button("Delete")) {
				Entity::DeleteJoint(&context->database, joint->jointID);
				context->selectedJoint = -1;
                if (context->toolsConfig.toolType == TOOL_TYPE_EDIT_JOINT)
                    context->editorState = EDITOR_STATE_EDIT_JOINT;
			}
		}
	}

    void BodyInfoGUI(Context* context) {
        SectionTitle("Edit selected colliders");
        static bool s_changeFriction = false;
        static float s_massFriction = 0.0f;
        ImGui::Checkbox("##EnableFriction", &s_changeFriction); ImGui::SameLine();
        ImGui::InputFloat("Friction", &s_massFriction);

        static bool s_changeRestitution = false;
        static float s_massRestitution = 0.0f;
        ImGui::Checkbox("##EnableRestitution", &s_changeRestitution); ImGui::SameLine();
		ImGui::InputFloat("Restitution", &s_massRestitution);
		
		static bool s_changeGroup = false;
        static int s_massGroup = 0.0f;
        ImGui::Checkbox("##EnableGroup", &s_changeGroup); ImGui::SameLine();
        ImGui::InputInt("Group", &s_massGroup);

        if (ImGui::Button("Apply")) {
            for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
                int bodyID = context->selectedBodies[i];
				Entity::Body* body = Entity::GetBody(&context->database, bodyID);
				Entity::Collider* collider = body->collider;
				while (collider != nullptr) {
					if (s_changeFriction) collider->friction = s_massFriction;
					if (s_changeRestitution) collider->restitution = s_massRestitution;
					if (s_changeGroup) collider->group = s_massGroup;
					collider = collider->next;
				}
            }    
        }

        for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
            ImGui::PushID(bodyID);
            char headerTitle[544];
            snprintf(headerTitle, sizeof(headerTitle), "%s###Body%d", body->alias, bodyID);
            if (ImGui::CollapsingHeader(headerTitle)) {
                ImGui::Combo("Body Type", (int*) &body->bodyType, 
                            Entity::BODY_TYPE_LABELS, (int)Entity::BODY_TYPE_TOTAL);
                ImGui::InputText("Alias", body->alias, sizeof(body->alias)/ sizeof(char));

                bool isTransformBody = false;
                ftVector2 bodyPosition = body->transform.center;
                real bodyAngle = body->transform.rotation.angle;
                if (ImGui::InputFloat2("Position", (float*) &bodyPosition)) 
                    isTransformBody = true;
                if (ImGui::InputFloat("Angle", &bodyAngle))
                    isTransformBody = true;
                if(isTransformBody)
                    Entity::TransformBody(&context->database, body->bodyID, ftTransform(bodyPosition, bodyAngle));
                
                ImGui::InputFloat2("Velocity", (float*) &(body->velocity));
				ImGui::InputFloat("Mass", &(body->mass));
				ImGui::Checkbox("##setCenterOfMass", &body->isCustomCenterOfMass); ImGui::SameLine();
				ImGui::InputFloat2("Center of mass", (float*)&body->centerOfMass);

				auto listCollider = [body](Entity::Collider* collider) {
                    ImGui::PushID(collider);
					if (ImGui::CollapsingHeader(collider->alias)) {
						ImGui::PushItemWidth(0.30f * ImGui::GetContentRegionAvailWidth());
						ImGui::SliderFloat("##Friction", &collider->friction, 0.0f, 1.0f);
						ImGui::SameLine();
						ImGui::InputFloat("Friction", &collider->friction);

						ImGui::SliderFloat("##Restitution", &collider->restitution, 0.0f, 1.0f);
						ImGui::SameLine();
						ImGui::InputFloat("Restitution", &collider->restitution);
						ImGui::PopItemWidth();

						ImGui::InputInt("Group", (int*)&collider->group);

						char maskHexString[11];
						sprintf(maskHexString, "0x%x", collider->mask);
						ImGui::InputText("Mask", maskHexString, sizeof(maskHexString),
							ImGuiInputTextFlags_CharsHexadecimal | ImGuiInputTextFlags_CharsUppercase);
						sscanf(maskHexString, "0x%x", &collider->mask);
						ImGui_InputBitMask("Mask", &collider->mask);

						char categoryHexString[11];
						sprintf(categoryHexString, "0x%x", collider->category);
						ImGui::InputText("Category", categoryHexString, sizeof(categoryHexString),
							ImGuiInputTextFlags_CharsHexadecimal | ImGuiInputTextFlags_CharsUppercase);
						sscanf(categoryHexString, "0x%x", &collider->category);
						ImGui_InputBitMask("Category", &collider->category);

						ImGui::Text("Shape Info");
						ImGui::Separator();
						switch(collider->shape->shapeType) {
							case SHAPE_CIRCLE: {
								ftCircle* circle = (ftCircle*) collider->shape;
								ImGui::InputFloat("Radius",&circle->radius);
								break;
							}
							case SHAPE_POLYGON: {
								ftPolygon* polygon = (ftPolygon*) collider->shape;
								for (int j = 0; j < polygon->numVertex; ++j) {
									char labelLocal[20];
									char labelWorld[20];
									sprintf(labelLocal, "local vertex %d", j);
									sprintf(labelWorld, "world vertex %d", j);
									ImGui::InputFloat2(labelLocal, (float*)&polygon->vertices[j]);
									ftTransform transform = body->transform * collider->transform;
									ftVector2 worldCoord = transform * polygon->vertices[j];
									ftVector2 worldCoordBefore = worldCoord;
									ImGui::InputFloat2(labelWorld, (float*)&worldCoord);
									if (!(worldCoordBefore == worldCoord)) {
										polygon->vertices[j] = transform.invTransform(worldCoord);
									}
								}
								break;
							}
						}
					}
					
                    ImGui::PopID();
				};
				Entity::ForEveryColliderInBody(&context->database, bodyID, listCollider);

				auto listJoint = [context](Entity::Joint* joint) {
					EditJointGUI(context, joint);
				};
                Entity::ForEveryJointInBody(&context->database, bodyID, listJoint);
            }
            ImGui::PopID();
        }
    }

    void FaltonInfoGUI(FaltonInfo* faltonInfo) {
        SectionTitle("Simulation");
        ImGui::Text("Frame   %ld", faltonInfo->frameCount);
        constexpr int capacity = FaltonInfo::NUM_FRAMES_TO_RECORD;
        const int count = faltonInfo->frameCount < capacity ? (int)faltonInfo->frameCount : capacity;
        float total = 0;
        for (int i = 0; i < count; ++i) total += faltonInfo->frameTimes[i];
        ImGui::TextDisabled("Step time in microseconds");
        ImGui::PlotLines("##Step times", faltonInfo->frameTimes, capacity, faltonInfo->frameCount % capacity,
                         nullptr, 0, ftMax(1, faltonInfo->maxDuration), ImVec2(ImGui::GetContentRegionAvailWidth(), 90));
        ImGui::Text("Average  %.1f     Peak  %.0f", count ? total / count : 0, faltonInfo->maxDuration);
        Hint("Average over the last 100 frames and peak since playback started");
        SectionTitle("Selection");
        if (!faltonInfo->selectedColliders.getSize())
            ImGui::TextDisabled("Drag over bodies to inspect them.");
		for (int i = 0; i < faltonInfo->selectedColliders.getSize(); ++i) {
			ftCollider* faltonCollider = faltonInfo->selectedColliders[i];
			ftBody* body = faltonCollider->body;
			Entity::Body* editorBody = (Entity::Body*) body->userdata;
			ImGui::PushID(i);
			if (ImGui::CollapsingHeader(editorBody->alias)) {
				ImGui::InputFloat2("Position", (float*) &(body->transform.center), 3);
				ImGui::InputFloat3("Rotation", (float*)&body->transform.rotation, 2);
                Hint("Cosine, sine and angle");
				ImGui::InputFloat2("Velocity", (float*) &(body->velocity));
				ImGui::InputFloat("Angular Velocity", &body->angularVelocity);
				ImGui::InputFloat2("Center of Mass", (float*) &(body->centerOfMass));
				ImGui::InputInt("Body Type",(int*) &body->bodyType);
				ImGui::InputInt("Activation State", (int*) &body->activationState);
				ImGui::InputFloat("Mass", &body->mass);
				ImGui::InputFloat("Inverse Mass", &body->inverseMass);
				ImGui::InputFloat("Moment", &body->moment);
				ImGui::InputFloat("Inverse Moment", &body->inverseMoment);
				int colliderNumber = 0;
                const auto listColliderInfo = [&colliderNumber](ftCollider* collider) {
					char colliderHeaderLabel[128];
					snprintf(colliderHeaderLabel, sizeof(colliderHeaderLabel), "Collider %d", ++colliderNumber);
                    ImGui::PushID(collider);
					if (ImGui::CollapsingHeader(colliderHeaderLabel)) {
						ImGui::InputFloat("Friction", &collider->friction);
						ImGui::InputFloat("Restitution", &collider->restitution);
						ImGui::InputInt("Group", (int*)&collider->group);
						char maskHexString[11];
						sprintf(maskHexString, "0x%x", collider->mask);
						ImGui::InputText("Mask", maskHexString, sizeof(maskHexString),
							ImGuiInputTextFlags_CharsHexadecimal | ImGuiInputTextFlags_CharsUppercase);
						sscanf(maskHexString, "0x%x", &collider->mask);
						ImGui_InputBitMask("Mask", &collider->mask);

						char categoryHexString[11];
						sprintf(categoryHexString, "0x%x", collider->category);
						ImGui::InputText("Category", categoryHexString, sizeof(categoryHexString),
							ImGuiInputTextFlags_CharsHexadecimal | ImGuiInputTextFlags_CharsUppercase);
						sscanf(categoryHexString, "0x%x", &collider->category);
						ImGui_InputBitMask("Category", &collider->category);
					}
                    ImGui::PopID();
				};
				body->forEachCollider(listColliderInfo);

				int contactNumber = 0;
                auto listContactProperty = [&contactNumber](ftContact* contact) {
					static const char* collisionStateString[3] = {
						"Begin Collision",
						"In Collision",
						"End Collision"
					};
					char contactHeaderLabel[128];
					snprintf(contactHeaderLabel, sizeof(contactHeaderLabel), "Contact %d", ++contactNumber);
                    ImGui::PushID(contact);
					if (ImGui::CollapsingHeader(contactHeaderLabel)) {
						ImGui::Text("Collision state   %s", collisionStateString[contact->collisionState]);
						ImGui::InputInt("Timestamp", (int*)&contact->timestamp);
						ImGui::InputInt("Island Index", (int*)&contact->islandIndex);
						ImGui::Text("Manifold");

						ImGui::InputFloat2("Normal", (float*)&contact->manifold.normal);
						ImGui::InputInt("Num Contact", (int*)&contact->manifold.numContact);

						for (int i = 0; i < contact->manifold.numContact; ++i) {
							ImGui::PushID(i);
							ImGui::Text("Contact Points %d", i);
							ImGui::InputFloat2("r1", (float*)&contact->manifold.contactPoints[i].r1);
							ImGui::InputFloat2("r2", (float*)&contact->manifold.contactPoints[i].r2);
							ImGui::InputFloat("nIAcc", &contact->manifold.contactPoints[i].nIAcc);
							ImGui::InputFloat("tIAcc", &contact->manifold.contactPoints[i].tIAcc);
							ImGui::InputFloat("Penetration Depth", &contact->manifold.penetrationDepth[i]);
							ImGui::PopID();
						}
					}
				
                    ImGui::PopID();
				};
				body->forEachContact(listContactProperty);

				int jointNumber = 0;
                auto listJointProperty = [&jointNumber](ftJoint* joint) {
					char jointHeaderLabel[30];
					snprintf(jointHeaderLabel, sizeof(jointHeaderLabel), "Joint %d", ++jointNumber);
                    ImGui::PushID(joint);
					if (ImGui::CollapsingHeader(jointHeaderLabel)) {
						switch (joint->jointType) {
							case ftJoint::DISTANCE_JOINT: {
								ftDistanceJoint* distance = (ftDistanceJoint*) joint;
								ImGui::InputFloat("Distance", &distance->distance);
								ImGui::InputFloat2("Local Anchor A", (float*)&distance->localAnchorA);
								ImGui::InputFloat2("Local Anchor B", (float*)&distance->localAnchorB);
								ImGui::InputFloat("InvK", &distance->invK);
								ImGui::InputFloat("Inverse Mass A", &distance->invMassA);
								ImGui::InputFloat("Inverse Mass B", &distance->invMassB);
								ImGui::InputFloat("Inverse Moment A", &distance->invMomentA);
								ImGui::InputFloat("Inverse Moment B", &distance->invMomentB);
								ImGui::InputFloat("Position Bias A", &distance->positionBias);
								ImGui::InputFloat2("jVa", (float*) &distance->jVa);
								ImGui::InputFloat("jWa", &distance->jWa);
								ImGui::InputFloat("jWb", &distance->jWb);
								ImGui::InputFloat("Impulse Acc", &distance->iAcc);
								break;
							}
							case ftJoint::DYNAMO_JOINT : {
								ftDynamoJoint* dynamo = (ftDynamoJoint*) joint;
								ImGui::InputFloat("Target Rate", &dynamo->targetRate);
								ImGui::InputFloat("Max Torque", &dynamo->maxTorque);
								ImGui::InputFloat("Max Impulse", &dynamo->maxImpulse);
								ImGui::InputFloat("Impulse Acc", &dynamo->iAcc);
								ImGui::InputFloat("InvK", &dynamo->invK);
								ImGui::InputFloat("Inverse Moment A", &dynamo->invMomentA);
								ImGui::InputFloat("Inverse Moment B", &dynamo->invMomentB);
								break;
							}
							case ftJoint::HINGE_JOINT : {
								ftHingeJoint* hinge = (ftHingeJoint*) joint;
	
								ImGui::InputFloat2("Anchor", (float*) &hinge->anchorPoint);
								ImGui::InputFloat("Inverse Mass A", &hinge->invMassA);
								ImGui::InputFloat("Inverse Mass B", &hinge->invMassB);
								ImGui::InputFloat("Inverse Moment A", &hinge->invMomentA);
								ImGui::InputFloat("Inverse Moment B", &hinge->invMomentB);
								ImGui::InputFloat("fIacc", &hinge->fIAcc);
								ImGui::InputFloat("fMaxImpulse", &hinge->fMaxImpulse);
								ImGui::InputFloat("invKFriciton", &hinge->invKFriction);
								break;
							}
						}
					}
                    ImGui::PopID();
				};

                body->forEachJoint(listJointProperty);
            }
            ImGui::PopID();
        }
    }

    // Keep labels aligned even when the inspector has a vertical scrollbar.
    static void PropertyLabel(const char* label) {
        ImGui::AlignFirstTextHeightToWidgets();
        ImGui::TextUnformatted(label);
        ImGui::SameLine(144);
    }

    void PhysicsConfigGUI(ftPhysicsSystem::ftConfig* config, bool* startPaused) {
        ImGui::PushItemWidth(-1);
        auto number = [](const char* label, float* value) {
            PropertyLabel(label);
            ImGui::PushID(label);
            ImGui::InputFloat("##value", value, 0, 0, 3);
            ImGui::PopID();
        };
        auto integer = [](const char* label, int* value) {
            PropertyLabel(label);
            ImGui::PushID(label);
            ImGui::InputInt("##value", value);
            ImGui::PopID();
        };
        auto ratio = [](const char* label, float* value) {
            PropertyLabel(label);
            ImGui::PushID(label);
            ImGui::SliderFloat("##value", value, 0, 1, "%.3f");
            ImGui::PopID();
        };
        SectionTitle("Simulation");
        ImGui::Checkbox("Start Paused", startPaused);
        Hint("Pause at frame 0 the next time you press Play.");
        PropertyLabel("Gravity");
        ImGui::InputFloat2("##Gravity", (float*)&config->gravity, 2);

        SectionTitle("Broadphase");
        const char* names[] = { "N-squared", "Dynamic BVH", "Toroidal Grid", "Hierarchical Grid", "Quad Tree" };
        auto& collision = config->collisionConfig;
        ImGui::Combo("##Broadphase", (int*)&collision.broadphaseType, names, IM_ARRAYSIZE(names));
        switch (collision.broadphaseType) {
        case FT_BROADPHASE_TYPE_HIERARCHICAL_GRID:
            integer("Levels", (int*)&collision.hierarchicalGridConfig.nLevel);
            number("Base size", &collision.hierarchicalGridConfig.baseSize);
            number("Size multiplier", &collision.hierarchicalGridConfig.sizeMul);
            integer("Buckets", (int*)&collision.hierarchicalGridConfig.nBucket);
            break;
        case FT_BROADPHASE_TYPE_DYNAMIC_BVH:
            number("AABB extension", &collision.dynamicBVHConfig.aabbExtension);
            break;
        case FT_BROADPHASE_TYPE_TOROIDAL_GRID:
            number("Cell size", &collision.toroidalGridConfig.cellSize);
            integer("Rows", (int*)&collision.toroidalGridConfig.nRow);
            integer("Columns", (int*)&collision.toroidalGridConfig.nCol);
            break;
        case FT_BROADPHASE_TYPE_QUAD_TREE:
            PropertyLabel("World minimum");
            ImGui::InputFloat2("##min", (float*)&collision.quadTreeConfig.worldAABB.min);
            PropertyLabel("World maximum");
            ImGui::InputFloat2("##max", (float*)&collision.quadTreeConfig.worldAABB.max);
            integer("Max level", (int*)&collision.quadTreeConfig.maxLevel);
            break;
        }
        SectionTitle("Sleeping");
        number("Linear limit", &config->sleepLinearLimit);
        number("Angular limit", &config->sleepAngularLimit);
        number("Time limit", &config->sleepTimeLimit);
        ratio("Sleep ratio", &config->sleepRatio);
        SectionTitle("Solver");
        integer("Iterations", (int*)&config->solverConfig.numIteration);
        ratio("Baumgarte", &config->solverConfig.baumgarteCoef);
        ratio("Allowed penetration", &config->solverConfig.allowedPenetration);
        ratio("Restitution slop", &config->solverConfig.restitutionSlop);
        ImGui::PopItemWidth();
    }

    SelectAction SelectActionGUI() {
        const ImVec2 half((ImGui::GetContentRegionAvailWidth() - 8) / 2, 28);
        const ImVec2 third((ImGui::GetContentRegionAvailWidth() - 16) / 3, 28);
        SelectAction result = SELECT_ACTION_NONE;
        if (ImGui::Button("Move", third)) result = SELECT_ACTION_MOVE;
        ImGui::SameLine();
        if (ImGui::Button("Rotate", third)) result = SELECT_ACTION_ROTATE;
        ImGui::SameLine();
        if (ImGui::Button("Flip", third)) result = SELECT_ACTION_FLIP;
        if (ImGui::Button("Copy", half)) result = SELECT_ACTION_COPY;
        ImGui::SameLine();
        if (ImGui::Button("Swipe copy", half)) result = SELECT_ACTION_SWIPE_COPY;
        if (ImGui::Button("Align horizontally", half)) result = SELECT_ACTION_ALIGN_HORIZONTAL;
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, ImColor(255, 157, 149));
        if (ImGui::Button("Remove", half)) result = SELECT_ACTION_REMOVE;
        ImGui::PopStyleColor();
        return result;
    }

    static SelectAction InspectorGUI(Context* context) {
        if (!context->showInspector) return SELECT_ACTION_NONE;
        const ImVec2 size = ImGui::GetIO().DisplaySize;
        const float width = InspectorWidth(context, size.x);
        const float left = size.x - width;
        const bool live = IsSimulating(context->editorState);
        const bool bodies = context->selectedBodies.getSize() > 0 &&
            context->editorState >= EDITOR_STATE_EDIT_BODY && context->editorState < EDITOR_STATE_EDIT_BODY_END;
        const bool joint = context->selectedJoint != -1 &&
            context->editorState >= EDITOR_STATE_EDIT_JOINT && context->editorState < EDITOR_STATE_EDIT_JOINT_END;
        const bool detail = live || bodies || joint;
        BeginPanel("##Inspector", ImVec2(left, toolbarHeight), ImVec2(width, size.y - toolbarHeight - statusHeight),
                   ImVec2(16, 14));
        ImGui::GetWindowDrawList()->AddLine(ImVec2(left, toolbarHeight), ImVec2(left, size.y - statusHeight), ImColor(divider));
        if (detail) {
            const ImVec2 button((ImGui::GetContentRegionAvailWidth() - 8) / 2, 30);
            const bool config = context->showConfig;
            ImGui::PushStyleColor(ImGuiCol_Text, config ? accent : subdued);
            if (ImGui::Button("Physics Config", button)) context->showConfig = true;
            ImGui::PopStyleColor();
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Text, config ? subdued : accent);
            if (ImGui::Button(live ? "Falton Info" : "Selection", button)) context->showConfig = false;
            ImGui::PopStyleColor();
        } else {
            ImGui::PushFont(headingFont);
            ImGui::TextUnformatted("Physics Config");
            ImGui::PopFont();
        }
        const bool config = !detail || context->showConfig;
        ImGui::BeginChild(config ? "Settings" : live ? "Performance" : joint ? "Joint" : "Bodies");
        ImGui::PushItemWidth(ImGui::GetContentRegionAvailWidth() * 0.49f);
        SelectAction action = SELECT_ACTION_NONE;
        if (config) {
            if (live) {
                ImGui::TextDisabled("Changes apply on restart.");
            } else if (context->editorState == EDITOR_STATE_ADD_BODY || context->editorState == EDITOR_STATE_ADD_COLLIDER) {
                const auto& tools = context->toolsConfig;
                ImGui::TextColored(accent, "%s  /  %s", Entity::BODY_TYPE_LABELS[tools.bodyType],
                                   Entity::SHAPE_TYPE_LABELS[tools.shapeType]);
                if (context->editorState == EDITOR_STATE_ADD_COLLIDER)
                    ImGui::TextWrapped("Right-click a body to attach a collider.");
                ImGui::TextWrapped("%s", tools.shapeType == Entity::SHAPE_TYPE_POLYGON
                    ? "Click each vertex. Right-click to finish." : "Drag in the scene to draw the shape.");
                ImGui::TextDisabled("Esc to return to Select");
            }
            PhysicsConfigGUI(&context->faltonConfig, &context->startPaused);
        } else if (live) {
            FaltonInfoGUI(&context->faltonInfo);
        } else if (joint) {
            EditJointGUI(context, Entity::GetJoint(&context->database, context->selectedJoint));
        } else {
            SectionTitle("Selection");
            if (context->editorState == EDITOR_STATE_EDIT_BODY) action = SelectActionGUI();
            BodyInfoGUI(context);
        }
        ImGui::PopItemWidth();
        ImGui::EndChild();
        EndPanel();
        return action;
    }

    static void DrawShape(Context* context, ftShape* shape, const ftTransform& world,
                          Render::Color color, bool outline = true) {
        Render::Context* renderer = &context->renderContext;
        Render::Color fill = color;
        if (outline) fill.a = 0.22f;
        if (shape->shapeType == SHAPE_CIRCLE) {
            // Keep circles smooth when a small scene is enlarged to fill the canvas.
            const float radius = static_cast<ftCircle*>(shape)->radius;
            const float pixels = radius * context->camera.scale;
            const int segments = (int)ftMin(128, ftMax(16, 5 * sqrtf(pixels)));
            const ftRotation step(2 * 3.14159265f / segments);
            ftVector2 vertex(radius, 0);
            for (int i = 0; i < segments; ++i) {
                const ftVector2 next = step * vertex;
                Render::DrawSolidTriangle(renderer, world.center, world.center + vertex, world.center + next, fill);
                if (outline) Render::DrawLine(renderer, world.center + vertex, world.center + next, color);
                vertex = next;
            }
        } else if (shape->shapeType == SHAPE_POLYGON) {
            ftPolygon* polygon = static_cast<ftPolygon*>(shape);
            Render::PushTransform(renderer, world);
            Render::DrawSolidPolygon(renderer, polygon->vertices, polygon->numVertex, fill);
            if (outline) Render::DrawOutlinePolygon(renderer, polygon->vertices, polygon->numVertex, color);
            Render::PopTransform(renderer);
        }
    }

    static void DrawSelectedCollidersWithOffset(Context* context, ftVector2 offset) {
        for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
            Entity::Body* body = Entity::GetBody(&context->database, context->selectedBodies[i]);
            ftTransform transform = body->transform;
            transform.center += offset;
            for (auto* collider = body->collider; collider; collider = collider->next)
                DrawShape(context, collider->shape, transform * collider->transform,
                          context->style.bodyColors[body->bodyType]);
        }
    }

    static void DrawRuler(Context* context) {
        const Camera& camera = context->camera;
        const ftVector2 halfSpan(camera.halfWidth, camera.halfHeight);
        const ftVector2 lower = camera.center - halfSpan;
        const ftVector2 upper = camera.center + halfSpan;

        // Thin out the visible lines at low zoom without changing snap spacing.
        float spacing = context->gridSize;
        while (spacing * camera.scale < 24) spacing *= 2;
        const Render::Color axis = { 0.22f, 0.31f, 0.39f, 1 };
        const float firstX = ceilf(lower.x / spacing);
        const float firstY = ceilf(lower.y / spacing);
        for (int i = 0; i <= 2 * halfSpan.x / spacing; ++i) {
            const float x = (firstX + i) * spacing;
            Render::DrawLine(&context->renderContext, { x, lower.y }, { x, upper.y },
                             x == 0 ? axis : context->style.gridColor);
        }
        for (int i = 0; i <= 2 * halfSpan.y / spacing; ++i) {
            const float y = (firstY + i) * spacing;
            Render::DrawLine(&context->renderContext, { lower.x, y }, { upper.x, y },
                             y == 0 ? axis : context->style.gridColor);
        }
    }

	static void AlignHorizontalSelectedBody(Context* context) {
		float yCoordinateAccum = 0;
		for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
			yCoordinateAccum += body->transform.center.y;
		}
		float targetYCoordinate = yCoordinateAccum / context->selectedBodies.getSize();

		for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
			ftTransform newTransform = body->transform;
			newTransform.center.y = targetYCoordinate;
			Entity::TransformBody(&context->database, body->bodyID, newTransform);
		}
		
	}
    
    static void HighlightBody(Context* context, int bodyID, Render::Color color) {
        Entity::Body* body = Entity::GetBody(&context->database, bodyID);
        for (auto* collider = body->collider; collider; collider = collider->next)
            DrawShape(context, collider->shape, body->transform * collider->transform, color, false);
    }

	static ftVector2 GetSelectCenter(Context* context) {
		ftVector2 center = ftVector2(0, 0);
		for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
			center += body->transform.center;
		}
		center = center / context->selectedBodies.getSize();
		return center;
	}
    

    void InitFalton(Context* context) {
		
        context->physicsSystem.setConfiguration(context->faltonConfig);
        context->physicsSystem.init();

		const auto ImportBodyToFalton = [context](Entity::Body* body) {
			ftVector2 position = body->transform.center;
			real mass = body->mass;
			ftShape* shape = body->collider->shape;
			ftMassProperty mp;
			switch (shape->shapeType) {
			case SHAPE_CIRCLE: {
				ftCircle* circle = (ftCircle*)shape;
				mp = ftMassComputer::computeForCircle(*circle, mass, ftVector2(0, 0));
				break;
			}
			case SHAPE_POLYGON: {
				ftPolygon* polygon = (ftPolygon*)shape;
				mp = ftMassComputer::computeForPolygon(*polygon, mass, ftVector2(0, 0));
				break;
			}
			}
			real moment = mp.moment;

			ftBody* faltonBody;
			switch (body->bodyType) {
			case Entity::BODY_TYPE_STATIC:
				faltonBody = context->physicsSystem.createStaticBody(position, 0);
				break;
			case Entity::BODY_TYPE_KINEMATIC:
				faltonBody = context->physicsSystem.createKinematicBody(position, 0);
				break;
			case Entity::BODY_TYPE_DYNAMIC:
				faltonBody = context->physicsSystem.createDynamicBody(position, 0, mass, moment);
				if (!body->isCustomCenterOfMass) faltonBody->centerOfMass = mp.centerOfMass;
				else faltonBody->centerOfMass = body->centerOfMass;
				break;
			}
			faltonBody->transform = body->transform;
			faltonBody->velocity = body->velocity;

			body->faltonBody = faltonBody;
			faltonBody->userdata = body;
		};
        Entity::ForEveryBody(&context->database, ImportBodyToFalton);

		const auto ImportColliderToFalton = [context](Entity::Collider* collider) {
			ftBody* body = collider->body->faltonBody;
			ftShape* shape = collider->shape;
			ftCollider* faltonCollider = context->physicsSystem.createCollider(body, 
				shape, 
				collider->transform.center, 
				collider->transform.rotation.angle);
			faltonCollider->friction = collider->friction;
			faltonCollider->restitution = collider->restitution;
			faltonCollider->group = collider->group;
			faltonCollider->category = collider->category;
			faltonCollider->mask = collider->mask;
		};
        Entity::ForEveryCollider(&context->database, ImportColliderToFalton);

		const auto ImportJointToFalton = [context](Entity::Joint* joint) {
			switch (joint->jointType) {
				case Entity::JOINT_TYPE_HINGE: {
					ftHingeJoint* faltonJoint = context->physicsSystem.createHingeJoint(joint->body[0]->faltonBody,
						joint->body[1]->faltonBody,
						joint->hinge.anchorPoint);
					faltonJoint->torqueFriction = joint->hinge.torqueFriction;
					faltonJoint->enableLimit = joint->hinge.enableLimit;
					faltonJoint->lowerLimit = joint->hinge.lowerLimit;
					faltonJoint->upperLimit = joint->hinge.upperLimit;
					break;
				}
				case Entity::JOINT_TYPE_DISTANCE: {
					ftDistanceJoint* faltonJoint = context->physicsSystem.createDistanceJoint(joint->body[0]->faltonBody,
						joint->body[1]->faltonBody,
						joint->distance.localAnchorA,
						joint->distance.localAnchorB);
					if (joint->distance.isCustomDistance) {
						faltonJoint->distance = joint->distance.distance;
					}
					break;
				}
				case Entity::JOINT_TYPE_DYNAMO: {
					ftDynamoJoint* faltonJoint = context->physicsSystem.createDynamoJoint(joint->body[0]->faltonBody,
						joint->body[1]->faltonBody,
						joint->dynamo.targetRate,
						joint->dynamo.maxTorque);
					break;
				}
				case Entity::JOINT_TYPE_SPRING: {
					ftSpringJoint* faltonJoint = context->physicsSystem.createSpringJoint(joint->body[0]->faltonBody,
						joint->body[1]->faltonBody,
						joint->spring.localAnchorA,
						joint->spring.localAnchorB);
					if (joint->spring.restLength >= 0) faltonJoint->restLength = joint->spring.restLength;
					faltonJoint->stiffness = joint->spring.stiffness;
					break;
				}
				case Entity::JOINT_TYPE_PISTON: {
					ftPistonJoint* piston = context->physicsSystem.createPistonJoint(joint->body[0]->faltonBody,
						joint->body[1]->faltonBody,
						joint->piston.localAnchorA,
						joint->piston.localAnchorB,
						joint->piston.axis);
					break;
				}

			}
		};
		Entity::ForEveryJoint(&context->database, ImportJointToFalton);

        context->faltonInfo.maxDuration = 0;
        for (int i = 0; i < FaltonInfo::NUM_FRAMES_TO_RECORD; ++i) {
            context->faltonInfo.frameTimes[i] = 0.0f;
        }
        context->faltonInfo.frameCount = 0;

    }

    ftAABB GetSelectedAABB(Context* context) {
		int bodyID = context->selectedBodies[0];
		Entity::Body* body0 = Entity::GetBody(&context->database, bodyID);
		ftAABB sumAABB = ftAABB::Create(body0->transform.center, body0->transform.center);
        for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
			Entity::Collider* collider = body->collider;
            while (collider != nullptr) {
                ftShape* shape = collider->shape;
                ftAABB aabb = shape->constructAABB(body->transform * collider->transform);
                sumAABB = ftAABB::combine(sumAABB, aabb);
                collider = collider->next;
            }
        }
        return sumAABB;
	}
	
	static void FlipSelectedBody(Context* context) {
		for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
			int bodyID = context->selectedBodies[i];
			Entity::Body* body = Entity::GetBody(&context->database, bodyID);
			body->transform.center.x = -1 * body->transform.center.x;
			auto flipCollider = [](Entity::Collider* collider) {
				collider->transform.center.x = -1 * collider->transform.center.x;
				if (collider->shape->shapeType == SHAPE_POLYGON) {
					ftPolygon* polygon = (ftPolygon*) collider->shape;
					for (int j = 0; j < polygon->numVertex; ++j) {
						polygon->vertices[j].x = -1 * polygon->vertices[j].x;
					}
				} 
			};
			Entity::ForEveryColliderInBody(&context->database, bodyID, flipCollider);
		}
	}

    static const ftTransform& DisplayTransform(const Entity::Body* body, bool live) {
        return live ? body->faltonBody->transform : body->transform;
    }

    // Drawing and framing use the same anchors in world space, including when paused.
    struct JointAnchors { ftVector2 a, b; };

    static JointAnchors GetJointAnchors(Entity::Joint* joint, bool live) {
        const auto& a = DisplayTransform(joint->body[0], live);
        const auto& b = DisplayTransform(joint->body[1], live);
        switch (joint->jointType) {
        case Entity::JOINT_TYPE_DISTANCE:
            return { a * joint->distance.localAnchorA, b * joint->distance.localAnchorB };
        case Entity::JOINT_TYPE_SPRING:
            return { a * joint->spring.localAnchorA, b * joint->spring.localAnchorB };
        case Entity::JOINT_TYPE_PISTON:
            return { a * joint->piston.localAnchorA, b * joint->piston.localAnchorB };
        case Entity::JOINT_TYPE_HINGE: {
            ftVector2 point = joint->hinge.anchorPoint;
            if (live) point = a * joint->body[0]->transform.invTransform(point);
            return { point, point };
        }
        default:
            return { b.center, b.center }; // Dynamo
        }
    }

    static void DrawScene(Context* context) {
        const bool live = IsSimulating(context->editorState);
        Camera* camera = &context->camera;
        Render::Context* renderer = &context->renderContext;
        Entity::ForEveryCollider(&context->database, [&](Entity::Collider* collider) {
            const ftTransform world = DisplayTransform(collider->body, live) * collider->transform;
            DrawShape(context, collider->shape, world, context->style.bodyColors[collider->body->bodyType]);
        });

        if (context->showGuides) {
            Entity::ForEveryBody(&context->database, [&](Entity::Body* body) {
                const auto& transform = DisplayTransform(body, live);
                Overlay::BodySigil(WorldToScreenSpace(camera, transform.center), transform.rotation.angle);
            });
            if (live) {
                context->physicsSystem.forEachContact([camera](ftContact* contact) {
                    for (int i = 0; i < contact->manifold.numContact; ++i) {
                        const auto& point = contact->manifold.contactPoints[i];
                        Overlay::ContactPoint(WorldToScreenSpace(camera, point.r1));
                        Overlay::ContactPoint(WorldToScreenSpace(camera, point.r2));
                    }
                });
            }
        }

        Entity::ForEveryJoint(&context->database, [&](Entity::Joint* joint) {
            const JointAnchors anchors = GetJointAnchors(joint, live);
            if (!context->showGuides && (live || context->toolsConfig.toolType != TOOL_TYPE_EDIT_JOINT)) {
                const Render::Color pin = { 0.48f, 0.94f, 0.82f, 1 };
                const auto drawPin = [&](ftVector2 p) {
                    Render::DrawSolidCircle(renderer, p, 4 / camera->scale, pin);
                    Render::DrawSolidCircle(renderer, p, 2 / camera->scale, { 0.06f, 0.12f, 0.17f, 1 });
                };
                if (joint->jointType == Entity::JOINT_TYPE_DISTANCE || joint->jointType == Entity::JOINT_TYPE_SPRING) {
                    if (joint->jointType == Entity::JOINT_TYPE_SPRING)
                        Render::DrawDashedLine(renderer, anchors.a, anchors.b, pin);
                    else
                        Render::DrawLine(renderer, anchors.a, anchors.b, pin);
                    drawPin(anchors.b);
                }
                drawPin(anchors.a);
                return;
            }
            const ftVector2 a = WorldToScreenSpace(camera, anchors.a);
            const ftVector2 b = WorldToScreenSpace(camera, anchors.b);
            switch (joint->jointType) {
            case Entity::JOINT_TYPE_HINGE: Overlay::HingeSigil(a); break;
            case Entity::JOINT_TYPE_DYNAMO: Overlay::DynamoSigil(a); break;
            case Entity::JOINT_TYPE_PISTON: Overlay::PistonSigil(a); break;
            case Entity::JOINT_TYPE_DISTANCE:
                Overlay::DistanceSigil(a);
                Overlay::DistanceSigil(b);
                Overlay::DistanceJointLink(a, b);
                break;
            case Entity::JOINT_TYPE_SPRING:
                Overlay::SpringSigil(a);
                Overlay::SpringSigil(b);
                Overlay::SpringJointLink(a, b, 0.1f);
                break;
            }
        });
    }

    static void FitScene(Context* context, float canvasWidth, float canvasHeight, float inspectorWidth) {
        Camera& camera = context->camera;
        ftAABB bounds = ftAABB::Create({ 0, 0 }, { 0, 0 });
        bool empty = true;
        auto include = [&](ftVector2 point) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) return;
            const ftAABB item = ftAABB::Create(point, point);
            bounds = empty ? item : ftAABB::combine(bounds, item);
            empty = false;
        };
        const bool live = IsSimulating(context->editorState);
        Entity::ForEveryBody(&context->database, [&](Entity::Body* body) {
            include(DisplayTransform(body, live).center);
        });
        Entity::ForEveryCollider(&context->database, [&](Entity::Collider* collider) {
            const ftTransform world = DisplayTransform(collider->body, live) * collider->transform;
            const ftAABB box = collider->shape->constructAABB(world);
            include(box.min);
            include(box.max);
        });
        Entity::ForEveryJoint(&context->database, [&](Entity::Joint* joint) {
            const JointAnchors anchors = GetJointAnchors(joint, live);
            include(anchors.a);
            include(anchors.b);
        });

        camera.center = (bounds.min + bounds.max) * 0.5f;
        const ftVector2 span = bounds.max - bounds.min;
        const float margin = ftMin(48, 0.11f * ftMin(canvasWidth, canvasHeight));
        camera.scale = 100;
        if (!empty && (span.x > 0 || span.y > 0)) {
            const float scaleX = (canvasWidth - 2 * margin) / ftMax(span.x, 0.0001f);
            const float scaleY = (canvasHeight - 2 * margin) / ftMax(span.y, 0.0001f);
            camera.scale = ftMin(100000, ftMin(scaleX, scaleY));
        }
        // The GL projection spans the whole window. Offset its center to put the
        // scene in the unobscured part between the toolbar, inspector and footer.
        camera.center.x += inspectorWidth / (2 * camera.scale);
        camera.center.y += (toolbarHeight - statusHeight) / (2 * camera.scale);
        camera.fitOnResize = true;
        camera.fitRequested = false;
    }

    static bool OverCanvas(Context* context) {
        const ImGuiIO& io = ImGui::GetIO();
        return !io.WantCaptureMouse && io.MousePos.x >= 0 && io.MousePos.y >= toolbarHeight
            && io.MousePos.x < io.DisplaySize.x - InspectorWidth(context, io.DisplaySize.x)
            && io.MousePos.y < io.DisplaySize.y - statusHeight;
    }

    static void UpdateCamera(Context* context, float width, float height) {
        Camera& camera = context->camera;
        const float inspector = InspectorWidth(context, width);
        const float w = width - inspector;
        const float h = height - toolbarHeight - statusHeight;
        const bool resized = camera.canvasSize.x != w || camera.canvasSize.y != h;
        if (camera.fitRequested || (camera.fitOnResize && resized)) {
            FitScene(context, w, h, inspector);
        } else if (resized) {
            const float previousInspector = camera.halfWidth * 2 * camera.scale - camera.canvasSize.x;
            camera.center.x += (inspector - previousInspector) / (2 * camera.scale);
        }
        camera.canvasSize = { w, h };

        const ImGuiIO& io = ImGui::GetIO();
        if (OverCanvas(context)) {
            if (io.MouseWheel && !io.KeyCtrl && context->editorState != EDITOR_STATE_SWIPE_COPY) {
                const float oldScale = camera.scale;
                const float scale = oldScale * powf(1.16f, io.MouseWheel);
                camera.scale = ftMin(100000, ftMax(0.0001f, scale));
                const ftVector2 cursor(io.MousePos.x - width / 2, height / 2 - io.MousePos.y);
                camera.center += cursor * (1 / oldScale - 1 / camera.scale);
                camera.fitOnResize = false;
            }
            if (ImGui::IsMouseDragging(2) ||
                (context->editorState == EDITOR_STATE_MOVE_CAMERA && ImGui::IsMouseDragging(0))) {
                camera.center -= ftVector2(io.MouseDelta.x, -io.MouseDelta.y) * (1 / camera.scale);
                camera.fitOnResize = false;
            }
        }
        camera.halfWidth = width / (2 * camera.scale);
        camera.halfHeight = height / (2 * camera.scale);
    }

    void Tick(Context* context, float widthPx, float heightPx) {
        Overlay::NewFrame(widthPx, heightPx);
        MenuBarGUI(context);
        const SelectAction action = InspectorGUI(context);
        UpdateCamera(context, widthPx, heightPx);
        Camera* camera = &context->camera;
        float projectionMat[16];
        GetProjectionMat(camera, projectionMat);
        Render::SetProjection(&context->renderContext, projectionMat);
        if (context->showGrid) DrawRuler(context);
        DrawScene(context);

        if (context->editorState == EDITOR_STATE_SIMULATION_RUNNING) {
            auto start = std::chrono::high_resolution_clock::now();
            context->physicsSystem.step(1.0/60);
            auto finish = std::chrono::high_resolution_clock::now();
            double duration =  std::chrono::duration_cast<std::chrono::microseconds>(finish - start).count();

            int frameIdx = context->faltonInfo.frameCount % FaltonInfo::NUM_FRAMES_TO_RECORD;
            context->faltonInfo.frameTimes[frameIdx] =  duration;
            if (context->faltonInfo.maxDuration < duration) {
                context->faltonInfo.maxDuration = duration;
            }
            ++context->faltonInfo.frameCount;
        }

        const ImGuiIO& io = ImGui::GetIO();
        const bool overCanvas = OverCanvas(context);
        MouseInput mouseInput{};
        for (int i = 0; i < 3; ++i) {
            mouseInput.isDown[i] = overCanvas && ImGui::IsMouseDown(i);
            mouseInput.isFirstDown[i] = overCanvas && ImGui::IsMouseClicked(i);
            mouseInput.isDragging[i] = overCanvas && ImGui::IsMouseDragging(i);
            mouseInput.isReleased[i] = overCanvas && !io.MouseDownOwned[i] && ImGui::IsMouseReleased(i);
			mouseInput.clickScreenPos[i] = { io.MouseClickedPos[i].x, io.MouseClickedPos[i].y };
			mouseInput.clickWorldPos[i] = ScreenToWorldSpace(camera, mouseInput.clickScreenPos[i]);
		}
		mouseInput.screenDelta = { io.MouseDelta.x, io.MouseDelta.y };
		mouseInput.worldDelta = ScreenToWorldSpaceDir(camera, mouseInput.screenDelta);
		mouseInput.screenPos = { ImGui::GetMousePos().x, ImGui::GetMousePos().y };
		mouseInput.worldPos = ScreenToWorldSpace(camera, mouseInput.screenPos);
		mouseInput.prevScreenPos = mouseInput.screenPos - mouseInput.screenDelta;
		mouseInput.prevWorldPos = mouseInput.worldPos - mouseInput.worldDelta;
		mouseInput.wheel = overCanvas ? io.MouseWheel : 0;

		// Implement snap feature
		if (overCanvas && io.KeyCtrl) {
			if (ImGui::IsKeyDown(GLFW_KEY_B)) {
				int bodyID = -1;
				if (Entity::PointQueryBody(&context->database,
					mouseInput.worldPos,
					10 / context->camera.scale,
					&bodyID)) {

					Entity::Body* body = Entity::GetBody(&context->database, bodyID);
					ftVector2 screenPos = WorldToScreenSpace(camera, body->transform.center);
					Overlay::Snap(screenPos);
					glfwSetCursorPos(context->window, screenPos.x, screenPos.y);
					mouseInput.worldPos = body->transform.center;
				}
			}
			if (ImGui::IsKeyDown(GLFW_KEY_G)) {
				int closestLineX = round(mouseInput.worldPos.x / context->gridSize);
				int closestLineY = round(mouseInput.worldPos.y / context->gridSize);
				float diffX = mouseInput.worldPos.x - closestLineX * context->gridSize;
				float diffY = mouseInput.worldPos.y - closestLineY * context->gridSize;

				real radius = 10 / context->camera.scale;

				if (diffX * diffX + diffY *diffY < radius * radius) {
					ftVector2 screenPos = WorldToScreenSpace(camera, ftVector2(closestLineX * context->gridSize, 
						closestLineY * context->gridSize));
					Overlay::Snap(screenPos);
					glfwSetCursorPos(context->window, screenPos.x, screenPos.y);
					mouseInput.worldPos = ftVector2(closestLineX * context->gridSize,
						closestLineY * context->gridSize);
				}
			}
			if (ImGui::IsKeyDown(GLFW_KEY_V)) {
				ftVector2 result;
				if (Entity::PointQueryVertexes(&context->database,
					mouseInput.worldPos,
					10 / context->camera.scale,
					&result)) {
					ftVector2 screenPos = WorldToScreenSpace(camera, result);
					Overlay::Snap(screenPos);
					glfwSetCursorPos(context->window, screenPos.x, screenPos.y);
					mouseInput.worldPos = result;
				}
			}

            const float spacing = context->gridSize * powf(2, mouseInput.wheel);
            if (spacing > 0 && std::isfinite(spacing)) context->gridSize = spacing;

			// Re-parse Input
			double screenPosX, screenPosY;
			glfwGetCursorPos(context->window, (double*) &screenPosX, &screenPosY);
			mouseInput.worldDelta = ScreenToWorldSpaceDir(camera, mouseInput.screenDelta);
			mouseInput.screenPos = { (float)screenPosX, (float)screenPosY };
			for (int i = 0; i < 3; ++i) {
				if (mouseInput.isFirstDown[i]) {
					mouseInput.clickScreenPos[i] = mouseInput.screenPos;
					mouseInput.clickWorldPos[i] = mouseInput.worldPos;
				}
			}
			
		}

        StatusBarGUI(context);
		
        static Entity::Collider* s_refCollider = nullptr;
        if (context->editorState != EDITOR_STATE_COPY_BODY) s_refCollider = nullptr;
        static Entity::Body* s_refBody = nullptr;
        if (context->editorState != EDITOR_STATE_ADD_COLLIDER) s_refBody = nullptr;
		static Entity::Body* s_body[2];
		static int s_bodyCount = 0;
        if (context->editorState < EDITOR_STATE_ADD_JOINT || context->editorState >= EDITOR_STATE_ADD_JOINT_END)
            s_bodyCount = 0;
		if (s_bodyCount > 0) {
			HighlightBody(context,
				s_body[0]->bodyID,
				context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_A]);
		}
		if (s_bodyCount > 1) {
			HighlightBody(context,
				s_body[1]->bodyID,
				context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_B]);
		}

		if (context->editorState >= EDITOR_STATE_EDIT_BODY && 
			context->editorState <= EDITOR_STATE_EDIT_BODY_END) {

			for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
				int bodyID = context->selectedBodies[i];
				Render::Color color = context->style.hightlightColors[Style::HIGHLIGHT_COLOR_SELECT_BODY];
                HighlightBody(context, bodyID, color);
            }
        }
		else if (context->editorState >= EDITOR_STATE_EDIT_JOINT &&
			context->editorState <= EDITOR_STATE_EDIT_JOINT_END) {
			
			if (context->selectedJoint != -1) {
				Entity::Joint* joint = Entity::GetJoint(&context->database, context->selectedJoint);
				Entity::Body* bodyA = joint->body[0];
				Entity::Body* bodyB = joint->body[1];
				HighlightBody(context,
					bodyA->bodyID,
					context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_A]);
				HighlightBody(context,
					bodyB->bodyID,
					context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_B]);
				switch(joint->jointType) {
				case Entity::JOINT_TYPE_HINGE: {
					ftVector2 anchorScreenCoord = WorldToScreenSpace(camera, joint->hinge.anchorPoint);
					ftVector2 bodyAScreenCoord = WorldToScreenSpace(camera, bodyA->transform.center);
					ftVector2 bodyBScreenCoord = WorldToScreenSpace(camera, bodyB->transform.center);
					Overlay::JointToBodyLinkA(anchorScreenCoord,
						bodyAScreenCoord);
					Overlay::JointToBodyLinkB(anchorScreenCoord,
						bodyBScreenCoord);
					
					break;
				}
				}
				if (ShortcutsEnabled() && ImGui::IsKeyReleased(GLFW_KEY_BACKSPACE)) {
					Entity::DeleteJoint(&context->database, context->selectedJoint);
					context->editorState = EDITOR_STATE_EDIT_JOINT;
					context->selectedJoint = -1;
				}

			}
		}

        switch (context->editorState) {
        case EDITOR_STATE_EDIT_BODY: {

			int hoveredBodyID = -1;
			if (overCanvas && PointQueryBody(&context->database, mouseInput.worldPos,
				10 / context->camera.scale,
				&hoveredBodyID)) {
				HighlightBody(context, 
					hoveredBodyID, 
					context->style.hightlightColors[Style::HIGHLIGHT_COLOR_HOVER_BODY]);
			}

			if (context->selectedBodies.getSize() > 0) {
				ftAABB sumAABB = GetSelectedAABB(context);
				ftVector2 screenMin = WorldToScreenSpace(camera, sumAABB.min);
				ftVector2 screenMax = WorldToScreenSpace(camera, sumAABB.max);
				Overlay::SelectBox(screenMin, screenMax);


				switch (action) {
				case SELECT_ACTION_MOVE:
					context->editorState = EDITOR_STATE_TRANSLATE_BODY;
					break;
				case SELECT_ACTION_ROTATE:
					context->editorState = EDITOR_STATE_ROTATE_BODY;
					break;
				case SELECT_ACTION_REMOVE:
					context->editorState = EDITOR_STATE_REMOVE_BODY;
					break;
				case SELECT_ACTION_COPY:
					context->editorState = EDITOR_STATE_COPY_BODY;
					break;
				case SELECT_ACTION_ALIGN_HORIZONTAL:
					AlignHorizontalSelectedBody(context);
					break;
				case SELECT_ACTION_EVEN_SPACE_HORIZONTAL:
					//EvenSpaceHorizontalSelectedBody(context);
					break;
				case SELECT_ACTION_FLIP:
					FlipSelectedBody(context);
					break;
				case SELECT_ACTION_SWIPE_COPY:
					context->editorState = EDITOR_STATE_SWIPE_COPY;
					break;
				}
			}

            if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
				Overlay::SelectBox(mouseInput.clickScreenPos[MouseInput::LEFT_BUTTON],
					mouseInput.screenPos);
            }
            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                context->showConfig = false;
                static const float selectAreaThreshold = 0.1f;
				
				if (!io.KeyShift) {
					context->selectedBodies.removeAll();
				}
				
                float diffX = fabs(io.MouseClickedPos[0].x - ImGui::GetMousePos().x);
                float diffY = fabs(io.MouseClickedPos[0].y - ImGui::GetMousePos().y);

                if (diffX > selectAreaThreshold || diffY >selectAreaThreshold) {
                    Entity::RegionQueryBodies(&context->database, 
						mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON], 
						mouseInput.worldPos, 
						&context->selectedBodies);
                }
                else {
                    Entity::PointQueryBodies(&context->database, 
						mouseInput.worldPos, 
						10 / context->camera.scale,
						&context->selectedBodies);
                }

            }
            
            break;
        }
        case EDITOR_STATE_TRANSLATE_BODY: {
            static ftVector2 s_refPoint;
            static bool s_isRefActive = false;
			static bool s_isAlignX = false;
			static bool s_isAlignY = false;

			if (s_isRefActive) {
				Overlay::ReferencePoint(WorldToScreenSpace(camera, s_refPoint));
			}

			if (mouseInput.isDragging[MouseInput::RIGHT_BUTTON]) {
				Overlay::SelectBox(mouseInput.clickScreenPos[MouseInput::RIGHT_BUTTON],
					mouseInput.screenPos);
			}

            if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
                ftVector2 diffScreen = mouseInput.screenPos - mouseInput.clickScreenPos[MouseInput::RIGHT_BUTTON];
                if (fabs(diffScreen.x) < 1 || fabs(diffScreen.y < 1)) {
                    int bodyID = -1;
                    if (Entity::PointQueryBody(&context->database, 
                        mouseInput.worldPos, 
						6 / context->camera.scale,
                        &bodyID)) {
                        s_isRefActive = true;
                        Entity::Body* refBody = Entity::GetBody(&context->database, bodyID);
                        s_refPoint = refBody->transform.center;
                    } 
                    else {
                        s_isRefActive = false;
                    }
				}
				else {
					ftVectorArray<int> refBodyIDs;
					refBodyIDs.init(8);
					Entity::RegionQueryBodies(&context->database,
						mouseInput.clickWorldPos[MouseInput::RIGHT_BUTTON],
						mouseInput.worldPos,
						&refBodyIDs);

					s_refPoint = ftVector2(0, 0);
					for (int i = 0; i < refBodyIDs.getSize(); ++i) {
						int refBodyID = refBodyIDs[i];
						Entity::Body* body = Entity::GetBody(&context->database, refBodyID);
						s_refPoint += body->transform.center;
					}
					s_refPoint = s_refPoint / refBodyIDs.getSize();
					s_isRefActive = true;
					refBodyIDs.cleanup();
				}
            }

			if (ShortcutsEnabled() && ImGui::IsKeyReleased(GLFW_KEY_X)) {
				s_isAlignX = !s_isAlignX;
			}
			if (ShortcutsEnabled() && ImGui::IsKeyReleased(GLFW_KEY_Y)) {
				s_isAlignY = !s_isAlignY;
			}

            if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
				ftVector2 selectCenter = ftVector2(0, 0);
				for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
					int bodyID = context->selectedBodies[i];
					Entity::Body* body = Entity::GetBody(&context->database, bodyID);
					selectCenter += body->transform.center;
				}
				selectCenter = selectCenter / context->selectedBodies.getSize();
				if (!s_isRefActive) {
					s_refPoint = selectCenter;
				}
                ftVector2 dragDelta = {ImGui::GetIO().MouseDelta.x, ImGui::GetIO().MouseDelta.y};
                dragDelta = ScreenToWorldSpaceDir(camera, dragDelta);

				if (s_isAlignY) {
					Overlay::AlignXLine(WorldToScreenSpace(camera, s_refPoint));
					dragDelta.x = s_refPoint.x - selectCenter.x;
				}

				if (s_isAlignX) {
					Overlay::AlignYLine(WorldToScreenSpace(camera, s_refPoint));
					dragDelta.y = s_refPoint.y - selectCenter.y;
				}

                for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
					int bodyID = context->selectedBodies[i];
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    ftTransform newTransform = body->transform;
                    newTransform.center += dragDelta;
                    Entity::TransformBody(&context->database, body->bodyID, newTransform);
                }

            } 
            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                context->editorState = EDITOR_STATE_EDIT_BODY;
            }
            break;
        }
        case EDITOR_STATE_ROTATE_BODY: {

            static ftVector2 s_rotationCenter;
			static bool s_initCenter = false;
			if (!s_initCenter) {
				s_rotationCenter = GetSelectCenter(context);
				s_initCenter = true;
			}
			else {
				Overlay::ReferencePoint(WorldToScreenSpace(camera, s_rotationCenter));
			}

			if (mouseInput.isDragging[MouseInput::RIGHT_BUTTON]) {
				Overlay::SelectBox(mouseInput.clickScreenPos[MouseInput::RIGHT_BUTTON],
					mouseInput.screenPos);
			}

			if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
				ftVector2 diffScreen = mouseInput.screenPos - mouseInput.clickScreenPos[MouseInput::RIGHT_BUTTON];
				if (fabs(diffScreen.x) < 1 || fabs(diffScreen.y < 1)) {
					s_rotationCenter = mouseInput.worldPos;
				}
				else {
					ftVectorArray<int> refBodyIDs;
					refBodyIDs.init(8);
					Entity::RegionQueryBodies(&context->database,
						mouseInput.clickWorldPos[MouseInput::RIGHT_BUTTON],
						mouseInput.worldPos,
						&refBodyIDs);

					s_rotationCenter = ftVector2(0, 0);
					for (int i = 0; i < refBodyIDs.getSize(); ++i) {
						int refBodyID = refBodyIDs[i];
						Entity::Body* body = Entity::GetBody(&context->database, refBodyID);
						s_rotationCenter += body->transform.center;
					}

					if (refBodyIDs.getSize() > 0) {
						s_rotationCenter = s_rotationCenter / refBodyIDs.getSize();
					}
					
					refBodyIDs.cleanup();
				}
			}
			
            if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
                
                ftRotation prevRot = ftRotation::Direction(mouseInput.prevWorldPos - s_rotationCenter);
                ftRotation curRot = ftRotation::Direction(mouseInput.worldPos - s_rotationCenter);
                real deltaAngle = curRot.angle - prevRot.angle;
                ftRotation deltaRot = ftRotation::Angle(deltaAngle);
                
                for (int i = 0;i < context->selectedBodies.getSize(); ++i) {
					int bodyID = context->selectedBodies[i];
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    ftTransform newTransform = body->transform;
                    newTransform.center = deltaRot * (body->transform.center - s_rotationCenter) + s_rotationCenter;
                    newTransform.rotation = deltaRot * body->transform.rotation;
                    Entity::TransformBody(&context->database, body->bodyID, newTransform);
                }
            }
            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				s_initCenter = false;
                context->editorState = EDITOR_STATE_EDIT_BODY;
            }
            break;
        }
        case EDITOR_STATE_ADD_BODY: {
            if (context->toolsConfig.shapeType == Entity::SHAPE_TYPE_SQUARE) {
                real width = mouseInput.worldPos.x - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].x;
                real height = mouseInput.worldPos.y - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].y;
				if (io.KeyShift) {
					if (width * height < 0) width = -1 * height;
					else width = height;
				}
                ftVector2 topLeft = {- width / 2, height / 2};
                ftVector2 bottomRight = { width / 2, - height / 2};
				ftVector2 corner1 = mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON];
				ftVector2 corner2 = corner1 + ftVector2(width, height);
				ftVector2 rectCenterPos = (corner1 + corner2) / 2;

                if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
					int bodyType = context->toolsConfig.bodyType;
                    Render::DrawOutlineRect(&context->renderContext, 
                                            topLeft + rectCenterPos, 
                                            bottomRight + rectCenterPos, 
                                            context->style.bodyColors[bodyType]);
                }
                 
                if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                    ftPolygon* box = ftPolygon::createBox(topLeft, bottomRight);

                    int bodyID = Entity::AddBody(&context->database, 
                        ftTransform(rectCenterPos, ftRotation::Angle(0)));
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    body->bodyType = context->toolsConfig.bodyType;
                    body->mass = 1;

                    int colliderID = Entity::AddCollider(&context->database, bodyID, 
                        ftTransform({0, 0}, 0), box);
                    Entity::GetCollider(&context->database, colliderID);

                }


            } 
            else if (context->toolsConfig.shapeType == Entity::SHAPE_TYPE_CIRCLE) {
				ftVector2 dragDelta = mouseInput.worldPos - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON];
                
                if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
                    real radius = sqrt(dragDelta.x * dragDelta.x + dragDelta.y * dragDelta.y);
                    Render::DrawOutlineCircle(&context->renderContext, 
						mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON], 
						radius, 
						context->style.bodyColors[context->toolsConfig.bodyType]);
                }
                if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {

                    real radius = sqrt(dragDelta.x * dragDelta.x + dragDelta.y * dragDelta.y);
        
                    ftCircle *shape = ftCircle::create(radius);
                    
                    int bodyID = Entity::AddBody(&context->database, 
                        ftTransform(mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON], ftRotation::Direction(dragDelta)));
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    body->bodyType = context->toolsConfig.bodyType;
                    body->mass = 1;

                    int colliderID = Entity::AddCollider(&context->database, bodyID, 
                        ftTransform({0,0}, 0), shape);
                    Entity::Collider* collider = Entity::GetCollider(&context->database, colliderID);
                }

            }
            else if (context->toolsConfig.shapeType == Entity::SHAPE_TYPE_POLYGON) {
                static ftVector2 s_vertexes[128];
                static int s_vertexCount = 0;
                if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                    s_vertexes[s_vertexCount] = {mouseInput.worldPos.x, mouseInput.worldPos.y};
                    ++s_vertexCount;
                }
                if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
                    ftPolygon *shape = ftPolygon::create(s_vertexCount, s_vertexes);
                    ftMassProperty massProperty = ftMassComputer::computeForPolygon(*shape, 1, ftVector2(0,0));

                    int bodyID = Entity::AddBody(&context->database, 
                        ftTransform(massProperty.centerOfMass, ftRotation::Angle(0)));
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    body->bodyType = context->toolsConfig.bodyType;
                    body->mass = massProperty.mass;

                    for (int i = 0;i < shape->numVertex; ++i) {
                        shape->vertices[i] -= massProperty.centerOfMass;
                    }
            
                    int colliderID = Entity::AddCollider(&context->database, 
                        bodyID, ftTransform({0, 0}, 0), shape);
                    Entity::Collider* collider = Entity::GetCollider(&context->database, colliderID);
                    collider->body = body;
                    s_vertexCount = 0;
                }

                Render::DrawOutlinePolygon(&context->renderContext, 
					s_vertexes,
					s_vertexCount,
					context->style.bodyColors[context->toolsConfig.bodyType]);
            }
            break;
        }
        case EDITOR_STATE_COPY_BODY: {
            if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
                int refColliderID;
                if (Entity::PointQueryCollider(&context->database, mouseInput.worldPos, &refColliderID)) {
                    s_refCollider = Entity::GetCollider(&context->database, refColliderID);
                } else {
                    s_refCollider = nullptr;
                }
            }

            ftVector2 copyPos = mouseInput.worldPos;
            if (s_refCollider != nullptr) {
                Entity::Body* refBody = s_refCollider->body;
                ftVector2 refDiff = mouseInput.worldPos - refBody->transform.center;
    
                if (fabs(refDiff.x) < fabs(refDiff.y)) refDiff.x = 0;
                else refDiff.y = 0;

                copyPos = refBody->transform.center + refDiff;

                Render::DrawLine(&context->renderContext, 
					refBody->transform.center,
					copyPos, 
					context->style.bodyColors[refBody->bodyType]);
            }
            
            ftAABB aabb = GetSelectedAABB(context);
            ftVector2 selectCenter = (aabb.min + aabb.max) / 2;
            ftVector2 offset = copyPos - selectCenter;
            DrawSelectedCollidersWithOffset(context, offset);

            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
                    int bodyID = context->selectedBodies[i];
                    Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                    ftTransform newTransform(body->transform.center + offset, body->transform.rotation);
					Entity::DeepCopyBody(&context->database, bodyID, newTransform);
                }
                s_refCollider = nullptr;
            }
            break;
        }
        case EDITOR_STATE_REMOVE_BODY: {
            for (int i = 0; i < context->selectedBodies.getSize(); ++i) {
                int bodyID = context->selectedBodies[i];
                Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                Entity::DeleteBody(&context->database, body);
            }

            context->selectedBodies.removeAll();
            context->editorState = EDITOR_STATE_EDIT_BODY;
            break;
        }
        case EDITOR_STATE_SWIPE_COPY: {

            static int s_bodyCountOffset = 0;
            s_bodyCountOffset += mouseInput.wheel;

            ftAABB selectAABB = GetSelectedAABB(context);
            ftVector2 selectCenter = (selectAABB.min + selectAABB.max) / 2;
            ftVector2 diff = mouseInput.worldPos - selectCenter;
            ftVector2 selectDim = selectAABB.max - selectAABB.min;
            if (mouseInput.isDown[MouseInput::RIGHT_BUTTON]) {
                if (fabs(diff.x) < fabs(diff.y)) diff.x = 0;
                else diff.y = 0;
            }
            int bodyCount = 0;
            if (fabs(diff.x) > fabs(diff.y)) bodyCount = fabs(diff.x) / fabs(selectDim.x);
            else bodyCount = fabs(diff.y) / fabs(selectDim.y);
            bodyCount += s_bodyCountOffset;
            ftVector2 spaceDim = diff / bodyCount;

			Overlay::SwipeLine(WorldToScreenSpace(camera, selectCenter), mouseInput.screenPos);

            for (int i = 0; i < bodyCount; ++i) {
                ftVector2 offset = (i + 1) * spaceDim;
                DrawSelectedCollidersWithOffset(context, offset);
            }

            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                for (int i = 0; i < bodyCount; ++i) {
                    ftVector2 bodyDisplacement = (i + 1) * spaceDim;
                    for (int j = 0; j < context->selectedBodies.getSize(); ++j) {
						int bodyID = context->selectedBodies[j];
                        Entity::Body* body = Entity::GetBody(&context->database, bodyID);
                        ftTransform newTransform(body->transform.center + bodyDisplacement, body->transform.rotation);
                        Entity::DeepCopyBody(&context->database, bodyID, newTransform);
                    }
                }
                context->editorState = EDITOR_STATE_EDIT_BODY;
                s_bodyCountOffset = 0;
            }
            break;

        }
        case EDITOR_STATE_MOVE_CAMERA:
            break;
        case EDITOR_STATE_SIMULATION_PAUSED:
        case EDITOR_STATE_SIMULATION_RUNNING: {
            if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
				Overlay::SelectBox(mouseInput.clickScreenPos[MouseInput::LEFT_BUTTON],
					mouseInput.screenPos);
            }
            if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
                ftAABB region = ftAABB::Create(mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON], mouseInput.worldPos);
                context->faltonInfo.selectedColliders.removeAll();
                context->physicsSystem.regionQuery(region, &context->faltonInfo.selectedColliders);
                context->showConfig = false;
				ftContact* selectedContact = nullptr;
				
            }



            break;
        }
		case EDITOR_STATE_ADD_COLLIDER: {

			if (s_refBody != nullptr) {
				ftAABB refAABB = GetBodyAABB(s_refBody);
				Overlay::SelectBox(WorldToScreenSpace(camera, refAABB.min),
					WorldToScreenSpace(camera, refAABB.max));
			}

			switch (context->toolsConfig.shapeType) {
			case Entity::SHAPE_TYPE_CIRCLE: {

				if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
					int refColliderID = -1;
					if (PointQueryCollider(&context->database, mouseInput.worldPos, &refColliderID)) {
						Entity::Collider* refCollider = Entity::GetCollider(&context->database, refColliderID);
						s_refBody = refCollider->body;
					}
					else {
						s_refBody = nullptr;
					}
				}

				if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {
					ftVector2 dragDelta = { mouseInput.worldPos.x - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].x, mouseInput.worldPos.y - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].y };
					real radius = sqrt(dragDelta.x * dragDelta.x + dragDelta.y * dragDelta.y);

					Render::Color color = context->style.bodyColors[context->toolsConfig.bodyType];
					if (s_refBody != nullptr)
						color = context->style.bodyColors[s_refBody->bodyType];
					Render::DrawOutlineCircle(&context->renderContext,
						mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON],
						radius,
						color);
				}

				if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
					ftVector2 dragDelta = { mouseInput.worldPos.x - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].x, mouseInput.worldPos.y - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].y };
					real radius = sqrt(dragDelta.x * dragDelta.x + dragDelta.y * dragDelta.y);

					ftCircle *shape = ftCircle::create(radius);

					if (s_refBody == nullptr) {
						int bodyID = Entity::AddBody(&context->database,
							ftTransform(mouseInput.worldPos, ftRotation::Direction(dragDelta)));
						s_refBody = Entity::GetBody(&context->database, bodyID);
						s_refBody->bodyType = context->toolsConfig.bodyType;
						s_refBody->mass = 1;
					}

					ftVector2 localPos = mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON] - s_refBody->transform.center;
					localPos = s_refBody->transform.rotation.invRotate(localPos);
					real localAngle = ftRotation::Direction(dragDelta).angle - s_refBody->transform.rotation.angle;
					int colliderID = Entity::AddCollider(&context->database, s_refBody->bodyID,
						ftTransform(localPos, localAngle), shape);
					Entity::Collider* collider = Entity::GetCollider(&context->database, colliderID);
				}
				break;
			}
			case Entity::SHAPE_TYPE_SQUARE: {
				real width = mouseInput.worldPos.x - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].x;
				real height = mouseInput.worldPos.y - mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].y;
				ftVector2 topLeft = { -width / 2, height / 2 };
				ftVector2 bottomRight = { width / 2, -height / 2 };
				ftVector2 rectCenterPos = { (mouseInput.worldPos.x + mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].x) / 2,
					(mouseInput.worldPos.y + mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON].y) / 2 };


				if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
					int refColliderID = -1;
					if (PointQueryCollider(&context->database, mouseInput.worldPos, &refColliderID)) {
						Entity::Collider* refCollider = Entity::GetCollider(&context->database, refColliderID);
						s_refBody = refCollider->body;
					}
					else {
						s_refBody = nullptr;
					}
				}

				if (mouseInput.isDragging[MouseInput::LEFT_BUTTON]) {

					Render::Color color = context->style.bodyColors[context->toolsConfig.bodyType];
					if (s_refBody != nullptr)
						color = context->style.bodyColors[s_refBody->bodyType];

					ftVector2 center = (mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON] + mouseInput.worldPos) / 2;
					Render::DrawOutlineRect(&context->renderContext,
						topLeft + center,
						bottomRight + center,
						color);
				}

				if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {

					ftPolygon* box = ftPolygon::createBox(topLeft, bottomRight);
					if (s_refBody == nullptr) {
						int bodyID = Entity::AddBody(&context->database,
							ftTransform(rectCenterPos, ftRotation::Angle(0)));
						s_refBody = Entity::GetBody(&context->database, bodyID);
						s_refBody->bodyType = context->toolsConfig.bodyType;
						s_refBody->mass = 1;
					}

					ftVector2 center = (mouseInput.clickWorldPos[MouseInput::LEFT_BUTTON] + mouseInput.worldPos) / 2;
					ftVector2 localPos = center - s_refBody->transform.center;
					localPos = s_refBody->transform.rotation.invRotate(localPos);
					real localAngle = -1 * s_refBody->transform.rotation.angle;
					int colliderID = Entity::AddCollider(&context->database, s_refBody->bodyID,
						ftTransform(localPos, localAngle), box);
					Entity::Collider* collider = Entity::GetCollider(&context->database, colliderID);

				}
				break;
			}
			case Entity::SHAPE_TYPE_POLYGON: {
				static ftVector2 s_vertexes[20];
				static int s_vertexCount = 0;
				if (mouseInput.isReleased[MouseInput::RIGHT_BUTTON]) {
					if (s_vertexCount == 0) {
						int refColliderID = -1;
						if (PointQueryCollider(&context->database, mouseInput.worldPos, &refColliderID)) {
							Entity::Collider* refCollider = Entity::GetCollider(&context->database, refColliderID);
							s_refBody = refCollider->body;
						}
						else {
							s_refBody = nullptr;
						}
					}
					else {
						ftPolygon *shape = ftPolygon::create(s_vertexCount, s_vertexes);
						ftMassProperty massProperty = ftMassComputer::computeForPolygon(*shape, 1, ftVector2(0, 0));

						if (s_refBody == nullptr) {
							int bodyID = Entity::AddBody(&context->database,
								ftTransform(massProperty.centerOfMass, ftRotation::Angle(0)));
							s_refBody = Entity::GetBody(&context->database, bodyID);
							s_refBody->bodyType = context->toolsConfig.bodyType;
							s_refBody->mass = 1;
						}

						for (int i = 0; i < shape->numVertex; ++i) {
							shape->vertices[i] -= massProperty.centerOfMass;
						}

						ftVector2 localPos = massProperty.centerOfMass - s_refBody->transform.center;
						localPos = s_refBody->transform.rotation.invRotate(localPos);
						real angle = -1 * s_refBody->transform.rotation.angle;

						int colliderID = Entity::AddCollider(&context->database,
							s_refBody->bodyID,
							ftTransform(localPos, angle),
							shape);
						s_vertexCount = 0;
					}
				}
				if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
					s_vertexes[s_vertexCount] = { mouseInput.worldPos.x, mouseInput.worldPos.y };
					++s_vertexCount;
				}
				Render::DrawOutlinePolygon(&context->renderContext,
					s_vertexes,
					s_vertexCount,
					context->style.bodyColors[context->toolsConfig.bodyType]);
				break;
			}
			}
			break;
		}
		case EDITOR_STATE_EDIT_JOINT: {
			int hoveredJointID = -1;
			if (overCanvas && PointQueryJoint(&context->database,
				mouseInput.worldPos,
				10 / context->camera.scale,
				&hoveredJointID)) {
				Entity::Joint* joint = Entity::GetJoint(&context->database, hoveredJointID);
				HighlightBody(context,
					joint->body[0]->bodyID,
					context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_A]);
				HighlightBody(context,
					joint->body[1]->bodyID,
					context->style.hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_B]);
			}

			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				if (!PointQueryJoint(&context->database,
					mouseInput.worldPos,
					10 /context->camera.scale,
					&context->selectedJoint)) {
					context->selectedJoint = -1;
				} else {
					context->showConfig = false;
					Entity::Joint* joint = Entity::GetJoint(&context->database, context->selectedJoint);
					switch (joint->jointType) {
						case Entity::JOINT_TYPE_DISTANCE:
							context->editorState = EDITOR_STATE_EDIT_JOINT_DISTANCE;
							break;
						case Entity::JOINT_TYPE_DYNAMO:
							context->editorState = EDITOR_STATE_EDIT_JOINT_DYNAMO;
							break;
						case Entity::JOINT_TYPE_HINGE:
							context->editorState = EDITOR_STATE_EDIT_JOINT_HINGE;
							break;
						case Entity::JOINT_TYPE_PISTON:
							context->editorState = EDITOR_STATE_EDIT_JOINT_PISTON;
							break;
						case Entity::JOINT_TYPE_SPRING:
							context->editorState = EDITOR_STATE_EDIT_JOINT_SPRING;
							break;
					}
				}
			}

			break;
		}
		case EDITOR_STATE_EDIT_JOINT_HINGE: {
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {

			}
			break;
		}
		case EDITOR_STATE_EDIT_JOINT_PISTON: {
			Entity::Joint* joint = Entity::GetJoint(&context->database, context->selectedJoint);
			ftVector2 screenAnchor = WorldToScreenSpace(camera, joint->body[0]->transform * joint->piston.localAnchorA);
			ftVector2 screenBodyA = WorldToScreenSpace(camera, joint->body[0]->transform.center);
			ftVector2 screenBodyB = WorldToScreenSpace(camera, joint->body[1]->transform.center);
			Overlay::PistonAxis(screenAnchor, {joint->piston.axis.x, -joint->piston.axis.y});
			Overlay::JointToBodyLinkA(screenAnchor, screenBodyA);
			Overlay::JointToBodyLinkA(screenAnchor, screenBodyB);
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {

			}
			break;
		}
		case EDITOR_STATE_ADD_JOINT: {
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				int bodyID = -1;
				if (PointQueryBody(&context->database, 
					mouseInput.worldPos, 
					10 / context->camera.scale,
					&bodyID)) {
					s_body[s_bodyCount] = Entity::GetBody(&context->database, bodyID);
					++s_bodyCount;
				}
			}
			if (s_bodyCount == 2) {
				switch (context->toolsConfig.jointType) {
				case Entity::JOINT_TYPE_HINGE:
					context->editorState = EDITOR_STATE_ADD_JOINT_HINGE;
					break;
				case Entity::JOINT_TYPE_DISTANCE:
					context->editorState = EDITOR_STATE_ADD_JOINT_DISTANCE;
					break;
				case Entity::JOINT_TYPE_DYNAMO:
					context->editorState = EDITOR_STATE_ADD_JOINT_DYNAMO;
					break;
				case Entity::JOINT_TYPE_PISTON:
					context->editorState = EDITOR_STATE_ADD_JOINT_PISTON;
					break;
				case Entity::JOINT_TYPE_SPRING:
					context->editorState = EDITOR_STATE_ADD_JOINT_SPRING;
					break;
				}
			}
			break;
		}
		case EDITOR_STATE_ADD_JOINT_HINGE: {
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				Entity::CreateHingeJoint(&context->database,
					s_body[0]->bodyID,
					s_body[1]->bodyID,
					mouseInput.worldPos);
				s_bodyCount = 0;
				context->editorState = EDITOR_STATE_ADD_JOINT;
			}
			break;
		}
		case EDITOR_STATE_ADD_JOINT_DISTANCE: {
			static ftVector2 s_anchor[2];
			static int s_anchorCount = 0;
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				s_anchor[s_anchorCount] = mouseInput.worldPos;
				++s_anchorCount;
			}
			if (s_anchorCount == 2) {
				ftVector2 localAnchorA = s_body[0]->transform.invTransform(s_anchor[0]);
				ftVector2 localAnchorB = s_body[1]->transform.invTransform(s_anchor[1]);
				Entity::CreateDistanceJoint(&context->database,
					s_body[0]->bodyID,
					s_body[1]->bodyID,
					localAnchorA,
					localAnchorB);
				s_anchorCount = 0;
				s_bodyCount = 0;
				context->editorState = EDITOR_STATE_ADD_JOINT;
			}
			break;
		}
		case EDITOR_STATE_ADD_JOINT_DYNAMO: {
			Entity::CreateDynamoJoint(&context->database,
				s_body[0]->bodyID,
				s_body[1]->bodyID,
				0,
				0);
			s_bodyCount = 0;
			context->editorState = EDITOR_STATE_ADD_JOINT;
			break;
		}
		case EDITOR_STATE_ADD_JOINT_PISTON: {
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				ftVector2 localAnchorA = s_body[0]->transform.invTransform(mouseInput.worldPos);
				ftVector2 localAnchorB = s_body[1]->transform.invTransform(mouseInput.worldPos);
				Entity::CreatePistonJoint(&context->database, 
					s_body[0]->bodyID,
					s_body[1]->bodyID,
					localAnchorA,
					localAnchorB,
					ftVector2(1, 1).unit());
				s_bodyCount = 0;
				context->editorState = EDITOR_STATE_ADD_JOINT;
			}
			break;
		}
		case EDITOR_STATE_ADD_JOINT_SPRING: {
			static ftVector2 s_anchor[2];
			static int s_anchorCount = 0;
			if (mouseInput.isReleased[MouseInput::LEFT_BUTTON]) {
				s_anchor[s_anchorCount] = mouseInput.worldPos;
				++s_anchorCount;
			}
			if (s_anchorCount == 2) {
				ftVector2 localAnchorA = s_body[0]->transform.invTransform(s_anchor[0]);
				ftVector2 localAnchorB = s_body[1]->transform.invTransform(s_anchor[1]);
				int jointID = Entity::CreateSpringJoint(&context->database,
					s_body[0]->bodyID,
					s_body[1]->bodyID,
					localAnchorA,
					localAnchorB);
				Entity::Joint* joint = Entity::GetJoint(&context->database, jointID);
				joint->spring.restLength = -1;
				joint->spring.stiffness = 1;
				s_anchorCount = 0;
				s_bodyCount = 0;
				context->editorState = EDITOR_STATE_ADD_JOINT;
			}
			break;
		}
		}
		
		Render::Render(&context->renderContext);
		Overlay::Render();

    }
}
