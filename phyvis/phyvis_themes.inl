// Included inside namespace Phyvis. UI and scene colors share one palette.
struct Theme {
    const char* name;
    ImVec4 surface, canvas, text, subdued, divider;
    ImVec4 accent, onAccent, warning, danger;
    ImVec4 fixed, kinematic, dynamic, secondLink;
};

static ImVec4 Rgb(unsigned hex) {
    return ImColor(int(hex >> 16), int((hex >> 8) & 255), int(hex & 255));
}

static const Theme themes[] = {
    { "Midnight", Rgb(0x1a222e), Rgb(0x10161f), Rgb(0xe8eff8), Rgb(0x9dafc3), Rgb(0x344152),
      Rgb(0x5adcc4), Rgb(0x092426), Rgb(0xffbb69), Rgb(0xff9d95),
      Rgb(0xfab064), Rgb(0xbd9cff), Rgb(0x54c7fa), Rgb(0xffb869) },
    { "Ember", Rgb(0x2c2528), Rgb(0x1d191c), Rgb(0xfff2e6), Rgb(0xcab6ad), Rgb(0x514349),
      Rgb(0xffa573), Rgb(0x32180d), Rgb(0xffd475), Rgb(0xff979f),
      Rgb(0xffcd76), Rgb(0xe6a3fa), Rgb(0x67dacc), Rgb(0x67dacc) },
    { "Daylight", Rgb(0xf6f8fc), Rgb(0xe8eef5), Rgb(0x172439), Rgb(0x475971), Rgb(0xc4cfdd),
      Rgb(0x144ca8), Rgb(0xffffff), Rgb(0x924900), Rgb(0xa52333),
      Rgb(0xae540b), Rgb(0x773cae), Rgb(0x007587), Rgb(0xac4700) }
};
static const Theme* theme = &themes[0];

static ImVec4 Mix(ImVec4 a, ImVec4 b, float t) {
    return { ImLerp(a.x, b.x, t), ImLerp(a.y, b.y, t), ImLerp(a.z, b.z, t), 1 };
}

static Render::Color SceneColor(ImVec4 c, float alpha = 1) {
    return { c.x, c.y, c.z, alpha };
}

static void ApplyTheme(Style* style, const Theme& t) {
    theme = &t;
    auto* colors = ImGui::GetStyle().Colors;
    const auto neutral = [&](float amount) { return Mix(t.surface, t.text, amount); };
    const auto tint = [&](float amount) { return Mix(t.surface, t.accent, amount); };
    colors[ImGuiCol_Text] = t.text;
    colors[ImGuiCol_TextDisabled] = t.subdued;
    colors[ImGuiCol_WindowBg] = colors[ImGuiCol_ChildWindowBg] = t.surface;
    colors[ImGuiCol_PopupBg] = colors[ImGuiCol_ComboBg] = neutral(0.035f);
    colors[ImGuiCol_Border] = t.divider;
    colors[ImGuiCol_BorderShadow] = ImColor(0, 0, 0, 0);
    colors[ImGuiCol_TitleBg] = colors[ImGuiCol_TitleBgActive] = neutral(0.1f);
    colors[ImGuiCol_TitleBgCollapsed] = colors[ImGuiCol_MenuBarBg] = t.surface;
    colors[ImGuiCol_FrameBg] = t.canvas;
    colors[ImGuiCol_FrameBgHovered] = tint(0.12f);
    colors[ImGuiCol_FrameBgActive] = tint(0.18f);
    colors[ImGuiCol_Button] = neutral(0.10f);
    colors[ImGuiCol_ButtonHovered] = tint(0.16f);
    colors[ImGuiCol_ButtonActive] = tint(0.23f);
    colors[ImGuiCol_Header] = tint(0.10f);
    colors[ImGuiCol_HeaderHovered] = tint(0.17f);
    colors[ImGuiCol_HeaderActive] = tint(0.24f);
    colors[ImGuiCol_CheckMark] = colors[ImGuiCol_SliderGrab] = t.accent;
    colors[ImGuiCol_SliderGrabActive] = Mix(t.accent, t.text, 0.35f);
    colors[ImGuiCol_TextSelectedBg] = tint(0.30f);
    colors[ImGuiCol_Column] = colors[ImGuiCol_ScrollbarBg] = t.divider;
    colors[ImGuiCol_ScrollbarGrab] = neutral(0.35f);
    colors[ImGuiCol_ScrollbarGrabHovered] = colors[ImGuiCol_ScrollbarGrabActive] = t.subdued;
    colors[ImGuiCol_PlotLines] = colors[ImGuiCol_PlotHistogram] = t.accent;
    colors[ImGuiCol_PlotLinesHovered] = colors[ImGuiCol_PlotHistogramHovered] = t.warning;
    colors[ImGuiCol_ModalWindowDarkening] = ImColor(4, 8, 17, 164);

    style->canvasColor = SceneColor(t.canvas);
    style->gridColor = SceneColor(Mix(t.canvas, t.text, 0.10f));
    style->axisColor = SceneColor(Mix(t.canvas, t.text, 0.26f));
    style->bodyColors[Entity::BODY_TYPE_STATIC] = SceneColor(t.fixed);
    style->bodyColors[Entity::BODY_TYPE_KINEMATIC] = SceneColor(t.kinematic);
    style->bodyColors[Entity::BODY_TYPE_DYNAMIC] = SceneColor(t.dynamic);
    style->hightlightColors[Style::HIGHLIGHT_COLOR_SELECT_BODY] = SceneColor(t.accent, 0.55f);
    style->hightlightColors[Style::HIGHLIGHT_COLOR_HOVER_BODY] = SceneColor(t.dynamic, 0.24f);
    style->hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_A] = SceneColor(t.accent, 0.6f);
    style->hightlightColors[Style::HIGHLIGHT_COLOR_JOINT_BODY_B] = SceneColor(t.secondLink, 0.6f);

    auto* guide = Overlay::g_Style.colors;
    guide[Overlay::COLOR_ID_SELECTION] = SceneColor(t.warning);
    guide[Overlay::COLOR_ID_BODY_X_AXIS] = guide[Overlay::COLOR_ID_REF_X_AXIS] = SceneColor(t.danger);
    guide[Overlay::COLOR_ID_BODY_Y_AXIS] = guide[Overlay::COLOR_ID_REF_Y_AXIS] = SceneColor(t.dynamic);
    guide[Overlay::COLOR_ID_SNAP] = guide[Overlay::COLOR_ID_REF_POINT] = SceneColor(t.text);
    guide[Overlay::COLOR_ID_SWIPE_COPY_LINE] = SceneColor(t.subdued);
    guide[Overlay::COLOR_ID_CONTACT] = SceneColor(t.warning);
    guide[Overlay::COLOR_ID_JOINT_SIGIL] = guide[Overlay::COLOR_ID_JOINT_JOINT_LINK] = SceneColor(t.text);
    guide[Overlay::COLOR_ID_JOINT_LINK_A] = SceneColor(t.accent);
    guide[Overlay::COLOR_ID_JOINT_LINK_B] = SceneColor(t.secondLink);
}

// Store the name so reordering the palette doesn't change a saved preference.
static const char* themeFile = "phyvis-theme.txt";

static int LoadTheme() {
    FILE* file = fopen(themeFile, "r");
    if (!file) return 0;
    char name[32] = {};
    fgets(name, sizeof(name), file);
    fclose(file);
    name[strcspn(name, "\r\n")] = 0;
    for (int i = 0; i < IM_ARRAYSIZE(themes); ++i)
        if (strcmp(name, themes[i].name) == 0) return i;
    return 0;
}

static void ThemeMenu(Context* context) {
    if (ImGui::Button("Theme", ImVec2(68, 32))) ImGui::OpenPopup("Color theme");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Color theme  /  %s", theme->name);
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMin().x, toolbarHeight - 4));
    if (!ImGui::BeginPopup("Color theme")) return;
    for (int i = 0; i < IM_ARRAYSIZE(themes); ++i) {
        const auto& option = themes[i];
        if (ImGui::Selectable(option.name, context->themeIndex == i, 0, ImVec2(164, 23)))
            context->themeIndex = i;
        const ImVec2 end = ImGui::GetItemRectMax();
        auto* draw = ImGui::GetWindowDrawList();
        const ImVec2 start(end.x - 66, end.y - 25);
        draw->AddRectFilled(start, ImVec2(end.x - 6, end.y - 5), ImColor(option.surface), 4);
        draw->AddRect(start, ImVec2(end.x - 6, end.y - 5), ImColor(option.divider), 4);
        float x = start.x + 14;
        for (auto color : {option.accent, option.fixed, option.dynamic}) {
            draw->AddCircleFilled(ImVec2(x, start.y + 10), 5, ImColor(color), 16);
            x += 16;
        }
    }
    if (ImGui::IsKeyPressed(GLFW_KEY_ESCAPE, false)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}
