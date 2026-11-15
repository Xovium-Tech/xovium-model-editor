#pragma once
#include "../backend/world.hpp"

// All coordinates shown here are in the Gazebo world frame. Project edits stay
// in memory until Save, including when a user closes the window during an edit.
void editWorld(const fs::path &path, int frames, const std::string &screenshot,
               const std::string &report) {
    xovium::World world(path);
    Json data = world.settings();
    std::vector<Json> undo, redo;
    std::string status, selected;
    if (!data["models"].empty()) selected = data["models"].begin().key();
    bool active = false, done = false;
    const auto boxes = world.footprints();
    float scale = boxes.empty() ? 10.f : 1.3f;
    if (!boxes.empty()) selected = boxes.front().model;
    auto history = [&](auto &from, auto &to) {
        if (from.empty()) return;
        to.push_back(data);
        data = from.back();
        from.pop_back();
        status.clear();
    };
    for (int frame = 1; !done; frame++) {
        const bool close = WindowShouldClose();
        if (close && data == world.settings()) break;
        BeginDrawing();
        ClearBackground({14, 19, 24, 255});
        rlImGuiBegin();
        ui::SetNextWindowPos({0, 0});
        ui::SetNextWindowSize({float(GetScreenWidth()), float(GetScreenHeight())});
        ui::Begin("World", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
        ui::TextColored(accent, "X O V I U M  /  WORLD EDITOR");
        ui::SameLine();
        ui::TextDisabled("  %s%s", data.at("name").get<std::string>().c_str(),
                         data == world.settings() ? "" : " *");
        ui::Spacing();
        bool ctrl = ui::GetIO().KeyCtrl && !ui::GetIO().WantTextInput;
        if (ui::Button("Save world", {130, 32}) || (ctrl && IsKeyPressed(KEY_S))) {
            try {
                world.save(data, path);
                status = "World saved";
            } catch (const std::exception &e) {
                status = e.what();
            }
        }
        ui::SameLine();
        if (ui::Button("Undo", {86, 32}) || (ctrl && IsKeyPressed(KEY_Z))) history(undo, redo);
        ui::SameLine();
        if (ui::Button("Redo", {86, 32}) || (ctrl && IsKeyPressed(KEY_Y))) history(redo, undo);
        ui::SameLine();
        ui::TextWrapped("%s", status.c_str());
        ui::Separator();
        Json previous = data;
        ui::BeginChild("settings", {365, -36}, ImGuiChildFlags_Borders);
        ui::TextColored(accent, "GEOGRAPHIC ORIGIN");
        auto input = [&](const char *name, Json &value, const char *format = "%.3f") {
            double number = value.get<double>();
            ui::TextUnformatted(name);
            ui::SetNextItemWidth(-1);
            ui::PushID(name);
            if (ui::InputDouble("##value", &number, 0, 0, format)) value = number;
            ui::PopID();
        };
        input("Latitude (degrees)", data["latitude"], "%.8f");
        input("Longitude (degrees)", data["longitude"], "%.8f");
        input("Elevation above sea level (m)", data["elevation"]);
        input("Xovium spawn heading (degrees)", data["heading"]);
        ui::TextDisabled("0 north, 90 east, 180 south, 270 west");
        ui::Spacing();
        ui::Separator();
        ui::TextColored(accent, "GAZEBO PHYSICS");
        input("Maximum step (s)", data["step"], "%.6f");
        input("Real-time factor", data["factor"]);
        ui::TextWrapped("A factor of 1 targets real time. Zero runs as fast as possible.");
        ui::Spacing();
        ui::Separator();
        ui::TextColored(accent, "MODEL PLACEMENT");
        if (selected.empty()) ui::TextWrapped("No directly placed models in this world.");
        else {
            ui::SetNextItemWidth(-1);
            if (ui::BeginCombo("##objects", selected.c_str())) {
                for (auto &[key, p] : data["models"].items())
                    if (ui::Selectable(key.c_str(), selected == key)) selected = key;
                ui::EndCombo();
            }
            auto &p = data["models"][selected];
            input("East (m)", p[0]);
            input("North (m)", p[1]);
            input("Up (m)", p[2]);
            input("Yaw (rad)", p[5], "%.6f");
        }
        ui::EndChild();
        ui::SameLine();
        ui::BeginChild("plan", {0, -36}, ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ui::TextColored(accent, "PLAN VIEW");
        ui::SameLine();
        ui::TextDisabled("  Drag a model origin to move it. The arrow shows the starting heading.");
        ui::SetNextItemWidth(220);
        ui::SliderFloat("Pixels per metre", &scale, .1f, 60.f, "%.2f", ImGuiSliderFlags_Logarithmic);
        ImVec2 min = ui::GetCursorScreenPos(), size = ui::GetContentRegionAvail();
        ImVec2 max{min.x + size.x, min.y + size.y}, c{min.x + size.x / 2, min.y + size.y / 2};
        auto draw = ui::GetWindowDrawList();
        draw->PushClipRect(min, max, true);
        draw->AddRectFilled(min, max, IM_COL32(14, 22, 30, 255));
        const auto grid = IM_COL32(39, 55, 66, 255), ink = IM_COL32(180, 203, 217, 255);
        float spacing = scale * std::pow(10.f, std::ceil(std::log10(24.f / scale)));
        for (float x = c.x - spacing * std::floor(size.x / 2 / spacing); x < max.x; x += spacing)
            draw->AddLine({x, min.y}, {x, max.y}, grid);
        for (float y = c.y - spacing * std::floor(size.y / 2 / spacing); y < max.y; y += spacing)
            draw->AddLine({min.x, y}, {max.x, y}, grid);
        draw->AddText({c.x - 6, min.y + 10}, ink, "N");
        draw->AddText({max.x - 20, c.y - 8}, ink, "E");
        for (const auto &box : boxes) {
            const auto &p = data["models"].at(box.model);
            float yaw = p[5].get<float>();
            auto corner = [&](int right, int top) {
                float x = box.east + right * box.width / 2, y = box.north + top * box.length / 2;
                return ImVec2{c.x + scale * (p[0].get<float>() + x * std::cos(yaw) - y * std::sin(yaw)),
                              c.y - scale * (p[1].get<float>() + x * std::sin(yaw) + y * std::cos(yaw))};
            };
            auto a = corner(-1, -1), b = corner(-1, 1), d = corner(1, -1), e = corner(1, 1);
            draw->AddQuadFilled(a, b, e, d, IM_COL32(53, 78, 93, 220));
            draw->AddQuad(a, b, e, d, IM_COL32(116, 149, 169, 210));
        }
        for (auto &[key, p] : data["models"].items()) {
            ImVec2 pos{c.x + p[0].get<float>() * scale, c.y - p[1].get<float>() * scale};
            ui::PushID(key.c_str());
            ui::SetCursorScreenPos({pos.x - 8, pos.y - 8});
            ui::InvisibleButton("origin", {16, 16});
            if (ui::IsItemActivated()) selected = key;
            if (ui::IsItemActive() && ui::IsMouseDragging(ImGuiMouseButton_Left)) {
                p[0] = p[0].get<double>() + ui::GetIO().MouseDelta.x / scale;
                p[1] = p[1].get<double>() - ui::GetIO().MouseDelta.y / scale;
            }
            ui::PopID();
            auto color = selected == key ? IM_COL32(255, 186, 98, 255) : ink;
            draw->AddCircleFilled(pos, 5, color);
            draw->AddText({pos.x + 9, pos.y + 5}, color, key.c_str());
        }
        const float a = data["heading"].get<float>() * DEG2RAD;
        auto point = [&](float distance, float side) {
            return ImVec2{c.x + distance * std::sin(a) + side * std::cos(a),
                          c.y - distance * std::cos(a) + side * std::sin(a)};
        };
        const auto teal = IM_COL32(66, 211, 183, 255);
        draw->AddLine(c, point(54, 0), teal, 3);
        draw->AddTriangleFilled(point(68, 0), point(49, 8), point(49, -8), teal);
        draw->AddText({min.x + 10, max.y - 28}, ink, TextFormat("Grid   %.1f m", spacing / scale));
        draw->PopClipRect();
        ui::EndChild();
        ui::TextDisabled("%s", path.c_str());
        if (data != previous) {
            if (!active) {
                undo.push_back(previous);
                if (undo.size() > 100) undo.erase(undo.begin());
                redo.clear();
            }
            active = true;
            status.clear();
        }
        if (!ui::IsAnyItemActive()) active = false;
        if (close) ui::OpenPopup("Discard world edits?");
        if (ui::BeginPopupModal("Discard world edits?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            if (ui::Button("Keep editing")) ui::CloseCurrentPopup();
            ui::SameLine();
            if (ui::Button("Discard")) done = true;
            ui::EndPopup();
        }
        ui::End();
        rlImGuiEnd();
        EndDrawing();
        if (frames > 0 && frame >= frames) {
            if (!screenshot.empty()) {
                Image image = LoadImageFromScreen();
                ExportImage(image, screenshot.c_str());
                UnloadImage(image);
            }
            break;
        }
    }
    if (!report.empty()) writeJson(report, data);
}
