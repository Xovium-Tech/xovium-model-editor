#include "world.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace xovium {
namespace {
using Element = tinyxml2::XMLElement;
constexpr double radians = 3.141592653589793 / 180;
std::string read(const fs::path &path) {
    if (!fs::is_regular_file(path) || fs::is_symlink(path) || fs::file_size(path) > 16 * 1024 * 1024)
        throw std::runtime_error("Choose a regular world SDF file up to 16 MiB");
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open " + path.string());
    return {std::istreambuf_iterator<char>(input), {}};
}
Element *child(Element *node, const char *name) {
    auto existing = node->FirstChildElement(name);
    return existing ? existing : node->InsertNewChildElement(name);
}
double scalar(Element *node, const char *name, double fallback) {
    auto entry = node ? node->FirstChildElement(name) : nullptr;
    if (!entry) return fallback;
    std::istringstream input(entry->GetText() ? entry->GetText() : "");
    double value;
    if (!(input >> value) || !std::isfinite(value) || !(input >> std::ws).eof())
        throw std::runtime_error(std::string("Invalid world field ") + name);
    return value;
}
Json pose(Element *node) {
    auto p = node->FirstChildElement("pose");
    if (!p) return {0., 0., 0., 0., 0., 0.};
    if (p->FirstAttribute()) return nullptr; // Leave relative, degree and quaternion poses untouched.
    std::istringstream input(p->GetText() ? p->GetText() : "");
    Json result = Json::array();
    double x;
    while (input >> x) result.push_back(x);
    if (result.size() != 6 || !input.eof()) throw std::runtime_error("Expected six SDF pose values");
    return result;
}
std::string vectorText(const Json &values) {
    std::ostringstream result;
    result << std::setprecision(17);
    for (auto &value : values) result << value.get<double>() << ' ';
    return result.str();
}
Element *spawn(Element *world) {
    Element *found = nullptr;
    for (auto f = world->FirstChildElement("frame"); f; f = f->NextSiblingElement("frame"))
        if (f->Attribute("name", "xovium_spawn")) {
            if (found || f->Attribute("attached_to"))
                throw std::runtime_error("Use one world-relative xovium_spawn frame");
            found = f;
        }
    return found;
}
void check(const Json &value, double low, double high, const std::string &name) {
    if (!value.is_number() || !std::isfinite(value.get<double>()) || value < low || value > high)
        throw std::runtime_error("Invalid or out-of-range " + name);
}
} // namespace

World::World(const fs::path &path) : file(path), source(read(path)) {
    if (source.find("<!DOCTYPE") != std::string::npos || source.find('\0') != std::string::npos ||
        xml.Parse(source.data(), source.size()) != tinyxml2::XML_SUCCESS)
        throw std::runtime_error("Invalid SDF XML or unsupported DOCTYPE");
    auto root = xml.FirstChildElement("sdf");
    world = root ? root->FirstChildElement("world") : nullptr;
    if (!world || world->NextSiblingElement("world") || !world->Attribute("name") ||
        root->FirstChildElement("model") || xml.RootElement() != root || root->NextSiblingElement())
        throw std::runtime_error("Choose an SDF with exactly one named world");
    auto coordinates = world->FirstChildElement("spherical_coordinates");
    auto physics = world->FirstChildElement("physics");
    auto frame = spawn(world);
    auto start = frame ? pose(frame) : Json{0, 0, 0, 0, 0, 0};
    if (start.is_null() || start[3] != 0 || start[4] != 0)
        throw std::runtime_error("Use a level, world-relative spawn pose in radians");
    original = {{"name", world->Attribute("name")},
                {"latitude", scalar(coordinates, "latitude_deg", 0)},
                {"longitude", scalar(coordinates, "longitude_deg", 0)},
                {"elevation", scalar(coordinates, "elevation", 0)},
                {"heading", std::fmod(450.0 - std::fmod(start[5].get<double>() / radians, 360.), 360.)},
                {"step", scalar(physics, "max_step_size", .001)},
                {"factor", scalar(physics, "real_time_factor", 1)},
                {"models", Json::object()}};
    for (auto m = world->FirstChildElement("model"); m; m = m->NextSiblingElement("model")) {
        auto name = m->Attribute("name");
        auto p = pose(m);
        if (!name || p.is_null()) continue;
        if (original["models"].contains(name)) throw std::runtime_error("Duplicate world model");
        original["models"][name] = p;
    }
}

// Plan view supports boxes aligned with a model's local axes. Other geometry
// retains its origin marker and is preserved unchanged in the SDF.
std::vector<World::Box> World::footprints() const {
    std::vector<Box> result;
    for (auto m = world->FirstChildElement("model"); m; m = m->NextSiblingElement("model")) {
        const auto name = m->Attribute("name");
        if (!name || !original["models"].contains(name)) continue;
        for (auto l = m->FirstChildElement("link"); l; l = l->NextSiblingElement("link")) {
            auto link = pose(l);
            if (link.is_null() || link[3] != 0 || link[4] != 0 || link[5] != 0) continue;
            for (auto v = l->FirstChildElement("visual"); v; v = v->NextSiblingElement("visual")) {
                auto geometry = v->FirstChildElement("geometry");
                auto box = geometry ? geometry->FirstChildElement("box") : nullptr;
                auto size = box ? box->FirstChildElement("size") : nullptr;
                if (!size || !size->GetText()) continue;
                auto p = pose(v);
                if (p.is_null() || p[3] != 0 || p[4] != 0 || p[5] != 0) continue;
                std::istringstream dims(size->GetText());
                float w, h;
                if ((dims >> w >> h) && w > 0 && h > 0)
                    result.push_back({name, link[0].get<float>() + p[0].get<float>(),
                                      link[1].get<float>() + p[1].get<float>(), w, h});
            }
        }
    }
    return result;
}

void World::save(const Json &s, const fs::path &output) {
    if (s.size() != original.size() || s.at("name") != original["name"] ||
        !s.at("models").is_object() || s.at("models").size() != original["models"].size())
        throw std::runtime_error("World or model list changed");
    check(s.at("latitude"), -90, 90, "latitude");
    check(s.at("longitude"), -180, 180, "longitude");
    check(s.at("elevation"), -1000, 100000, "elevation");
    check(s.at("heading"), 0, 360, "heading");
    check(s.at("step"), 0.000001, 1, "physics step");
    check(s.at("factor"), 0, 1000, "real-time factor");
    for (auto &[key, p] : original.at("models").items()) {
        auto &edited = s.at("models").at(key);
        if (!edited.is_array() || edited.size() != p.size()) throw std::runtime_error("Invalid pose");
        for (auto &x : edited) check(x, -1e9, 1e9, "model pose");
    }
    if (read(file) != source) throw std::runtime_error("World changed on disk. Reopen before editing.");
    if (output != file && (fs::exists(output) || fs::is_symlink(output)))
        throw std::runtime_error("Choose a new output file");
    // Rebuild from the last successful save so failed writes can safely be retried.
    xml.Parse(source.data(), source.size());
    world = xml.FirstChildElement("sdf")->FirstChildElement("world");
    auto field = [&](const char *section, const char *tag, const char *key) {
        if (s.at(key) == original.at(key)) return;
        auto group = child(world, section);
        if (std::string(section) == "physics" && !group->Attribute("name")) {
            group->SetAttribute("name", "default_physics");
            group->SetAttribute("type", "ignored");
        }
        child(group, tag)->SetText(s.at(key).get<double>());
    };
    field("spherical_coordinates", "latitude_deg", "latitude");
    field("spherical_coordinates", "longitude_deg", "longitude");
    field("spherical_coordinates", "elevation", "elevation");
    field("physics", "max_step_size", "step");
    field("physics", "real_time_factor", "factor");
    if (s.at("heading") != original["heading"]) {
        auto f = spawn(world);
        if (!f) {
            f = world->InsertNewChildElement("frame");
            f->SetAttribute("name", "xovium_spawn");
        }
        auto p = pose(f);
        p[5] = (90 - s.at("heading").get<double>()) * radians;
        child(f, "pose")->SetText(vectorText(p).c_str());
    }
    for (auto m = world->FirstChildElement("model"); m; m = m->NextSiblingElement("model")) {
        auto name = m->Attribute("name");
        if (name && s.at("models").contains(name) && s["models"][name] != original["models"][name])
            child(m, "pose")->SetText(vectorText(s["models"][name]).c_str());
    }
    tinyxml2::XMLPrinter printer;
    xml.Print(&printer);
    std::string tmp = output.string() + ".XXXXXX";
    int fd = mkstemp(tmp.data());
    if (fd < 0) throw std::runtime_error("Cannot create file beside " + output.string());
    FILE *stream = fdopen(fd, "wb");
    size_t size = printer.CStrSize() - 1;
    bool ok = stream && fwrite(printer.CStr(), 1, size, stream) == size;
    if (stream) ok = fclose(stream) == 0 && ok;
    else close(fd);
    if (!ok || rename(tmp.c_str(), output.c_str()) != 0) {
        unlink(tmp.c_str());
        throw std::runtime_error("Cannot save " + output.string());
    }
    source = printer.CStr();
    original = s;
    file = output;
}
} // namespace xovium
