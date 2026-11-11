#pragma once
#include "project.hpp"
#include <tinyxml2.h>
#include <vector>

namespace xovium {
// Only editable fields are exposed to the UI. Keep the original SDF tree, including
// plugin-specific elements and resources, for a lossless structural round trip.
class World {
    fs::path file;
    std::string source;
    tinyxml2::XMLDocument xml;
    tinyxml2::XMLElement *world;
    Json original;
  public:
    struct Box {
        std::string model;
        float east, north, width, length;
    };
    std::vector<Box> footprints() const;
    explicit World(const fs::path &path);
    const Json &settings() const { return original; }
    void save(const Json &settings, const fs::path &output);
};
} // namespace xovium
