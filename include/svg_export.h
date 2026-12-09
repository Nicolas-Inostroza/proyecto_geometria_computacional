// Exporta el estado del navegador (manzanas, CDT, Voronoi, obstáculos, ruta) a un archivo SVG.
#pragma once

#include <optional>
#include <string>

#include "navigator.h"

namespace nav {

struct SvgOptions {
    bool triangulation = true;
    bool voronoi = true;
    double pixels_per_unit = 2.0;
};

void exportSvg(const std::string& path, Navigator& navigator, const PathResult* path_result,
               std::optional<Point> start, std::optional<Point> goal, const SvgOptions& opt = {});

}  // namespace nav
