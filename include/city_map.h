// Mapa de la ciudad: límite, manzanas (polígonos) y un escenario opcional.
// No depende de CGAL para que el formato de archivo sea fácil de reutilizar.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace nav {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

struct ObstacleSpec {
    Vec2 center;
    double radius = 0.0;
};

struct CityMap {
    std::vector<Vec2> boundary;                // límite de la ciudad (opcional en el archivo)
    std::vector<std::vector<Vec2>> blocks;     // manzanas
    std::vector<ObstacleSpec> obstacles;       // obstáculos iniciales (opcional)
    std::optional<Vec2> start;                 // posición inicial del agente (opcional)
    std::optional<Vec2> goal;                  // destino (opcional)

    // Lee el formato de texto descrito en README.md. Lanza std::runtime_error
    // con el número de línea si el archivo es inválido.
    static CityMap load(const std::string& path);
    static CityMap parse(const std::string& text, const std::string& source = "<texto>");

    // Si no se definió BOUNDARY, usa la caja envolvente de las manzanas + margen.
    void ensureBoundary(double margin = 20.0);
};

}  // namespace nav
