// Versión sin interfaz gráfica: carga un mapa/escenario, calcula la ruta e imprime estadísticas.
// Útil para pruebas, experimentos y para generar figuras (SVG) del informe.
#include <cstdlib>
#include <iostream>
#include <string>

#include "city_map.h"
#include "navigator.h"
#include "svg_export.h"

namespace {

void usage(const char* prog) {
    std::cerr << "Uso: " << prog << " MAPA.txt [opciones]\n"
              << "  --start X Y        posición inicial (sobrescribe START del archivo)\n"
              << "  --goal X Y         destino (sobrescribe GOAL del archivo)\n"
              << "  --obstacle X Y R   agrega un obstáculo (se puede repetir)\n"
              << "  --agent-radius R   radio del agente (por defecto 1)\n"
              << "  --lambda L         peso de la holgura en el costo (por defecto 3)\n"
              << "  --max-segment S    subdivisión de los bordes de manzana (por defecto 10)\n"
              << "  --smooth           suaviza la ruta final\n"
              << "  --svg ARCHIVO      exporta una imagen SVG del resultado\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage(argv[0]);
        return 2;
    }
    try {
        nav::CityMap city = nav::CityMap::load(argv[1]);
        nav::Params params;
        std::string svg;
        for (int i = 2; i < argc; ++i) {
            const std::string a = argv[i];
            auto need = [&](int n) {
                if (i + n >= argc) throw std::runtime_error("faltan valores para " + a);
            };
            auto num = [&]() { return std::stod(argv[++i]); };
            if (a == "--start") { need(2); double x = num(), y = num(); city.start = nav::Vec2{x, y}; }
            else if (a == "--goal") { need(2); double x = num(), y = num(); city.goal = nav::Vec2{x, y}; }
            else if (a == "--obstacle") { need(3); double x = num(), y = num(), r = num(); city.obstacles.push_back({{x, y}, r}); }
            else if (a == "--agent-radius") { need(1); params.agent_radius = num(); }
            else if (a == "--lambda") { need(1); params.lambda = num(); }
            else if (a == "--max-segment") { need(1); params.max_segment = num(); }
            else if (a == "--smooth") { params.smooth_path = true; }
            else if (a == "--svg") { need(1); svg = argv[++i]; }
            else if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
            else throw std::runtime_error("opción desconocida " + a);
        }

        nav::Navigator navigator(city, params);
        const nav::Stats st = navigator.stats();
        std::cout << "Triangulación: " << st.vertices << " vértices, " << st.faces << " caras (" << st.street_faces
                  << " en calles)\n"
                  << "Voronoi restringido: " << st.nodes << " nodos (" << st.blocked_nodes << " bloqueados), "
                  << st.edges << " aristas, " << st.blocked_portals << " pasos cerrados por obstáculos\n"
                  << "Obstáculos: " << st.obstacles << "\n";

        std::optional<nav::Point> start, goal;
        if (city.start) start = nav::Point(city.start->x, city.start->y);
        if (city.goal) goal = nav::Point(city.goal->x, city.goal->y);

        nav::PathResult pr;
        int code = 0;
        if (start && goal) {
            pr = navigator.findPath(*start, *goal);
            if (pr.found) {
                std::cout << "Ruta encontrada: longitud " << pr.length << ", costo " << pr.cost << ", holgura mínima "
                          << pr.min_clearance << ", " << pr.points.size() << " puntos, " << pr.expanded
                          << " nodos expandidos\n";
            } else {
                std::cout << "Sin ruta: " << pr.message << "\n";
                code = 1;
            }
        } else {
            std::cout << "(define START y GOAL para calcular una ruta)\n";
        }
        if (!svg.empty()) {
            nav::exportSvg(svg, navigator, &pr, start, goal);
            std::cout << "SVG escrito en " << svg << "\n";
        }
        return code;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }
}
