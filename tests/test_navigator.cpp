// Pruebas sin dependencias externas: ejecutar con `ctest` o `./nav_tests`.
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include "city_map.h"
#include "navigator.h"

using nav::Point;

namespace {

int failures = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            ++failures;                                                                \
            std::cerr << "  FALLO " << __FILE__ << ":" << __LINE__ << ": " #cond "\n"; \
        }                                                                              \
    } while (0)

nav::CityMap sampleCity() { return nav::CityMap::load(std::string(DATA_DIR) + "/ciudad_ejemplo.txt"); }

// Recorre la ruta en pasos cortos y verifica que nunca entre a una manzana ni a un obstáculo.
void checkPathValid(nav::Navigator& n, const nav::PathResult& pr) {
    CHECK(pr.found);
    if (!pr.found) return;
    bool ok = true;
    for (size_t i = 0; i + 1 < pr.points.size() && ok; ++i) {
        const Point a = pr.points[i], b = pr.points[i + 1];
        const double len = std::sqrt(CGAL::squared_distance(a, b));
        const int steps = std::max(1, static_cast<int>(len / 0.25));
        for (int k = 0; k <= steps && ok; ++k) {
            const double t = static_cast<double>(k) / steps;
            const Point p(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()));
            if (!n.inStreets(p)) {
                std::cerr << "  punto dentro de una manzana: " << p << "\n";
                ok = false;
            }
            for (const auto& o : n.obstacles())
                if (std::sqrt(CGAL::squared_distance(p, o.center)) < o.radius) {
                    std::cerr << "  punto dentro del obstáculo " << o.id << ": " << p << "\n";
                    ok = false;
                }
        }
    }
    CHECK(ok);
}

void run(const std::string& name, const std::function<void()>& fn) {
    const int before = failures;
    fn();
    std::cout << (failures == before ? "[ OK ] " : "[FAIL] ") << name << "\n";
}

}  // namespace

int main() {
    run("parseo del formato de archivo", [] {
        auto m = nav::CityMap::parse("# comentario\nBLOCK 0 0 10 0 10 10 0 10 0 0\nmanzana 20 0 30 0 25 8\n"
                                     "OBSTACULO 15 5 2\nSTART 1 -5\nGOAL 29 -5\n");
        CHECK(m.blocks.size() == 2);
        CHECK(m.blocks[0].size() == 4);  // el vértice de cierre repetido se elimina
        CHECK(m.obstacles.size() == 1);
        CHECK(m.start && m.goal);
        bool threw = false;
        try { nav::CityMap::parse("BLOCK 0 0 1 1\n"); } catch (const std::exception&) { threw = true; }
        CHECK(threw);
        m.ensureBoundary(5);
        CHECK(m.boundary.size() == 4);
    });

    run("clasificación de caras y consultas", [] {
        nav::Navigator n(sampleCity());
        const auto st = n.stats();
        CHECK(st.street_faces > 0 && st.street_faces < st.faces);
        CHECK(st.nodes == st.street_faces);
        CHECK(n.inStreets(Point(10, 10)));
        CHECK(!n.inStreets(Point(60, 50)));   // dentro de una manzana
        CHECK(!n.inStreets(Point(-5, 10)));   // fuera de la ciudad
        CHECK(n.inStreets(Point(260, 130)));  // plaza
    });

    run("ruta en la ciudad sin obstáculos", [] {
        nav::Navigator n(sampleCity());
        auto pr = n.findPath(Point(10, 10), Point(510, 330));
        checkPathValid(n, pr);
        const double straight = std::sqrt(500.0 * 500.0 + 320.0 * 320.0);
        CHECK(pr.length >= straight - 1e-6);
        CHECK(pr.length < 2.0 * straight);
    });

    run("inserción y eliminación incremental de obstáculos", [] {
        nav::Navigator n(sampleCity());
        const size_t v0 = n.cdt().number_of_vertices();
        std::string why;
        auto id = n.addObstacle(Point(110, 50), 3, &why);
        CHECK(id.has_value());
        CHECK(n.cdt().number_of_vertices() == v0 + 1);
        CHECK(n.cdt().is_valid());
        CHECK(n.obstacleAt(Point(111, 50)) == id);
        CHECK(n.removeObstacle(*id));
        CHECK(n.cdt().number_of_vertices() == v0);
        CHECK(n.cdt().is_valid());
        CHECK(!n.addObstacle(Point(60, 50), 3, &why));     // dentro de una manzana
        CHECK(!n.addObstacle(Point(100, 50), 3, &why));    // sobre un muro
        CHECK(!n.addObstacle(Point(12, 10), 3, &why, {Point(10, 10)}));  // taparía al agente
    });

    run("calle bloqueada: el tramo desaparece y se recalcula por otra calle", [] {
        nav::Navigator n(sampleCity());
        // Calle vertical x = 100..120 a la altura de la fila 0 (y 20..80): ruta de punta a punta.
        const Point s(110, 10), g(110, 90);
        auto before = n.findPath(s, g);
        checkPathValid(n, before);
        const auto st0 = n.stats();

        // Un obstáculo de radio 10.5 en el centro de una calle de 20 m la cierra (agente r = 1).
        auto id = n.addObstacle(Point(110, 50), 10.5);
        CHECK(id.has_value());
        const auto st1 = n.stats();
        CHECK(st1.blocked_portals > st0.blocked_portals);
        auto blocked = n.findPath(s, g);
        // La calle está cerrada: hay que rodear una manzana.
        checkPathValid(n, blocked);
        CHECK(blocked.length > before.length + 50);

        // Un obstáculo pequeño sólo angosta la calle: la ruta sigue pasando cerca.
        n.removeObstacle(*id);
        n.addObstacle(Point(110, 50), 3);
        auto narrowed = n.findPath(s, g);
        checkPathValid(n, narrowed);
        CHECK(narrowed.length < before.length + 20);
    });

    run("obstáculo grande en un cruce: pasa por el costado si cabe", [] {
        // Cruce x = 400..420, y = 80..100: las esquinas están a 14.14 m del centro (410, 90).
        const Point s(410, 50), g(410, 130);
        nav::Navigator n(sampleCity());
        auto open = n.findPath(s, g);
        checkPathValid(n, open);

        // r = 8 deja 6.1 m junto a cada esquina: el agente (2 m de ancho) cruza.
        auto id = n.addObstacle(Point(410, 90), 8);
        CHECK(id.has_value());
        auto side = n.findPath(s, g);
        checkPathValid(n, side);
        CHECK(side.length < open.length + 40);

        // r = 13.5 cierra el cruce: hay que rodear manzanas.
        n.removeObstacle(*id);
        CHECK(n.addObstacle(Point(410, 90), 13.5).has_value());
        auto closed = n.findPath(s, g);
        checkPathValid(n, closed);
        CHECK(closed.length > open.length + 100);
    });

    run("sin ruta cuando el destino queda encerrado", [] {
        nav::Navigator n(sampleCity());
        // Encierra la esquina inferior izquierda (0..20 x 0..20) con dos obstáculos.
        CHECK(n.addObstacle(Point(10, 30), 11).has_value());
        CHECK(n.addObstacle(Point(30, 10), 11).has_value());
        auto pr = n.findPath(Point(5, 5), Point(510, 330));
        CHECK(!pr.found);
        CHECK(!pr.message.empty());
    });

    run("callejón angosto y radio del agente", [] {
        nav::Navigator n(sampleCity());
        // El callejón (y 240..246, x 20..100) tiene 6 m: pasa un agente de radio 1 pero no uno de radio 4.
        const Point s(10, 243), g(110, 243);
        auto pr = n.findPath(s, g);
        checkPathValid(n, pr);
        CHECK(pr.length < 130);
        n.setAgentRadius(3.5);
        auto wide = n.findPath(s, g);
        checkPathValid(n, wide);
        CHECK(wide.length > 130);  // tiene que rodear
    });

    run("lambda aumenta la holgura de la ruta", [] {
        nav::Params p0;
        p0.lambda = 0;
        nav::Navigator n0(sampleCity(), p0);
        nav::Params p1;
        p1.lambda = 20;
        nav::Navigator n1(sampleCity(), p1);
        for (auto* n : {&n0, &n1}) n->addObstacle(Point(210, 170), 4);
        auto a = n0.findPath(Point(10, 10), Point(510, 330));
        auto b = n1.findPath(Point(10, 10), Point(510, 330));
        checkPathValid(n0, a);
        checkPathValid(n1, b);
        CHECK(b.min_clearance >= a.min_clearance);
    });

    run("suavizado conserva la validez y acorta la ruta", [] {
        nav::Params p;
        p.smooth_path = true;
        nav::Navigator n(sampleCity(), p);
        n.addObstacle(Point(210, 170), 4);
        auto pr = n.findPath(Point(10, 10), Point(510, 330));
        checkPathValid(n, pr);
        nav::Navigator raw(sampleCity());
        raw.addObstacle(Point(210, 170), 4);
        auto pr2 = raw.findPath(Point(10, 10), Point(510, 330));
        CHECK(pr.length <= pr2.length + 1e-9);
    });

    std::cout << (failures == 0 ? "Todas las pruebas pasaron\n" : "Hubo fallos\n");
    return failures == 0 ? 0 : 1;
}
