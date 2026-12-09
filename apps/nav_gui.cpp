// Interfaz interactiva (SFML 3).
//   Clic izquierdo         agregar obstáculo / quitar el obstáculo bajo el cursor
//   Clic derecho           fijar destino
//   Clic central o Ctrl+clic izquierdo   fijar posición del agente
//   Espacio                iniciar / pausar el movimiento del agente
//   + / -  (rueda)         radio de los nuevos obstáculos
//   { / }                  peso lambda de la holgura en el costo
//   T  V  S                mostrar triangulación / mostrar Voronoi / suavizar ruta
//   C  R  Esc              quitar obstáculos / recargar mapa / salir
#include <SFML/Graphics.hpp>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "city_map.h"
#include "navigator.h"
#include "svg_export.h"

namespace {

using nav::Point;

struct View {
    double minx = 0, miny = 0, maxx = 1, maxy = 1, scale = 1, ox = 0, oy = 0;
    void fit(const CGAL::Bbox_2& b, unsigned w, unsigned h, float margin = 30.f, float top = 70.f) {
        minx = b.xmin(); miny = b.ymin(); maxx = b.xmax(); maxy = b.ymax();
        scale = std::min((w - 2 * margin) / (maxx - minx), (h - margin - top) / (maxy - miny));
        ox = (w - (maxx - minx) * scale) / 2;
        oy = top + ((h - margin - top) - (maxy - miny) * scale) / 2;
    }
    sf::Vector2f toScreen(const Point& p) const {
        return {static_cast<float>(ox + (p.x() - minx) * scale), static_cast<float>(oy + (maxy - p.y()) * scale)};
    }
    Point toWorld(int x, int y) const { return Point(minx + (x - ox) / scale, maxy - (y - oy) / scale); }
};

void thickLine(sf::VertexArray& va, sf::Vector2f a, sf::Vector2f b, float w, sf::Color c) {
    sf::Vector2f d = b - a;
    const float len = std::sqrt(d.x * d.x + d.y * d.y);
    if (len <= 0) return;
    const sf::Vector2f n(-d.y / len * w / 2, d.x / len * w / 2);
    for (sf::Vector2f p : {a + n, b + n, b - n, a + n, b - n, a - n}) va.append(sf::Vertex{p, c});
}

bool loadFont(sf::Font& font) {
    const char* candidates[] = {
        "assets/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
        "/Library/Fonts/Arial.ttf",
        "C:/Windows/Fonts/arial.ttf",
    };
    for (const char* path : candidates)
        if (std::ifstream(path).good() && font.openFromFile(path)) return true;
    return false;
}

class App {
public:
    App(std::string mapPath, nav::Params params) : mapPath_(std::move(mapPath)), params_(params) { reload(); }

    void run() {
        sf::ContextSettings settings;
        settings.antiAliasingLevel = 4;
        const std::string title = "Navegación urbana - CDT + Voronoi restringido + A*";
        window_.create(sf::VideoMode({1280u, 860u}), sf::String::fromUtf8(title.begin(), title.end()),
                       sf::Style::Default, sf::State::Windowed, settings);
        window_.setFramerateLimit(60);
        hasFont_ = loadFont(font_);
        if (!hasFont_) std::cerr << "Aviso: no se encontró una fuente; la ayuda se muestra sólo en consola.\n";
        view_.fit(nav_->boundary().bbox(), window_.getSize().x, window_.getSize().y);

        sf::Clock clock;
        while (window_.isOpen()) {
            while (const std::optional<sf::Event> ev = window_.pollEvent()) handle(*ev);
            update(clock.restart().asSeconds());
            draw();
        }
    }

private:
    void reload() {
        nav::CityMap city = nav::CityMap::load(mapPath_);
        nav_ = std::make_unique<nav::Navigator>(city, params_);
        agent_.reset();
        goal_.reset();
        if (city.start) agent_ = Point(city.start->x, city.start->y);
        if (city.goal) goal_ = Point(city.goal->x, city.goal->y);
        moving_ = false;
        replan("mapa cargado: " + mapPath_);
        if (window_.isOpen()) view_.fit(nav_->boundary().bbox(), window_.getSize().x, window_.getSize().y);
    }

    void replan(const std::string& why) {
        path_ = nav::PathResult{};
        nextPoint_ = 1;
        if (agent_ && goal_) {
            path_ = nav_->findPath(*agent_, *goal_);
            std::ostringstream os;
            os << std::fixed << std::setprecision(1) << why << " | ";
            if (path_.found) os << "ruta: " << path_.length << " m, holgura mín. " << path_.min_clearance << " m";
            else os << "SIN RUTA (" << path_.message << ")";
            status_ = os.str();
            if (!path_.found) moving_ = false;
        } else {
            status_ = why + " | fija el agente (clic central / Ctrl+clic) y el destino (clic derecho)";
        }
        std::cout << status_ << "\n";
    }

    std::vector<Point> keepFree() const {
        std::vector<Point> v;
        if (agent_) v.push_back(*agent_);
        if (goal_) v.push_back(*goal_);
        return v;
    }

    void handle(const sf::Event& ev) {
        using Key = sf::Keyboard::Key;
        using Button = sf::Mouse::Button;
        if (ev.is<sf::Event::Closed>()) {
            window_.close();
        } else if (const auto* rs = ev.getIf<sf::Event::Resized>()) {
            const sf::Vector2f size(static_cast<float>(rs->size.x), static_cast<float>(rs->size.y));
            window_.setView(sf::View(sf::FloatRect({0.f, 0.f}, size)));
            view_.fit(nav_->boundary().bbox(), rs->size.x, rs->size.y);
        } else if (const auto* wh = ev.getIf<sf::Event::MouseWheelScrolled>()) {
            obstacleRadius_ = std::max(0.5, obstacleRadius_ + (wh->delta > 0 ? 1.0 : -1.0));
        } else if (const auto* mb = ev.getIf<sf::Event::MouseButtonPressed>()) {
            const Point p = view_.toWorld(mb->position.x, mb->position.y);
            const bool ctrl = sf::Keyboard::isKeyPressed(Key::LControl) ||
                              sf::Keyboard::isKeyPressed(Key::RControl);
            std::string why;
            if (mb->button == Button::Middle || (mb->button == Button::Left && ctrl)) {
                if (nav_->isFree(p, &why)) { agent_ = p; replan("agente movido"); }
                else status_ = "posición inválida: " + why;
            } else if (mb->button == Button::Right) {
                if (nav_->isFree(p, &why)) { goal_ = p; replan("nuevo destino"); }
                else status_ = "destino inválido: " + why;
            } else if (mb->button == Button::Left) {
                const double tol = 4.0 / view_.scale;  // unos píxeles de tolerancia
                if (auto id = nav_->obstacleAt(p, tol)) {
                    nav_->removeObstacle(*id);
                    replan("obstáculo eliminado");
                } else if (nav_->addObstacle(p, obstacleRadius_, &why, keepFree())) {
                    replan("obstáculo agregado");
                } else {
                    status_ = "no se agregó el obstáculo: " + why;
                }
            }
        } else if (const auto* te = ev.getIf<sf::Event::TextEntered>()) {
            // { y } se leen como texto para que funcionen con cualquier distribución de teclado.
            if (te->unicode == U'{' || te->unicode == U'}') {
                const double delta = te->unicode == U'{' ? -1.0 : 1.0;
                nav_->setLambda(nav_->params().lambda + delta);
                params_.lambda = nav_->params().lambda;
                replan("lambda = " + std::to_string(params_.lambda));
            }
        } else if (const auto* kp = ev.getIf<sf::Event::KeyPressed>()) {
            switch (kp->code) {
            case Key::Escape: window_.close(); break;
            case Key::Space:
                if (path_.found) moving_ = !moving_;
                break;
            case Key::Add: case Key::Equal: obstacleRadius_ += 1.0; break;
            case Key::Subtract: case Key::Hyphen:
                obstacleRadius_ = std::max(0.5, obstacleRadius_ - 1.0); break;
            case Key::T: showTri_ = !showTri_; break;
            case Key::V: showVoronoi_ = !showVoronoi_; break;
            case Key::S:
                params_.smooth_path = !params_.smooth_path; nav_->setSmoothPath(params_.smooth_path);
                replan(params_.smooth_path ? "suavizado activado" : "suavizado desactivado"); break;
            case Key::C: nav_->clearObstacles(); replan("obstáculos eliminados"); break;
            case Key::R:
                try { reload(); } catch (const std::exception& e) { status_ = std::string("error: ") + e.what(); }
                break;
            case Key::P:
                nav::exportSvg("captura.svg", *nav_, &path_, agent_, goal_);
                status_ = "estado exportado a captura.svg"; break;
            default: break;
            }
        }
    }

    void update(float dt) {
        if (!moving_ || !path_.found || !agent_) return;
        double remaining = speed_ * dt;
        while (remaining > 0 && nextPoint_ < path_.points.size()) {
            const Point target = path_.points[nextPoint_];
            const double dx = target.x() - agent_->x(), dy = target.y() - agent_->y();
            const double d = std::sqrt(dx * dx + dy * dy);
            if (d <= remaining) {
                agent_ = target;
                remaining -= d;
                ++nextPoint_;
            } else {
                agent_ = Point(agent_->x() + dx / d * remaining, agent_->y() + dy / d * remaining);
                remaining = 0;
            }
        }
        if (nextPoint_ >= path_.points.size()) {
            moving_ = false;
            status_ = "¡destino alcanzado!";
        } else {
            // La ruta visible empieza en la posición actual del agente.
            path_.points[nextPoint_ - 1] = *agent_;
        }
    }

    void draw() {
        window_.clear(sf::Color(250, 250, 248));
        const nav::CDT& cdt = nav_->cdt();

        sf::VertexArray tris(sf::PrimitiveType::Triangles);
        const sf::Color street(244, 241, 232), block(154, 163, 173);
        for (nav::Face_handle f : cdt.finite_face_handles()) {
            const Point c = CGAL::centroid(f->vertex(0)->point(), f->vertex(1)->point(), f->vertex(2)->point());
            sf::Color col;
            if (f->info().street) col = street;
            else if (nav_->boundary().bounded_side(c) == CGAL::ON_BOUNDED_SIDE) col = block;
            else continue;
            for (int i = 0; i < 3; ++i) tris.append(sf::Vertex{view_.toScreen(f->vertex(i)->point()), col});
        }
        window_.draw(tris);

        sf::VertexArray lines(sf::PrimitiveType::Lines), thick(sf::PrimitiveType::Triangles);
        for (const auto& e : cdt.finite_edges()) {
            const nav::Segment s = cdt.segment(e);
            if (cdt.is_constrained(e))
                thickLine(thick, view_.toScreen(s.source()), view_.toScreen(s.target()), 2.f, sf::Color(47, 54, 64));
            else if (showTri_) {
                lines.append(sf::Vertex{view_.toScreen(s.source()), sf::Color(200, 194, 180)});
                lines.append(sf::Vertex{view_.toScreen(s.target()), sf::Color(200, 194, 180)});
            }
        }
        if (showVoronoi_) {
            const auto& nodes = nav_->nodes();
            const auto& adj = nav_->adjacency();
            const sf::Color blue(59, 130, 246, 170);
            for (size_t u = 0; u < adj.size(); ++u)
                for (const auto& e : adj[u])
                    if (static_cast<int>(u) < e.to) {
                        for (const Point& p : {nodes[u].pos, e.portal, e.portal, nodes[e.to].pos})
                            lines.append(sf::Vertex{view_.toScreen(p), blue});
                    }
        }
        window_.draw(lines);
        for (const auto& s : nav_->blockedPortals())
            thickLine(thick, view_.toScreen(s.source()), view_.toScreen(s.target()), 3.f, sf::Color(239, 68, 68));
        window_.draw(thick);

        for (const auto& o : nav_->obstacles()) {
            const float r = static_cast<float>(o.radius * view_.scale);
            sf::CircleShape c(r);
            c.setOrigin({r, r});
            c.setPosition(view_.toScreen(o.center));
            c.setFillColor(sf::Color(239, 68, 68, 140));
            c.setOutlineColor(sf::Color(153, 27, 27));
            c.setOutlineThickness(1.5f);
            window_.draw(c);
        }

        if (path_.found) {
            sf::VertexArray pathVa(sf::PrimitiveType::Triangles);
            for (size_t i = nextPoint_ > 0 ? nextPoint_ - 1 : 0; i + 1 < path_.points.size(); ++i)
                thickLine(pathVa, view_.toScreen(path_.points[i]), view_.toScreen(path_.points[i + 1]), 4.f,
                          sf::Color(22, 163, 74));
            window_.draw(pathVa);
        }
        auto dot = [&](const Point& p, float r, sf::Color col) {
            sf::CircleShape c(r);
            c.setOrigin({r, r});
            c.setPosition(view_.toScreen(p));
            c.setFillColor(col);
            c.setOutlineColor(sf::Color::White);
            c.setOutlineThickness(2.f);
            window_.draw(c);
        };
        if (goal_) dot(*goal_, 7.f, sf::Color(124, 58, 237));
        if (agent_) dot(*agent_, std::max(6.f, static_cast<float>(params_.agent_radius * view_.scale)),
                        sf::Color(22, 163, 74));

        // Cursor: vista previa del obstáculo que se agregaría.
        const sf::Vector2i mp = sf::Mouse::getPosition(window_);
        const float pr = static_cast<float>(obstacleRadius_ * view_.scale);
        sf::CircleShape preview(pr);
        preview.setOrigin({pr, pr});
        preview.setPosition({static_cast<float>(mp.x), static_cast<float>(mp.y)});
        preview.setFillColor(sf::Color::Transparent);
        preview.setOutlineColor(sf::Color(239, 68, 68, 120));
        preview.setOutlineThickness(1.f);
        window_.draw(preview);

        if (hasFont_) {
            const nav::Stats st = nav_->stats();
            std::ostringstream os;
            os << std::fixed << std::setprecision(1) << "Obstáculo r=" << obstacleRadius_ << "  lambda="
               << params_.lambda << "  agente r=" << params_.agent_radius << "   |   CDT: " << st.vertices
               << " vért., " << st.street_faces << " triáng. de calle   Voronoi: " << st.nodes << " nodos, "
               << st.edges << " aristas, " << st.blocked_portals << " pasos cerrados\n"
               << "Izq: obstáculo +/-   Der: destino   Centro/Ctrl+Izq: agente   Espacio: mover   "
                  "+/- rueda: radio   { }: lambda   T/V/S: capas/suavizar   C: limpiar   R: recargar   P: SVG";
            const std::string hudText = os.str();
            sf::Text hud(font_, sf::String::fromUtf8(hudText.begin(), hudText.end()), 14);
            hud.setFillColor(sf::Color(30, 30, 30));
            hud.setPosition({12.f, 8.f});
            window_.draw(hud);
            const std::string s = status_;
            sf::Text st2(font_, sf::String::fromUtf8(s.begin(), s.end()), 15);
            st2.setFillColor(path_.found ? sf::Color(21, 128, 61) : sf::Color(185, 28, 28));
            st2.setPosition({12.f, 46.f});
            window_.draw(st2);
        }
        window_.display();
    }

    std::string mapPath_;
    nav::Params params_;
    std::unique_ptr<nav::Navigator> nav_;
    sf::RenderWindow window_;
    sf::Font font_;
    bool hasFont_ = false;
    View view_;

    std::optional<Point> agent_, goal_;
    nav::PathResult path_;
    size_t nextPoint_ = 1;
    bool moving_ = false;
    double speed_ = 40.0;  // m/s en coordenadas del mapa
    double obstacleRadius_ = 6.0;
    bool showTri_ = true, showVoronoi_ = true;
    std::string status_;
};

}  // namespace

int main(int argc, char** argv) {
    const std::string map = argc > 1 ? argv[1] : "data/ciudad_ejemplo.txt";
    nav::Params params;
    for (int i = 2; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        const double v = std::stod(argv[i + 1]);
        if (a == "--agent-radius") params.agent_radius = v;
        else if (a == "--lambda") params.lambda = v;
        else if (a == "--max-segment") params.max_segment = v;
        else { std::cerr << "opción desconocida " << a << "\n"; return 2; }
    }
    try {
        App app(map, params);
        app.run();
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
