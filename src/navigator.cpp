#include "navigator.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace nav {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

double dist(const Point& a, const Point& b) { return std::sqrt(CGAL::squared_distance(a, b)); }

Polygon toPolygon(const std::vector<Vec2>& pts) {
    Polygon poly;
    for (const auto& p : pts) poly.push_back(Point(p.x, p.y));
    return poly;
}

bool insideOrOn(const Polygon& poly, const CGAL::Bbox_2& box, const Point& p) {
    if (p.x() < box.xmin() || p.x() > box.xmax() || p.y() < box.ymin() || p.y() > box.ymax()) return false;
    return poly.bounded_side(p) != CGAL::ON_UNBOUNDED_SIDE;
}

}  // namespace

// --------------------------------------------------------------------------------------------
// Construcción
// --------------------------------------------------------------------------------------------

Navigator::Navigator(const CityMap& cityIn, Params params) : params_(params) {
    if (params_.max_segment <= 0) throw std::invalid_argument("max_segment debe ser > 0");
    CityMap city = cityIn;
    city.ensureBoundary();

    boundary_ = toPolygon(city.boundary);
    if (!boundary_.is_simple()) throw std::runtime_error("el límite de la ciudad no es un polígono simple");
    for (size_t i = 0; i < city.blocks.size(); ++i) {
        Polygon b = toPolygon(city.blocks[i]);
        if (!b.is_simple())
            throw std::runtime_error("la manzana #" + std::to_string(i + 1) + " no es un polígono simple");
        for (const auto& p : b.vertices())
            if (boundary_.bounded_side(p) == CGAL::ON_UNBOUNDED_SIDE) {
                std::cerr << "Aviso: la manzana #" << i + 1 << " sale del límite de la ciudad\n";
                break;
            }
        blocks_.push_back(b);
    }

    // Paso 2 de la propuesta: los bordes de las manzanas (y el límite) son aristas fijas.
    insertPolygonConstraints(boundary_);
    for (const auto& b : blocks_) insertPolygonConstraints(b);
    classifyNewFaces();

    for (const auto& o : city.obstacles) {
        std::string why;
        if (!addObstacle(Point(o.center.x, o.center.y), o.radius, &why))
            std::cerr << "Aviso: obstáculo en (" << o.center.x << ", " << o.center.y << ") ignorado: " << why
                      << "\n";
    }
}

void Navigator::insertPolygonConstraints(const Polygon& poly) {
    // Las aristas largas se subdividen: así los triángulos de las calles son más regulares y el
    // grafo de Voronoi sigue mejor el eje de cada calle.
    const size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        const Point& a = poly.vertex(i);
        const Point& b = poly.vertex((i + 1) % n);
        const int pieces = std::max(1, static_cast<int>(std::ceil(dist(a, b) / params_.max_segment)));
        Vertex_handle prev = cdt_.insert(a);
        for (int k = 1; k <= pieces; ++k) {
            const double t = static_cast<double>(k) / pieces;
            Point p = (k == pieces) ? b : Point(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()));
            Vertex_handle cur = cdt_.insert(p, prev->face());
            if (cur != prev) cdt_.insert_constraint(prev, cur);
            prev = cur;
        }
    }
}

void Navigator::classifyNewFaces() {
    // Sólo se clasifican las caras creadas desde la última llamada (inserción incremental).
    // Una cara es "calle" si su centroide está dentro del límite y fuera de toda manzana; como
    // ninguna cara cruza una arista fija, el centroide representa a toda la cara.
    std::vector<CGAL::Bbox_2> boxes;
    boxes.reserve(blocks_.size());
    for (const auto& b : blocks_) boxes.push_back(b.bbox());
    const CGAL::Bbox_2 outer = boundary_.bbox();

    for (Face_handle f : cdt_.finite_face_handles()) {
        FaceInfo& info = f->info();
        if (info.classified) continue;
        info.classified = true;
        const Point c = CGAL::centroid(f->vertex(0)->point(), f->vertex(1)->point(), f->vertex(2)->point());
        bool street = insideOrOn(boundary_, outer, c);
        for (size_t i = 0; street && i < blocks_.size(); ++i)
            if (insideOrOn(blocks_[i], boxes[i], c)) street = false;
        info.street = street;
    }
    graph_dirty_ = true;
}

// --------------------------------------------------------------------------------------------
// Obstáculos
// --------------------------------------------------------------------------------------------

std::optional<int> Navigator::addObstacle(const Point& center, double radius, std::string* why,
                                          const std::vector<Point>& keep_free) {
    auto reject = [&](const std::string& msg) -> std::optional<int> {
        if (why) *why = msg;
        return std::nullopt;
    };
    if (!(radius > 0)) return reject("el radio debe ser positivo");
    if (!inStreets(center)) return reject("el centro está dentro de una manzana o fuera de la ciudad");

    CDT::Locate_type lt;
    int li = 0;
    Face_handle f = cdt_.locate(center, lt, li);
    if (lt == CDT::VERTEX) return reject("ya existe un vértice en ese punto");
    if (lt == CDT::EDGE && f->is_constrained(li)) return reject("el centro está sobre el borde de una manzana");
    for (const auto& [id, o] : obstacles_)
        if (dist(o.center, center) < 1e-6) return reject("ya hay un obstáculo en ese punto");
    for (const auto& p : keep_free)
        if (dist(p, center) < radius + params_.agent_radius) return reject("cubriría al agente o al destino");

    // Paso 3 de la propuesta: inserción incremental del obstáculo como sitio de la triangulación.
    Vertex_handle v = cdt_.insert(center, f);
    const int id = next_obstacle_id_++;
    v->info().obstacle_id = id;
    v->info().radius = radius;
    obstacles_[id] = Obstacle{id, center, radius, v};
    classifyNewFaces();
    return id;
}

bool Navigator::removeObstacle(int id) {
    auto it = obstacles_.find(id);
    if (it == obstacles_.end()) return false;
    // Eliminación incremental: CGAL re-triangula sólo el hueco que deja el vértice.
    cdt_.remove(it->second.vertex);
    obstacles_.erase(it);
    classifyNewFaces();
    return true;
}

std::optional<int> Navigator::obstacleAt(const Point& p, double tolerance) const {
    std::optional<int> best;
    double bestD = kInf;
    for (const auto& [id, o] : obstacles_) {
        const double d = dist(o.center, p);
        if (d <= o.radius + tolerance && d < bestD) {
            best = id;
            bestD = d;
        }
    }
    return best;
}

void Navigator::clearObstacles() {
    std::vector<int> ids;
    for (const auto& [id, o] : obstacles_) ids.push_back(id);
    for (int id : ids) removeObstacle(id);
}

std::vector<Obstacle> Navigator::obstacles() const {
    std::vector<Obstacle> v;
    for (const auto& [id, o] : obstacles_) v.push_back(o);
    return v;
}

// --------------------------------------------------------------------------------------------
// Consultas geométricas
// --------------------------------------------------------------------------------------------

bool Navigator::inStreets(const Point& p) const {
    if (boundary_.bounded_side(p) != CGAL::ON_BOUNDED_SIDE) return false;
    for (const auto& b : blocks_)
        if (insideOrOn(b, b.bbox(), p)) return false;
    return true;
}

double Navigator::radiusOf(Vertex_handle v) const { return v->info().obstacle_id >= 0 ? v->info().radius : 0.0; }

double Navigator::clearanceAt(const Point& p) const {
    double c = kInf;
    for (const auto& [id, o] : obstacles_) c = std::min(c, dist(p, o.center) - o.radius);

    Face_handle f = cdt_.locate(p);
    if (f == Face_handle() || cdt_.is_infinite(f)) return -kInf;
    // Muros cercanos: aristas fijas de la cara que contiene p y de dos anillos de vecinas.
    std::vector<Face_handle> ring{f};
    for (int round = 0; round < 2; ++round) {
        const size_t n = ring.size();
        for (size_t k = 0; k < n; ++k)
            for (int i = 0; i < 3; ++i) {
                Face_handle g = ring[k]->neighbor(i);
                if (std::find(ring.begin(), ring.end(), g) == ring.end()) ring.push_back(g);
            }
    }
    for (Face_handle g : ring) {
        if (cdt_.is_infinite(g)) continue;
        for (int i = 0; i < 3; ++i)
            if (g->is_constrained(i)) c = std::min(c, std::sqrt(CGAL::squared_distance(p, cdt_.segment(g, i))));
    }
    return c;
}

bool Navigator::isFree(const Point& p, std::string* why) const {
    if (!inStreets(p)) {
        if (why) *why = "el punto está dentro de una manzana o fuera de la ciudad";
        return false;
    }
    if (clearanceAt(p) < params_.agent_radius) {
        if (why) *why = "el punto está demasiado cerca de un obstáculo o muro";
        return false;
    }
    return true;
}

bool Navigator::segmentIsSafe(const Point& p, const Point& q) const {
    if (p == q) return true;
    const Segment pq(p, q);
    const double r = params_.agent_radius;
    for (const auto& [id, o] : obstacles_)
        if (CGAL::squared_distance(pq, o.center) < (o.radius + r) * (o.radius + r)) return false;

    // Recorre los triángulos que corta la recta pq, desde p hasta llegar a q.
    CDT::Line_face_circulator lfc = cdt_.line_walk(p, q), done = lfc;
    if (lfc == nullptr) return false;
    const size_t limit = cdt_.number_of_faces() + 8;
    size_t steps = 0;
    do {
        Face_handle f = lfc;
        if (cdt_.is_infinite(f) || !f->info().street) return false;
        // Muros de la cara y de sus vecinas: no cruzarlos ni acercarse a menos del radio del agente.
        for (int k = -1; k < 3; ++k) {
            Face_handle g = (k < 0) ? f : f->neighbor(k);
            if (cdt_.is_infinite(g)) continue;
            for (int i = 0; i < 3; ++i)
                if (g->is_constrained(i) && CGAL::squared_distance(pq, cdt_.segment(g, i)) < r * r) return false;
        }
        if (cdt_.triangle(f).bounded_side(q) != CGAL::ON_UNBOUNDED_SIDE) return true;
        ++lfc;
    } while (lfc != done && ++steps < limit);
    return false;
}

// --------------------------------------------------------------------------------------------
// Grafo de Voronoi restringido
// --------------------------------------------------------------------------------------------

double Navigator::wallDistanceAt(Vertex_handle w, const Point& from) const {
    double d = kInf;
    CDT::Edge_circulator ec = cdt_.incident_edges(w), done = ec;
    if (ec == nullptr) return d;
    do {
        if (!cdt_.is_infinite(*ec) && cdt_.is_constrained(*ec))
            d = std::min(d, std::sqrt(CGAL::squared_distance(from, cdt_.segment(*ec))));
    } while (++ec != done);
    return d;
}

Navigator::Portal Navigator::computePortal(Face_handle f, int i) const {
    // La arista de Voronoi dual a la arista de Delaunay (a, b) la cruza. El tramo libre de (a, b)
    // es lo que queda tras restar los discos de obstáculos y, si un extremo es una esquina de
    // manzana, la distancia real del obstáculo al muro.
    Portal P;
    Vertex_handle a = f->vertex(CDT::ccw(i));
    Vertex_handle b = f->vertex(CDT::cw(i));
    const Point& pa = a->point();
    const Point& pb = b->point();
    const double L = dist(pa, pb);
    if (L <= 0) return P;

    const bool aObs = a->info().obstacle_id >= 0, bObs = b->info().obstacle_id >= 0;
    double s = radiusOf(a);       // el tramo libre empieza a distancia s de a ...
    double e = L - radiusOf(b);   // ... y termina a distancia e de a
    if (aObs && !bObs && cdt_.are_there_incident_constraints(b)) e = std::min(e, wallDistanceAt(b, pa));
    if (bObs && !aObs && cdt_.are_there_incident_constraints(a)) s = std::max(s, L - wallDistanceAt(a, pb));

    const double width = e - s;
    P.clearance = width / 2.0;
    P.ok = width >= 2.0 * params_.agent_radius;
    const double t = std::clamp((s + e) / 2.0 / L, 0.0, 1.0);
    P.point = Point(pa.x() + t * (pb.x() - pa.x()), pa.y() + t * (pb.y() - pa.y()));
    return P;
}

double Navigator::clearanceInFace(const Point& p, Face_handle f) const {
    double c = kInf;
    for (int i = 0; i < 3; ++i) {
        c = std::min(c, dist(p, f->vertex(i)->point()) - radiusOf(f->vertex(i)));
        if (f->is_constrained(i)) c = std::min(c, std::sqrt(CGAL::squared_distance(p, cdt_.segment(f, i))));
    }
    for (const auto& [id, o] : obstacles_) c = std::min(c, dist(p, o.center) - o.radius);
    return c;
}

double Navigator::segmentClearanceInFace(const Point& p, const Point& q, Face_handle f) const {
    // Distancia mínima del tramo recto pq a los obstáculos ubicados en las esquinas de la cara.
    // Aunque ambos extremos tengan holgura, la recta entre ellos puede rozar un obstáculo grande.
    double c = kInf;
    const Segment pq(p, q);
    for (int i = 0; i < 3; ++i) {
        Vertex_handle v = f->vertex(i);
        if (v->info().obstacle_id < 0) continue;
        const double d = (p == q) ? dist(p, v->point()) : std::sqrt(CGAL::squared_distance(pq, v->point()));
        c = std::min(c, d - v->info().radius);
    }
    return c;
}

bool Navigator::isOpenPortal(Face_handle f, int i) const {
    if (f->is_constrained(i)) return false;
    Face_handle g = f->neighbor(i);
    if (cdt_.is_infinite(g) || !g->info().street) return false;
    return computePortal(f, i).ok;
}

std::pair<Point, double> Navigator::bestPointInFace(Face_handle f) const {
    // Vértice de Voronoi = circuncentro del triángulo. En triángulos obtusos cae fuera (y podría
    // estar al otro lado de un muro), así que se usa el candidato interior con mayor holgura.
    const Point& p0 = f->vertex(0)->point();
    const Point& p1 = f->vertex(1)->point();
    const Point& p2 = f->vertex(2)->point();
    std::vector<Point> candidates;
    const Point cc = CGAL::circumcenter(p0, p1, p2);
    if (K::Triangle_2(p0, p1, p2).bounded_side(cc) == CGAL::ON_BOUNDED_SIDE) candidates.push_back(cc);
    candidates.push_back(CGAL::centroid(p0, p1, p2));
    // Promedio de los portales (puntos medios de los tramos libres de las aristas no fijas): en una
    // calle cae sobre el eje central, que es lo que aproxima el Voronoi de los muros (eje medio).
    double sx = 0, sy = 0;
    int np = 0;
    for (int i = 0; i < 3; ++i) {
        if (f->is_constrained(i)) continue;
        const Point q = computePortal(f, i).point;
        sx += q.x();
        sy += q.y();
        ++np;
    }
    if (np >= 2) candidates.emplace_back(sx / np, sy / np);
    const double a = dist(p1, p2), b = dist(p0, p2), c = dist(p0, p1), sum = a + b + c;
    if (sum > 0)
        candidates.emplace_back((a * p0.x() + b * p1.x() + c * p2.x()) / sum,
                                (a * p0.y() + b * p1.y() + c * p2.y()) / sum);  // incentro

    // Cada portal abierto, desplazado un 2% hacia el interior: está en el centro de un hueco libre,
    // así que tiene holgura aunque un obstáculo grande en una esquina tape el centro del triángulo.
    const Point g = CGAL::centroid(p0, p1, p2);
    std::vector<Point> openPortals;
    for (int i = 0; i < 3; ++i) {
        if (!isOpenPortal(f, i)) continue;
        const Point q = computePortal(f, i).point;
        openPortals.push_back(q);
        candidates.emplace_back(q.x() + 0.02 * (g.x() - q.x()), q.y() + 0.02 * (g.y() - q.y()));
    }

    // Puntaje: la peor holgura entre el punto y sus rectas hacia cada portal abierto. Así el nodo
    // elegido puede llegar a todas las salidas de la cara sin cruzar un obstáculo.
    Point best = candidates.front();
    double bestC = -kInf;
    for (const auto& p : candidates) {
        double cl = clearanceInFace(p, f);
        for (const Point& q : openPortals) cl = std::min(cl, segmentClearanceInFace(p, q, f));
        if (cl > bestC) {
            bestC = cl;
            best = p;
        }
    }
    return {best, bestC};
}

double Navigator::edgeCost(double length, double clearance) const {
    // Costo del paso 5: longitud penalizada por la cercanía a obstáculos y muros.
    return length * (1.0 + params_.lambda / std::max(clearance, 0.05));
}

void Navigator::ensureGraph() {
    if (graph_dirty_) buildGraph();
}

void Navigator::buildGraph() {
    nodes_.clear();
    adj_.clear();
    blocked_portals_.clear();

    for (Face_handle f : cdt_.all_face_handles()) f->info().node = -1;
    for (Face_handle f : cdt_.finite_face_handles()) {
        if (!f->info().street) continue;
        auto [pos, clr] = bestPointInFace(f);
        f->info().node = static_cast<int>(nodes_.size());
        nodes_.push_back(GraphNode{pos, clr, clr < params_.agent_radius, f});
    }
    adj_.resize(nodes_.size());

    for (size_t u = 0; u < nodes_.size(); ++u) {
        Face_handle f = nodes_[u].face;
        for (int i = 0; i < 3; ++i) {
            if (f->is_constrained(i)) continue;  // muro: no hay arista de Voronoi que lo cruce
            Face_handle g = f->neighbor(i);
            if (cdt_.is_infinite(g) || !g->info().street) continue;
            const int v = g->info().node;
            if (v < static_cast<int>(u)) continue;  // cada par se procesa una vez
            const Portal P = computePortal(f, i);
            if (!P.ok) {
                // El obstáculo cierra este paso: el tramo desaparece del grafo.
                blocked_portals_.push_back(cdt_.segment(f, i));
                continue;
            }
            if (nodes_[u].blocked || nodes_[v].blocked) continue;
            // Los dos tramos rectos (nodo -> portal -> nodo) no deben acercarse a un obstáculo.
            const double segClr = std::min(segmentClearanceInFace(nodes_[u].pos, P.point, f),
                                           segmentClearanceInFace(P.point, nodes_[v].pos, g));
            if (segClr < params_.agent_radius) continue;
            const double len = dist(nodes_[u].pos, P.point) + dist(P.point, nodes_[v].pos);
            const double clr = std::min({P.clearance, nodes_[u].clearance, nodes_[v].clearance, segClr});
            const double cost = edgeCost(len, clr);
            adj_[u].push_back(GraphEdge{v, P.point, len, clr, cost});
            adj_[v].push_back(GraphEdge{static_cast<int>(u), P.point, len, clr, cost});
        }
    }
    graph_dirty_ = false;
}

const std::vector<GraphNode>& Navigator::nodes() {
    ensureGraph();
    return nodes_;
}

const std::vector<std::vector<GraphEdge>>& Navigator::adjacency() {
    ensureGraph();
    return adj_;
}

const std::vector<Segment>& Navigator::blockedPortals() {
    ensureGraph();
    return blocked_portals_;
}

void Navigator::setLambda(double lambda) {
    params_.lambda = std::max(0.0, lambda);
    graph_dirty_ = true;
}

void Navigator::setAgentRadius(double r) {
    params_.agent_radius = std::max(0.0, r);
    graph_dirty_ = true;
}

Stats Navigator::stats() {
    ensureGraph();
    Stats s;
    s.vertices = cdt_.number_of_vertices();
    s.faces = cdt_.number_of_faces();
    for (Face_handle f : cdt_.finite_face_handles()) s.street_faces += f->info().street ? 1 : 0;
    s.nodes = nodes_.size();
    for (const auto& n : nodes_) s.blocked_nodes += n.blocked ? 1 : 0;
    for (const auto& e : adj_) s.edges += e.size();
    s.edges /= 2;
    s.blocked_portals = blocked_portals_.size();
    s.obstacles = obstacles_.size();
    return s;
}

// --------------------------------------------------------------------------------------------
// A*
// --------------------------------------------------------------------------------------------

Face_handle Navigator::locateStreetFace(const Point& p) const {
    Face_handle f = cdt_.locate(p);
    if (f == Face_handle() || cdt_.is_infinite(f) || !f->info().street) return Face_handle();
    return f;
}

PathResult Navigator::findPath(const Point& start, const Point& goal) {
    ensureGraph();
    PathResult R;
    std::string why;
    if (!isFree(start, &why)) {
        R.message = "inicio inválido: " + why;
        return R;
    }
    if (!isFree(goal, &why)) {
        R.message = "destino inválido: " + why;
        return R;
    }
    Face_handle fs = locateStreetFace(start), fg = locateStreetFace(goal);
    if (fs == Face_handle() || fg == Face_handle()) {
        R.message = "no se pudo ubicar el inicio o el destino en una calle";
        return R;
    }

    const int N = static_cast<int>(nodes_.size());
    const int S = N, G = N + 1;
    const double cs = clearanceAt(start), cg = clearanceAt(goal);
    auto pos = [&](int v) -> const Point& { return v == S ? start : v == G ? goal : nodes_[v].pos; };

    struct Link {
        int to;
        bool has_via;
        Point via;
        double cost;
        double clearance;
    };
    // Conexiones del punto p (dentro de la cara f) con el grafo: el nodo de su propia cara y los
    // nodos de las caras vecinas a través de sus portales.
    auto connect = [&](const Point& p, double cp, Face_handle f) {
        std::vector<Link> links;
        const int own = f->info().node;
        if (own >= 0 && !nodes_[own].blocked) {
            const double segClr = segmentClearanceInFace(p, nodes_[own].pos, f);
            if (segClr >= params_.agent_radius) {
                const double clr = std::min({cp, nodes_[own].clearance, segClr});
                links.push_back({own, false, Point(), edgeCost(dist(p, nodes_[own].pos), clr), clr});
            }
        }
        for (int i = 0; i < 3; ++i) {
            if (f->is_constrained(i)) continue;
            Face_handle g = f->neighbor(i);
            if (cdt_.is_infinite(g) || !g->info().street) continue;
            const int v = g->info().node;
            if (v < 0 || nodes_[v].blocked) continue;
            const Portal P = computePortal(f, i);
            if (!P.ok) continue;
            const double segClr =
                std::min(segmentClearanceInFace(p, P.point, f), segmentClearanceInFace(P.point, nodes_[v].pos, g));
            if (segClr < params_.agent_radius) continue;
            const double clr = std::min({cp, P.clearance, nodes_[v].clearance, segClr});
            const double len = dist(p, P.point) + dist(P.point, nodes_[v].pos);
            links.push_back({v, true, P.point, edgeCost(len, clr), clr});
        }
        return links;
    };

    const std::vector<Link> startLinks = connect(start, cs, fs);
    std::unordered_map<int, Link> toGoal;  // nodo -> enlace hacia el destino
    for (const Link& l : connect(goal, cg, fg)) {
        Link rev{G, l.has_via, l.via, l.cost, l.clearance};
        auto it = toGoal.find(l.to);
        if (it == toGoal.end() || rev.cost < it->second.cost) toGoal[l.to] = rev;
    }
    std::vector<Link> directLinks;
    if (fs == fg && segmentIsSafe(start, goal)) {
        const double clr = std::min(cs, cg);
        directLinks.push_back({G, false, Point(), edgeCost(dist(start, goal), clr), clr});
    }

    struct Came {
        int from = -1;
        bool has_via = false;
        Point via;
        double clearance = kInf;
    };
    std::vector<double> gScore(N + 2, kInf);
    std::vector<Came> came(N + 2);
    std::vector<char> closed(N + 2, 0);
    using QItem = std::pair<double, int>;
    std::priority_queue<QItem, std::vector<QItem>, std::greater<>> open;
    auto h = [&](int v) { return dist(pos(v), goal); };  // admisible: costo >= longitud

    gScore[S] = 0;
    open.push({h(S), S});
    auto relax = [&](int u, const Link& l) {
        const double cand = gScore[u] + l.cost;
        if (cand < gScore[l.to]) {
            gScore[l.to] = cand;
            came[l.to] = Came{u, l.has_via, l.via, l.clearance};
            open.push({cand + h(l.to), l.to});
        }
    };

    while (!open.empty()) {
        const int u = open.top().second;
        open.pop();
        if (closed[u]) continue;
        closed[u] = 1;
        ++R.expanded;
        if (u == G) break;
        if (u == S) {
            for (const Link& l : startLinks) relax(u, l);
            for (const Link& l : directLinks) relax(u, l);
            continue;
        }
        for (const GraphEdge& e : adj_[u]) relax(u, Link{e.to, true, e.portal, e.cost, e.clearance});
        if (auto it = toGoal.find(u); it != toGoal.end()) relax(u, it->second);
    }

    if (gScore[G] == kInf) {
        R.message = "no existe ruta: los obstáculos bloquean todas las calles posibles";
        return R;
    }

    R.found = true;
    R.cost = gScore[G];
    R.min_clearance = kInf;
    std::vector<Point> rev{goal};
    for (int v = G; v != S; v = came[v].from) {
        R.min_clearance = std::min(R.min_clearance, came[v].clearance);
        if (came[v].has_via) rev.push_back(came[v].via);
        rev.push_back(pos(came[v].from));
    }
    R.raw.assign(rev.rbegin(), rev.rend());
    R.points = params_.smooth_path ? smooth(R.raw) : R.raw;
    for (size_t i = 1; i < R.points.size(); ++i) R.length += dist(R.points[i - 1], R.points[i]);
    return R;
}

std::vector<Point> Navigator::smooth(const std::vector<Point>& pts) const {
    // "Tirar del hilo": desde cada punto salta al más lejano visible en línea recta segura.
    if (pts.size() <= 2) return pts;
    std::vector<Point> out{pts.front()};
    size_t i = 0;
    while (i + 1 < pts.size()) {
        size_t j = pts.size() - 1;
        while (j > i + 1 && !segmentIsSafe(pts[i], pts[j])) --j;
        out.push_back(pts[j]);
        i = j;
    }
    return out;
}

}  // namespace nav
