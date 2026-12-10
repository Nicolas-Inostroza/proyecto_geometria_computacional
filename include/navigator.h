// Núcleo del proyecto: triangulación de Delaunay restringida (CDT) de la ciudad,
// obstáculos dinámicos, grafo de Voronoi restringido y búsqueda A*.
#pragma once

#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>
#include <CGAL/Triangulation_face_base_with_info_2.h>
#include <CGAL/Triangulation_vertex_base_with_info_2.h>

#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "city_map.h"

namespace nav {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point = K::Point_2;
using Segment = K::Segment_2;
using Polygon = CGAL::Polygon_2<K>;

struct VertexInfo {
    int obstacle_id = -1;   // >= 0 si el vértice es el centro de un obstáculo
    double radius = 0.0;    // radio del obstáculo (0 para esquinas de manzana)
};

struct FaceInfo {
    bool classified = false;  // caras nuevas (tras insertar/eliminar) llegan sin clasificar
    bool street = false;      // la cara está en una calle (dentro del límite y fuera de manzanas)
    int node = -1;            // índice del nodo de Voronoi asociado
};

using Vb = CGAL::Triangulation_vertex_base_with_info_2<VertexInfo, K>;
using Fbi = CGAL::Triangulation_face_base_with_info_2<FaceInfo, K>;
using Fb = CGAL::Constrained_triangulation_face_base_2<K, Fbi>;
using Tds = CGAL::Triangulation_data_structure_2<Vb, Fb>;
using CDT = CGAL::Constrained_Delaunay_triangulation_2<K, Tds, CGAL::Exact_predicates_tag>;
using Vertex_handle = CDT::Vertex_handle;
using Face_handle = CDT::Face_handle;

struct Params {
    double agent_radius = 1.0;   // radio del agente (un tramo con hueco < 2*radio se bloquea)
    double lambda = 3.0;         // peso de la cercanía a obstáculos en el costo
    double max_segment = 10.0;   // longitud máxima de las aristas fijas (se subdividen)
    bool smooth_path = false;    // acorta la ruta en línea recta (ignora la preferencia por holgura)
};

struct Obstacle {
    int id = -1;
    Point center;
    double radius = 0.0;
    Vertex_handle vertex;
};

// Vértice del diagrama de Voronoi restringido (uno por triángulo de calle).
struct GraphNode {
    Point pos;              // candidato con mayor holgura: circuncentro, centroide, incentro o centro de portales
    double clearance = 0;   // distancia libre a obstáculos/muros desde pos
    bool blocked = false;   // clearance < radio del agente
    Face_handle face;
};

// Arista de Voronoi: cruza la arista de Delaunay compartida por dos triángulos por un "portal".
struct GraphEdge {
    int to = -1;
    Point portal;           // punto medio del tramo libre de la arista de Delaunay cruzada
    double length = 0;      // |pos(u) - portal| + |portal - pos(v)|
    double clearance = 0;   // holgura mínima del tramo
    double cost = 0;        // length * (1 + lambda / clearance)
};

struct PathResult {
    bool found = false;
    std::string message;            // explicación si no hay ruta
    std::vector<Point> raw;         // ruta por el grafo de Voronoi
    std::vector<Point> points;      // ruta final (suavizada si smooth_path)
    double length = 0;              // longitud de 'points'
    double cost = 0;                // costo A* de 'raw'
    double min_clearance = 0;       // holgura mínima a lo largo de 'raw'
    size_t expanded = 0;            // nodos expandidos por A*
};

struct Stats {
    size_t vertices = 0, faces = 0, street_faces = 0;
    size_t nodes = 0, blocked_nodes = 0, edges = 0, blocked_portals = 0, obstacles = 0;
};

class Navigator {
public:
    explicit Navigator(const CityMap& city, Params params = {});

    // ---- Obstáculos (inserción/eliminación incremental en la CDT) ----
    // Devuelve el id del obstáculo o std::nullopt (con el motivo en 'why').
    std::optional<int> addObstacle(const Point& center, double radius, std::string* why = nullptr,
                                   const std::vector<Point>& keep_free = {});
    bool removeObstacle(int id);
    // Obstáculo cuyo disco (agrandado en "tolerance") contiene p.
    std::optional<int> obstacleAt(const Point& p, double tolerance = 0.0) const;
    void clearObstacles();
    std::vector<Obstacle> obstacles() const;

    // ---- Consultas ----
    bool inStreets(const Point& p) const;        // dentro del límite y fuera de toda manzana
    double clearanceAt(const Point& p) const;    // distancia libre aproximada a muros/obstáculos
    bool isFree(const Point& p, std::string* why = nullptr) const;  // el agente cabe en p
    bool segmentIsSafe(const Point& p, const Point& q) const;       // el agente puede ir en línea recta

    // ---- Ruta ----
    PathResult findPath(const Point& start, const Point& goal);

    // ---- Parámetros ----
    const Params& params() const { return params_; }
    void setLambda(double lambda);
    void setAgentRadius(double r);
    void setSmoothPath(bool smooth) { params_.smooth_path = smooth; }

    // ---- Acceso para dibujar / exportar ----
    const CDT& cdt() const { return cdt_; }
    const std::vector<GraphNode>& nodes();
    const std::vector<std::vector<GraphEdge>>& adjacency();
    const std::vector<Segment>& blockedPortals();   // aristas de Delaunay demasiado estrechas
    const std::vector<Polygon>& blocks() const { return blocks_; }
    const Polygon& boundary() const { return boundary_; }
    Stats stats();

private:
    struct Portal {
        bool ok = false;        // hay espacio suficiente para el agente
        Point point;
        double clearance = 0;   // mitad del ancho libre
    };

    void insertPolygonConstraints(const Polygon& poly);
    void classifyNewFaces();
    void ensureGraph();
    void buildGraph();
    double radiusOf(Vertex_handle v) const;
    double wallDistanceAt(Vertex_handle wall_vertex, const Point& from) const;
    Portal computePortal(Face_handle f, int i) const;
    std::pair<Point, double> bestPointInFace(Face_handle f) const;
    double clearanceInFace(const Point& p, Face_handle f) const;
    double segmentClearanceInFace(const Point& p, const Point& q, Face_handle f) const;
    bool isOpenPortal(Face_handle f, int i) const;
    Face_handle locateStreetFace(const Point& p) const;
    double edgeCost(double length, double clearance) const;
    std::vector<Point> smooth(const std::vector<Point>& pts) const;

    Params params_;
    CDT cdt_;
    Polygon boundary_;
    std::vector<Polygon> blocks_;
    std::map<int, Obstacle> obstacles_;
    int next_obstacle_id_ = 0;

    bool graph_dirty_ = true;
    std::vector<GraphNode> nodes_;
    std::vector<std::vector<GraphEdge>> adj_;
    std::vector<Segment> blocked_portals_;
};

}  // namespace nav
