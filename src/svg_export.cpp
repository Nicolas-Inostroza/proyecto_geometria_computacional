#include "svg_export.h"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace nav {

void exportSvg(const std::string& path, Navigator& navigator, const PathResult* pr, std::optional<Point> start,
               std::optional<Point> goal, const SvgOptions& opt) {
    const CGAL::Bbox_2 box = navigator.boundary().bbox();
    const double s = opt.pixels_per_unit;
    const double W = (box.xmax() - box.xmin()) * s, H = (box.ymax() - box.ymin()) * s;
    auto X = [&](const Point& p) { return (p.x() - box.xmin()) * s; };
    auto Y = [&](const Point& p) { return (box.ymax() - p.y()) * s; };  // el eje y del SVG apunta hacia abajo

    std::ostringstream o;
    o << "<svg xmlns='http://www.w3.org/2000/svg' width='" << W << "' height='" << H << "' viewBox='0 0 " << W
      << " " << H << "'>\n<rect width='100%' height='100%' fill='#ffffff'/>\n";

    const CDT& cdt = navigator.cdt();
    auto triangle = [&](Face_handle f, const char* fill) {
        o << "<polygon fill='" << fill << "' points='";
        for (int i = 0; i < 3; ++i) o << X(f->vertex(i)->point()) << "," << Y(f->vertex(i)->point()) << " ";
        o << "'/>\n";
    };
    for (Face_handle f : cdt.finite_face_handles()) {
        const Point c = CGAL::centroid(f->vertex(0)->point(), f->vertex(1)->point(), f->vertex(2)->point());
        if (f->info().street) triangle(f, "#f4f1e8");
        else if (navigator.boundary().bounded_side(c) == CGAL::ON_BOUNDED_SIDE) triangle(f, "#9aa3ad");
    }
    auto line = [&](const Point& a, const Point& b, const char* color, double w, const char* extra = "") {
        o << "<line x1='" << X(a) << "' y1='" << Y(a) << "' x2='" << X(b) << "' y2='" << Y(b) << "' stroke='" << color
          << "' stroke-width='" << w << "' " << extra << "/>\n";
    };
    for (const auto& e : cdt.finite_edges()) {
        const Segment seg = cdt.segment(e);
        if (cdt.is_constrained(e)) line(seg.source(), seg.target(), "#2f3640", 1.5);
        else if (opt.triangulation) line(seg.source(), seg.target(), "#c9c3b4", 0.5);
    }
    if (opt.voronoi) {
        const auto& nodes = navigator.nodes();
        const auto& adj = navigator.adjacency();
        for (size_t u = 0; u < adj.size(); ++u)
            for (const auto& e : adj[u])
                if (static_cast<int>(u) < e.to) {
                    line(nodes[u].pos, e.portal, "#3b82f6", 0.8);
                    line(e.portal, nodes[e.to].pos, "#3b82f6", 0.8);
                }
    }
    for (const auto& seg : navigator.blockedPortals()) line(seg.source(), seg.target(), "#ef4444", 2.0);
    for (const auto& ob : navigator.obstacles())
        o << "<circle cx='" << X(ob.center) << "' cy='" << Y(ob.center) << "' r='" << ob.radius * s
          << "' fill='#ef4444' fill-opacity='0.55' stroke='#991b1b'/>\n";
    if (pr && pr->found) {
        o << "<polyline fill='none' stroke='#16a34a' stroke-width='3' stroke-linejoin='round' points='";
        for (const auto& p : pr->points) o << X(p) << "," << Y(p) << " ";
        o << "'/>\n";
    }
    if (start) o << "<circle cx='" << X(*start) << "' cy='" << Y(*start) << "' r='6' fill='#16a34a'/>\n";
    if (goal) o << "<circle cx='" << X(*goal) << "' cy='" << Y(*goal) << "' r='6' fill='#7c3aed'/>\n";
    o << "</svg>\n";

    std::ofstream out(path);
    if (!out) throw std::runtime_error("no se pudo escribir '" + path + "'");
    out << o.str();
}

}  // namespace nav
