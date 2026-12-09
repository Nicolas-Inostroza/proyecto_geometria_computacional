#include "city_map.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace nav {

namespace {

std::string upper(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

[[noreturn]] void fail(const std::string& source, int line, const std::string& msg) {
    std::ostringstream os;
    os << source << ":" << line << ": " << msg;
    throw std::runtime_error(os.str());
}

std::vector<double> readNumbers(std::istringstream& in, const std::string& source, int line) {
    std::vector<double> v;
    std::string tok;
    while (in >> tok) {
        try {
            size_t used = 0;
            double d = std::stod(tok, &used);
            if (used != tok.size()) throw std::invalid_argument(tok);
            v.push_back(d);
        } catch (const std::exception&) {
            fail(source, line, "número inválido '" + tok + "'");
        }
    }
    return v;
}

std::vector<Vec2> toPolygon(const std::vector<double>& nums, const std::string& source, int line) {
    if (nums.size() % 2 != 0) fail(source, line, "las coordenadas deben venir en pares x y");
    std::vector<Vec2> poly;
    for (size_t i = 0; i < nums.size(); i += 2) poly.push_back({nums[i], nums[i + 1]});
    // Quita el último vértice si repite el primero (polígono "cerrado" explícitamente).
    if (poly.size() > 1 && poly.front().x == poly.back().x && poly.front().y == poly.back().y)
        poly.pop_back();
    if (poly.size() < 3) fail(source, line, "un polígono necesita al menos 3 vértices");
    return poly;
}

}  // namespace

CityMap CityMap::load(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("no se pudo abrir '" + path + "'");
    std::stringstream ss;
    ss << in.rdbuf();
    return parse(ss.str(), path);
}

CityMap CityMap::parse(const std::string& text, const std::string& source) {
    CityMap map;
    std::istringstream all(text);
    std::string raw;
    int lineNo = 0;
    while (std::getline(all, raw)) {
        ++lineNo;
        if (auto hash = raw.find('#'); hash != std::string::npos) raw.erase(hash);
        std::istringstream in(raw);
        std::string kw;
        if (!(in >> kw)) continue;  // línea vacía
        kw = upper(kw);
        std::vector<double> nums = readNumbers(in, source, lineNo);

        if (kw == "BOUNDARY" || kw == "LIMITE") {
            if (!map.boundary.empty()) fail(source, lineNo, "BOUNDARY definido dos veces");
            map.boundary = toPolygon(nums, source, lineNo);
        } else if (kw == "BLOCK" || kw == "MANZANA") {
            map.blocks.push_back(toPolygon(nums, source, lineNo));
        } else if (kw == "OBSTACLE" || kw == "OBSTACULO") {
            if (nums.size() != 3 || nums[2] <= 0) fail(source, lineNo, "OBSTACLE espera: x y radio (radio > 0)");
            map.obstacles.push_back({{nums[0], nums[1]}, nums[2]});
        } else if (kw == "START" || kw == "INICIO") {
            if (nums.size() != 2) fail(source, lineNo, "START espera: x y");
            map.start = Vec2{nums[0], nums[1]};
        } else if (kw == "GOAL" || kw == "META") {
            if (nums.size() != 2) fail(source, lineNo, "GOAL espera: x y");
            map.goal = Vec2{nums[0], nums[1]};
        } else {
            fail(source, lineNo, "palabra clave desconocida '" + kw + "'");
        }
    }
    if (map.blocks.empty() && map.boundary.empty())
        throw std::runtime_error(source + ": el mapa no tiene manzanas ni límite");
    return map;
}

void CityMap::ensureBoundary(double margin) {
    if (!boundary.empty()) return;
    double minx = std::numeric_limits<double>::max(), miny = minx;
    double maxx = std::numeric_limits<double>::lowest(), maxy = maxx;
    for (const auto& b : blocks)
        for (const auto& p : b) {
            minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
            miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
        }
    boundary = {{minx - margin, miny - margin}, {maxx + margin, miny - margin},
                {maxx + margin, maxy + margin}, {minx - margin, maxy + margin}};
}

}  // namespace nav
