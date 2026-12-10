#!/usr/bin/env python3
"""Genera data/ciudad_radial.txt: una ciudad cuyo centro sigue el boceto del proyecto.

Centro (de adentro hacia afuera):
  * isla circular de la rotonda, rotonda,
  * cuatro manzanas en forma de cuarto de anillo separadas por las avenidas principales,
  * anillo vial, cinturón de manzanas variadas cortado por calles radiales y un anillo interior,
  * anillo vial con forma de cuadrado redondeado (la línea discontinua del boceto).
Afuera: avenidas que continúan hacia el borde, cuadrícula, bulevares diagonales,
una calle curva al sur y una calle inclinada al norte.

Las calles se describen como ejes con un ancho. Las manzanas son lo que queda de la ciudad
al restarle las calles; luego a cada manzana se le aplica una variación de forma
(esquinas cortadas, forma de L, pasaje que la divide, edificio poligonal en plaza, etc.).

Uso:  python3 tools/generar_ciudad_radial.py [salida.txt] [--seed N]
Requiere: shapely >= 2.0  (pip install shapely)
"""
import argparse
import math
import random

from shapely import affinity
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.ops import unary_union

# ---------------------------------------------------------------- parámetros (metros)
ISLA_R = 25            # isla central de la rotonda
ROTONDA_W = 20         # ancho de la rotonda (r 25..45)
ANILLO1_R, ANILLO1_W = 120, 20     # anillo vial interior (r 110..130)
ANILLO2_R, ANILLO2_W = 200, 14     # anillo secundario dentro del cinturón
CUADRO_S, CUADRO_C, CUADRO_W = 290, 110, 22  # cuadrado redondeado: semilado, radio de esquina, ancho
AV_EO_W, AV_NS_W = 24, 20          # avenida este-oeste y norte-sur
CALLE_W = 16
BORDE_W = 18           # calle perimetral


def calle(puntos, ancho):
    return LineString(puntos).buffer(ancho / 2, cap_style="flat", join_style="mitre")


def anillo(r, ancho, centro=(0, 0)):
    c = Point(centro)
    return c.buffer(r + ancho / 2, quad_segs=32).difference(c.buffer(r - ancho / 2, quad_segs=32))


def cuadrado_redondeado(s, c):
    return box(-s + c, -s + c, s - c, s - c).buffer(c, quad_segs=16)


def construir_calles(limite):
    calles = []
    cuadro = cuadrado_redondeado(CUADRO_S, CUADRO_C)
    lejos = 2000

    # Centro
    calles.append(anillo(ISLA_R + ROTONDA_W / 2, ROTONDA_W))
    calles.append(anillo(ANILLO1_R, ANILLO1_W))
    calles.append(cuadro.exterior.buffer(CUADRO_W / 2, join_style="round"))
    calles.append(anillo(ANILLO2_R, ANILLO2_W).intersection(cuadro))
    for ang in range(30, 360, 30):
        if ang % 90 == 0:
            continue
        a = math.radians(ang)
        radial = calle([(ANILLO1_R * math.cos(a), ANILLO1_R * math.sin(a)),
                        (450 * math.cos(a), 450 * math.sin(a))], 14)
        calles.append(radial.intersection(cuadro))

    # Avenidas principales: nacen en la rotonda y cruzan toda la ciudad
    r0 = ISLA_R + ROTONDA_W / 2
    calles += [calle([(r0, 0), (lejos, 0)], AV_EO_W), calle([(-r0, 0), (-lejos, 0)], AV_EO_W),
               calle([(0, r0), (0, lejos)], AV_NS_W), calle([(0, -r0), (0, -lejos)], AV_NS_W)]

    # Ciudad exterior (todas las calles se cortan para no entrar al cuadrado central)
    exterior = []
    for x in (380, 480, 590, 700):
        exterior += [calle([(x, -lejos), (x, lejos)], CALLE_W), calle([(-x, -lejos), (-x, lejos)], CALLE_W)]
    for y in (70, 180, 300, 420):
        exterior += [calle([(-lejos, y), (lejos, y)], CALLE_W), calle([(-lejos, -y), (lejos, -y)], CALLE_W)]
    for x in (150, -150):  # calles norte-sur que sólo existen fuera del centro
        exterior.append(calle([(x, -lejos), (x, lejos)], CALLE_W))
    for sx in (1, -1):     # bulevares diagonales desde las esquinas del cuadrado
        for sy in (1, -1):
            exterior.append(calle([(sx * 230, sy * 230), (sx * 1200, sy * 1200)], 18))
    exterior.append(anillo(560, CALLE_W, centro=(0, -980)))                    # calle curva al sur
    exterior.append(calle([(-600, 340), (600, 520)], CALLE_W))                  # calle inclinada al norte
    calles.append(unary_union(exterior).difference(cuadro.buffer(-CUADRO_W / 2)))

    # Calle perimetral
    calles.append(limite.difference(limite.buffer(-BORDE_W, join_style="mitre")))
    return unary_union(calles)


# ---------------------------------------------------------------- variaciones de forma
def poligonos(g):
    if g.is_empty:
        return []
    if isinstance(g, Polygon):
        return [g]
    if isinstance(g, MultiPolygon):
        return list(g.geoms)
    return [p for p in getattr(g, "geoms", []) if isinstance(p, Polygon)]


def ejes(p):
    """Centro, eje largo (unitario), largo y ancho del rectángulo mínimo que contiene a p."""
    r = p.minimum_rotated_rectangle
    c = list(r.exterior.coords)[:4]
    e1 = (c[1][0] - c[0][0], c[1][1] - c[0][1])
    e2 = (c[2][0] - c[1][0], c[2][1] - c[1][1])
    l1, l2 = math.hypot(*e1), math.hypot(*e2)
    if l1 < l2:
        e1, l1, l2 = e2, l2, l1
    return r.centroid, (e1[0] / l1, e1[1] / l1), l1, l2


def esquinas_cortadas(p, rng):
    pts = list(p.exterior.coords)[:-1]
    for _ in range(rng.choice([1, 2, 2, 3])):
        i = rng.randrange(len(pts))
        v, a, b = pts[i], pts[i - 1], pts[(i + 1) % len(pts)]
        t = rng.uniform(0.2, 0.4)
        tri = Polygon([v, (v[0] + t * (a[0] - v[0]), v[1] + t * (a[1] - v[1])),
                       (v[0] + t * (b[0] - v[0]), v[1] + t * (b[1] - v[1]))])
        if tri.is_valid and tri.area > 1:
            p = p.difference(tri.buffer(0.01))
    return [p]


def forma_l(p, rng):
    c, d, largo, ancho = ejes(p)
    v = rng.choice(list(p.exterior.coords)[:-1])
    lado = min(largo, ancho) * rng.uniform(0.45, 0.6) * 2
    hueco = affinity.rotate(box(-lado / 2, -lado / 2, lado / 2, lado / 2),
                            math.degrees(math.atan2(d[1], d[0])), origin=(0, 0))
    return [p.difference(affinity.translate(hueco, v[0], v[1]))]


def pasaje(p, rng, ancho_pasaje=6.0):
    c, d, largo, _ = ejes(p)
    n = (-d[1], d[0])
    off = rng.uniform(-0.15, 0.15) * largo
    cx, cy = c.x + d[0] * off, c.y + d[1] * off
    corte = calle([(cx - n[0] * 1000, cy - n[1] * 1000), (cx + n[0] * 1000, cy + n[1] * 1000)], ancho_pasaje)
    return poligonos(p.difference(corte))


def diagonal(p, rng):
    """Divide por la diagonal con un pasaje: dos manzanas triangulares/trapezoidales."""
    pts = list(p.simplify(1.0).exterior.coords)[:-1]
    if len(pts) != 4:
        return pasaje(p, rng)
    i = rng.randrange(2)
    return poligonos(p.difference(calle([pts[i], pts[i + 2]], 6).buffer(0)))


def edificio_en_plaza(p, rng):
    c, d, largo, ancho = ejes(p)
    lados = rng.choice([5, 6, 8, 12])
    for escala in (0.42, 0.35, 0.28):
        r = ancho * escala
        ang0 = rng.uniform(0, math.pi)
        poly = Polygon([(c.x + r * math.cos(ang0 + 2 * math.pi * k / lados),
                         c.y + r * math.sin(ang0 + 2 * math.pi * k / lados)) for k in range(lados)])
        if p.buffer(-4).contains(poly):
            return [poly]
    return [p]


def retranqueo(p, rng):
    return poligonos(p.buffer(-rng.uniform(4, 8), join_style="mitre"))


def variar(p, rng):
    _, _, largo, ancho = ejes(p)
    simple = len(p.simplify(0.5).exterior.coords) <= 9   # sin bordes curvos
    opciones = [("igual", 3)]
    if simple:
        opciones += [("esquinas", 3), ("l", 2 if ancho > 35 else 0), ("diagonal", 1 if ancho > 30 else 0)]
    else:
        opciones += [("esquinas", 1)]
    opciones += [("pasaje", 2 if largo > 70 else 0), ("plaza", 1 if ancho > 50 else 0),
                 ("retranqueo", 1 if ancho > 30 else 0)]
    nombres = [o for o, w in opciones for _ in range(w)]
    op = rng.choice(nombres)
    f = {"igual": lambda q, r: [q], "esquinas": esquinas_cortadas, "l": forma_l, "pasaje": pasaje,
         "diagonal": diagonal, "plaza": edificio_en_plaza, "retranqueo": retranqueo}[op]
    out = []
    for q in f(p, rng):
        out += poligonos(q)
    return out


# ---------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("salida", nargs="?", default="data/ciudad_radial.txt")
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()
    rng = random.Random(args.seed)

    limite = Polygon([(-760, -480), (-300, -560), (300, -560), (760, -480), (820, 0),
                      (760, 480), (300, 560), (-300, 560), (-760, 480), (-820, 0)])
    calles = construir_calles(limite)
    piezas = poligonos(limite.difference(calles))

    manzanas = []
    for p in piezas:
        p = Polygon(p.exterior)          # sin agujeros (el formato no los admite)
        if p.area < 150:
            continue                      # astillas entre calles
        centro = p.representative_point()
        es_centro = centro.distance(Point(0, 0)) < ISLA_R or (
            ISLA_R + ROTONDA_W < centro.distance(Point(0, 0)) < ANILLO1_R - ANILLO1_W / 2)
        variantes = [p] if es_centro else variar(p, rng)   # el centro se respeta tal cual el boceto
        for q in variantes:
            q = q.simplify(0.25, preserve_topology=True)
            if isinstance(q, Polygon) and q.is_valid and q.area >= 120 and not q.interiors:
                manzanas.append(Polygon([(round(x, 2), round(y, 2)) for x, y in q.exterior.coords]))

    # Comprobaciones: polígonos simples, sin solaparse y dentro del límite.
    for i, m in enumerate(manzanas):
        assert m.is_valid and m.exterior.is_simple, f"manzana {i} inválida"
        assert limite.contains(m), f"manzana {i} fuera del límite"
    union = unary_union(manzanas)
    assert abs(union.area - sum(m.area for m in manzanas)) < 1.0, "hay manzanas solapadas"

    calles_libres = limite.difference(union)
    inicio, meta = Point(-790, 0), Point(560, 505)
    for nombre, p in (("inicio", inicio), ("meta", meta)):
        assert calles_libres.contains(p) and union.distance(p) > 3, f"{nombre} no está en una calle"

    tipos = {}
    for m in manzanas:
        n = len(m.exterior.coords) - 1
        k = "triángulo" if n == 3 else "cuadrilátero" if n == 4 else "pentágono/hexágono" if n <= 6 \
            else "polígono 7-12 lados" if n <= 12 else "con bordes curvos"
        tipos[k] = tipos.get(k, 0) + 1

    with open(args.salida, "w", encoding="utf-8") as f:
        f.write("# Ciudad radial generada por tools/generar_ciudad_radial.py "
                f"(semilla {args.seed}). No editar a mano: volver a generar.\n")
        f.write("# Centro: rotonda, cuatro manzanas en cuarto de anillo, anillo vial, cinturón de manzanas\n"
                "# variadas y anillo vial en cuadrado redondeado. Afuera: avenidas, cuadrícula, diagonales,\n"
                "# una calle curva (sur) y una inclinada (norte).\n")
        f.write("# Manzanas: " + ", ".join(f"{v} {k}" for k, v in sorted(tipos.items())) + "\n\n")
        f.write("BOUNDARY " + "  ".join(f"{x:g} {y:g}" for x, y in list(limite.exterior.coords)[:-1]) + "\n\n")
        for m in manzanas:
            f.write("BLOCK " + "  ".join(f"{x:g} {y:g}" for x, y in list(m.exterior.coords)[:-1]) + "\n")
        f.write(f"\nSTART {inicio.x:g} {inicio.y:g}\nGOAL {meta.x:g} {meta.y:g}\n")
    print(f"{len(manzanas)} manzanas escritas en {args.salida}: {tipos}")


if __name__ == "__main__":
    main()
