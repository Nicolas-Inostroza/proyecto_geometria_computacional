# Navegación segura en una ciudad 2D: CDT + Voronoi restringido + A*

Proyecto de implementación (Luciano Calvo, Nicolás Inostroza). Un agente se desplaza por las calles de
una ciudad y reacciona a obstáculos que el usuario agrega o quita con el mouse. Cuando un obstáculo
cierra una calle por completo, ese tramo desaparece del grafo y la ruta se recalcula por otra calle.

![](docs/captura.png)

## Cómo se corresponde con la propuesta

| Paso de la propuesta | Implementación |
|---|---|
| 1. Mapa de calles desde un archivo simple | `CityMap::load` (`src/city_map.cpp`), formato descrito abajo |
| 2. Bordes de manzanas como aristas fijas | `Navigator::insertPolygonConstraints`: `CGAL::Constrained_Delaunay_triangulation_2` |
| 3. Obstáculos agregados/quitados incrementalmente | `Navigator::addObstacle` / `removeObstacle` (`cdt.insert` / `cdt.remove`) |
| 4. Voronoi restringido a partir de la triangulación | `Navigator::buildGraph`: dual de la CDT restringido a las calles |
| 5. A* con costo longitud + distancia a obstáculos | `Navigator::findPath`, costo `longitud · (1 + λ / holgura)` |

## Estructura

```
CMakeLists.txt
include/  city_map.h  navigator.h  svg_export.h
src/      city_map.cpp  navigator.cpp  svg_export.cpp   -> biblioteca navcore
apps/     nav_gui.cpp   (interfaz interactiva, SFML)
          nav_cli.cpp   (línea de comandos: estadísticas + exportación SVG)
tests/    test_navigator.cpp
data/     ciudad_ejemplo.txt  escenario_bloqueo.txt
```

## Dependencias y compilación

* Compilador C++17 y CMake ≥ 3.16
* CGAL ≥ 5.0 (sólo cabeceras; trae Boost, GMP y MPFR como dependencias)
* SFML 3 (opcional: sólo para `nav_gui`; SFML 2.x ya no está soportada)

```bash
# Ubuntu / Debian
sudo apt install build-essential cmake libcgal-dev libsfml-dev
# macOS (Homebrew)
brew install cmake cgal sfml
# Windows: vcpkg install cgal sfml  y pasar -DCMAKE_TOOLCHAIN_FILE=.../vcpkg.cmake

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Uso

### Interfaz interactiva

```bash
./build/nav_gui data/ciudad_ejemplo.txt [--agent-radius 1] [--lambda 3] [--max-segment 10]
```

| Acción | Control |
|---|---|
| Agregar obstáculo / quitar el que está bajo el cursor | clic izquierdo |
| Fijar destino | clic derecho |
| Mover el agente a un punto | clic central o Ctrl + clic izquierdo |
| Iniciar / pausar el movimiento del agente | Espacio |
| Radio de los nuevos obstáculos | `+` / `-` o rueda del mouse |
| Peso λ de la holgura en el costo | `{` / `}` |
| Mostrar triangulación / Voronoi, suavizar ruta | `T` / `V` / `S` |
| Quitar todos los obstáculos, recargar el mapa | `C` / `R` |
| Exportar la vista a `captura.svg` | `P` |

Si agregas un obstáculo mientras el agente se mueve, la ruta se recalcula desde su posición actual.

Colores: manzanas en gris, aristas fijas en negro, triangulación en beige, grafo de Voronoi en azul,
**pasos cerrados por obstáculos en rojo**, ruta en verde.

### Línea de comandos

```bash
./build/nav_cli data/escenario_bloqueo.txt --svg resultado.svg
./build/nav_cli data/ciudad_ejemplo.txt --obstacle 310 290 10.5 --lambda 0 --smooth --svg r.svg
```

Imprime el tamaño de la triangulación y del grafo, y la longitud, el costo y la holgura mínima de la ruta.
Devuelve 1 si no hay ruta.

## Formato del mapa

Una entidad por línea, coordenadas en metros; `#` inicia un comentario.

```
BOUNDARY x1 y1 x2 y2 ...   # límite de la ciudad (opcional: si falta, caja envolvente + 20 m)
BLOCK    x1 y1 x2 y2 ...   # manzana: polígono simple de >= 3 vértices (una línea por manzana)
OBSTACLE x y r             # obstáculo inicial (opcional)
START x y                  # posición inicial del agente (opcional)
GOAL  x y                  # destino (opcional)
```

También se aceptan `LIMITE`, `MANZANA`, `OBSTACULO`, `INICIO` y `META`. Las manzanas deben estar
dentro del límite y no solaparse entre sí.

## Decisiones de diseño

**Triangulación.** Se usa `Constrained_Delaunay_triangulation_2` con el núcleo
`Exact_predicates_inexact_constructions_kernel`. Los bordes de las manzanas y del límite se
subdividen en tramos de a lo más `max_segment` metros (10 por defecto) antes de insertarlos como
restricciones: así los triángulos de las calles son más regulares y el grafo sigue el eje de cada calle.
Cada cara guarda si es *calle* (centroide dentro del límite y fuera de toda manzana). Tras insertar o
eliminar un obstáculo sólo se clasifican las caras nuevas.

**Obstáculos.** Un obstáculo es un disco (centro, radio). El centro se inserta como vértice de la
CDT, y la eliminación usa `cdt.remove`, que re-triangula sólo el hueco. No se admiten obstáculos con el
centro dentro de una manzana o sobre un muro, ni obstáculos que tapen al agente o al destino.

**Voronoi restringido.** El grafo es el dual de la CDT restringido a las calles. Hay un nodo por
triángulo de calle y una arista por cada arista de Delaunay **no fija** entre dos triángulos de calle,
porque una arista de Voronoi nunca cruza un muro.
* *Nodo*: de entre el circuncentro (el vértice de Voronoi clásico, si cae dentro del triángulo), el
  centroide, el incentro y el promedio de los portales, se elige el candidato con mayor holgura. En
  calles largas el circuncentro de triángulos obtusos cae fuera del triángulo, incluso al otro lado de un
  muro. El promedio de portales cae sobre el eje de la calle (aproxima el eje medio de los muros).
* *Portal*: la arista de Voronoi cruza la arista de Delaunay `(a, b)` por el punto medio de su tramo
  libre. Ese tramo es lo que queda tras restar el radio de los obstáculos y, si el otro extremo es una
  esquina de manzana, la distancia real del obstáculo al muro.
* **Bloqueo**: si el tramo libre mide menos que el diámetro del agente, la arista no se agrega al grafo
  (en rojo en la interfaz). Así es como "el tramo desaparece y la ruta se recalcula por otra calle".

**A\*.** El costo de cada arista es `longitud · (1 + λ / holgura)`, donde la holgura es la distancia
libre mínima del tramo (al obstáculo o muro más cercano). Con λ = 0 se obtiene la ruta más corta por el
grafo; con λ grande se prefieren calles anchas y centradas. Como el costo nunca es menor que la longitud,
la distancia euclidiana al destino es una heurística admisible. El inicio y el destino se conectan al
nodo de su triángulo y a los nodos vecinos a través de los portales.

**Suavizado (opcional, `S` / `--smooth`).** Elimina puntos mientras el segmento recto siga siendo
seguro: lo comprueba recorriendo la triangulación con `line_walk`, sin cruzar muros y respetando el
radio del agente. Acorta la ruta, pero deja de favorecer la holgura.

## Pruebas

`tests/test_navigator.cpp` verifica, entre otras cosas:
* el formato del archivo;
* que insertar y eliminar obstáculos deja la CDT válida;
* que un obstáculo que cierra una calle elimina tramos y obliga a rodear;
* que un obstáculo pequeño no la cierra;
* que no hay ruta si el destino queda encerrado;
* que el callejón de 6 m deja pasar a un agente de radio 1 pero no a uno de radio 3.5;
* que λ aumenta la holgura.

Cada ruta se recorre en pasos de 0.25 m para comprobar que nunca entra a una manzana ni a un obstáculo.

## Limitaciones conocidas

* El grafo de Voronoi se reconstruye completo (O(n)) tras cada cambio. La triangulación sí se
  actualiza de forma incremental. Para mapas de miles de manzanas convendría actualizar sólo las caras
  afectadas.
* La comprobación de ancho mira cada arista de Delaunay cruzada (como en TA\* de Demyen y Buro), pero
  no el ancho al atravesar el interior de cada triángulo. En casos extremos, con obstáculos muy grandes
  junto a triángulos muy pequeños, la holgura real puede ser algo menor que la estimada.
* Los obstáculos son discos. Un obstáculo poligonal se puede aproximar con varios discos.
* Hay un solo nodo por triángulo, y debe llegar en línea recta a todas sus salidas sin acercarse a un
  obstáculo. Con un obstáculo muy grande en un cruce puede no existir tal punto aunque el agente quepa:
  en un cruce de 20 m, un obstáculo de radio 10 deja 4.1 m junto a cada esquina, pero la ruta lo rodea
  (criterio conservador).
