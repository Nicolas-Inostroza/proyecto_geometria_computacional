# Explicación del funcionamiento

Este documento explica en detalle tres partes del proyecto:

1. Cómo se triangula el mapa y cómo se obtiene el diagrama de Voronoi restringido que guía al agente por el medio de las calles.
2. Cómo se lee y se construye el mapa, cómo crear uno a mano y qué formas pueden tener las manzanas.
3. Cómo se aplica el algoritmo de búsqueda A* sobre ese grafo.

Las referencias a código apuntan a `src/navigator.cpp` y `src/city_map.cpp`.

> **Idea clave.** Los edificios **no** son puntos de Voronoi. Los *sitios* del diagrama son puntos repartidos a lo largo de los **muros** de las manzanas (más los centros de los obstáculos). Los **vértices** del diagrama de Voronoi quedan en las **calles**, y eso es lo que hace que la ruta vaya por el medio.

---

## 1. Triangulación y diagrama de Voronoi restringido

### 1.1 Los muros se cortan en tramos cortos

`Navigator::insertPolygonConstraints` recorre cada lado del límite de la ciudad y de cada manzana, y lo corta en tramos de a lo más `max_segment` metros (10 por defecto, opción `--max-segment`):

```
manzana 20..100 en x:   (20,80)──(30,80)──(40,80)── … ──(100,80)
                        cada punto es un vértice de la triangulación
                        cada tramo es una arista FIJA (constraint)
```

Así, cada muro queda representado por muchos puntos y no solo por sus esquinas.

### 1.2 Triangulación de Delaunay restringida (CDT)

Con esos puntos y tramos, CGAL construye una `Constrained_Delaunay_triangulation_2` (núcleo `Exact_predicates_inexact_constructions_kernel`). Tiene dos propiedades:

- **Restringida:** ningún triángulo cruza un muro, porque las aristas fijas siempre aparecen en la triangulación.
- **Delaunay:** entre todas las triangulaciones que respetan los muros, elige la que evita triángulos muy alargados. Si se pudiera llegar al vértice sin cruzar un muro, el círculo que pasa por los tres vértices de un triángulo no puede contener otro vértice.

El resultado triangula todo el rectángulo de la ciudad, tanto las manzanas como las calles.

### 1.3 Qué triángulos son calle

`Navigator::classifyNewFaces` marca cada triángulo como **calle** si su centroide está dentro del límite y fuera de todas las manzanas. Basta con mirar el centroide porque ningún triángulo cruza un muro: un triángulo está completo dentro de una manzana o completo fuera. Los triángulos de manzana se dibujan en gris y se ignoran.

Esta clasificación es incremental: al insertar o quitar un obstáculo solo se clasifican los triángulos nuevos (los que tienen `classified == false`).

### 1.4 El grafo de Voronoi como dual de la triangulación

El diagrama de Voronoi es el **dual** de la triangulación de Delaunay:

| Triangulación de Delaunay | Diagrama de Voronoi |
|---|---|
| Triángulo | Vértice (nodo) |
| Arista compartida por dos triángulos | Arista que une esos dos nodos y cruza la arista compartida |

`Navigator::buildGraph` construye ese dual, pero **restringido**:

- Crea **un nodo por cada triángulo de calle**.
- Une dos nodos solo si sus triángulos comparten una arista **que no es muro** (`if (f->is_constrained(i)) continue;`). Nunca hay una conexión que atraviese un edificio.

### 1.5 Por qué el nodo queda en el medio de la calle

En Voronoi, el vértice de un triángulo es su **circuncentro**: el punto que está a la misma distancia de sus tres vértices. En una calle entre dos manzanas, cada triángulo tiene vértices en **los dos muros**, porque cruza la calle. Un punto equidistante de ambos lados queda en el eje central.

Ejemplo con la calle horizontal entre y = 80 e y = 100 (20 m de ancho), con puntos cada 10 m:

```
y=100  ●─────────●─────────●        muro de la manzana de arriba
       │╲        │╲
       │  ╲   ✕  │  ╲               ✕ = circuncentro
       │    ╲    │    ╲
y=80   ●─────────●─────────●        muro de la manzana de abajo
      x=20     x=30
```

El triángulo (20,80), (30,80), (20,100) es rectángulo, y su circuncentro es el punto medio de la hipotenusa: **(25, 90)**. Está justo a mitad de la calle. Si se repite esto en cada triángulo, los nodos forman una línea por el centro de la calle, que es el **eje medio** de la calle.

Por eso importa cortar los muros (sección 1.1). Si una manzana de 80 m tuviera solo sus 4 esquinas, los triángulos serían largos y delgados, y sus circuncentros quedarían lejos del centro, o incluso al otro lado de un muro. Mientras más cortos los tramos (menor `max_segment`), más se parece el grafo al eje medio real, a cambio de más triángulos y más cálculo.

| `max_segment` | Efecto |
|---|---|
| Pequeño (p. ej. 3) | Más triángulos y nodos: el grafo sigue mejor el eje de la calle, pero el cálculo es más lento |
| Grande (p. ej. 50) | Menos triángulos: el cálculo es más rápido, pero el grafo es más tosco y la ruta zigzaguea más |

### 1.6 Corrección para triángulos obtusos

En un triángulo obtuso, el circuncentro cae **fuera** del triángulo, y podría quedar al otro lado de un muro. Por eso `Navigator::bestPointInFace` no usa siempre el circuncentro. Prueba varios candidatos:

1. El circuncentro (solo si cae dentro del triángulo).
2. El centroide.
3. El promedio de los "portales" del triángulo: los puntos medios de sus aristas que no son muro. En una calle, esas aristas la cruzan de lado a lado, así que sus puntos medios están sobre el eje.
4. El incentro.

Elige **el que queda más lejos de muros y obstáculos** (`clearanceInFace`). Ese es el nodo, y esa distancia es su **holgura** (cuánto espacio libre tiene alrededor). Si la holgura es menor que el radio del agente, el nodo queda **bloqueado**.

### 1.7 Aristas del grafo y portales

Para unir el nodo `u` con su vecino `v`, la ruta no va en línea recta de un nodo al otro. Pasa por el **portal**, que es el punto medio del tramo libre de la arista compartida (`Navigator::computePortal`):

```
nodo u ──► portal (en la arista compartida) ──► nodo v
```

El tramo libre es la arista menos lo que ocupan los obstáculos en sus extremos:

```
espacio libre = largo de la arista − radio del obstáculo en un extremo − radio del obstáculo en el otro
```

Las esquinas de manzana tienen radio 0. Si un extremo es un obstáculo y el otro es un vértice de muro, se usa la distancia real del obstáculo al muro, no solo a ese vértice.

Si el espacio libre mide menos de `2 × radio del agente`, el agente no cabe: la conexión no se crea y la arista se guarda en `blockedPortals()`. La interfaz las dibuja **en rojo**: son los pasos que un obstáculo cerró. Por eso las líneas rojas salen siempre del obstáculo hacia el muro u otro obstáculo cercano.

### 1.8 Obstáculos

Un obstáculo es un círculo (centro y radio). `Navigator::addObstacle` inserta su **centro** como un vértice más de la triangulación y guarda su radio en el vértice (`VertexInfo`). CGAL rehace solo los triángulos de esa zona. `Navigator::removeObstacle` quita el vértice y CGAL vuelve a triangular el hueco.

Un obstáculo se rechaza si su centro cae dentro de una manzana o fuera de la ciudad, sobre un muro, sobre un vértice que ya existe, o si taparía al agente o al destino.

---

## 2. Cómo se lee y se construye el mapa

### 2.1 Formato del archivo

Una entidad por línea, coordenadas en metros; `#` inicia un comentario.

| Palabra clave | Qué espera | Validación |
|---|---|---|
| `BOUNDARY` / `LIMITE` | pares `x y` | Al menos 3 vértices. Solo uno por archivo. Opcional |
| `BLOCK` / `MANZANA` | pares `x y` | Al menos 3 vértices. Una línea por manzana |
| `OBSTACLE` / `OBSTACULO` | `x y radio` | Radio mayor que 0. Opcional |
| `START` / `INICIO` | `x y` | Exactamente 2 números. Opcional |
| `GOAL` / `META` | `x y` | Exactamente 2 números. Opcional |

### 2.2 Lectura

`CityMap::parse` lee el archivo línea por línea:

1. Borra todo lo que está después de `#`.
2. Toma la primera palabra como palabra clave, sin importar mayúsculas o minúsculas.
3. Lee el resto de la línea como números. Si alguno no es un número, da error con el número de línea.
4. Valida según la palabra clave (tabla anterior).
5. Si el último vértice de un polígono repite el primero, se elimina: el polígono se cierra solo.
6. Al final, exige que haya al menos una manzana o un límite.

`CityMap` no depende de CGAL: solo guarda listas de puntos.

### 2.3 Construcción

El constructor `Navigator::Navigator`:

1. Si no hay `BOUNDARY`, usa el rectángulo que envuelve todas las manzanas más un margen de 20 m (`CityMap::ensureBoundary`).
2. Comprueba que el límite y cada manzana sean **polígonos simples** (que sus lados no se crucen). Si alguno no lo es, da error.
3. Si una manzana sale del límite, muestra un aviso pero la acepta.
4. Inserta los muros en la triangulación y clasifica los triángulos (secciones 1.1 a 1.3).
5. Agrega los obstáculos iniciales. Si alguno es inválido, se ignora con un aviso.

### 2.4 Crear un mapa a mano

Crea un archivo de texto, por ejemplo `data/mi_mapa.txt`:

```
# Mi ciudad
BOUNDARY 0 0  200 0  200 150  0 150

# Rectángulo
BLOCK 20 20  80 20  80 60  20 60

# Triángulo
BLOCK 110 20  180 20  145 65

# Forma de L (cóncava)
BLOCK 20 90  60 90  60 110  90 110  90 130  20 130

# Hexágono irregular
BLOCK 120 90  150 85  175 100  170 125  140 135  115 115

OBSTACLE 100 75 5
START 10 10
GOAL 190 140
```

Para revisarlo:

```bash
./build/nav_gui data/mi_mapa.txt
./build/nav_cli data/mi_mapa.txt --svg mi_mapa.svg
```

Consejos:

- Dibújalo primero en papel cuadriculado.
- Usa calles de al menos unos 6 m. Con el radio del agente por defecto (1 m), el mínimo absoluto es 2 m.
- No importa si recorres los vértices en sentido horario o antihorario.

### 2.5 Manzanas no rectangulares

**Sí se puede.** Una manzana puede ser **cualquier polígono simple**, también cóncavo. El mapa de ejemplo ya lo usa: hay una manzana en L en (320..400, 20..80) y otra con una esquina recortada en (120..200, 180..240).

| Caso | ¿Se puede? |
|---|---|
| Triángulos, pentágonos, formas en L, U o T | Sí |
| Lados que se cruzan (forma de 8) | No: error "no es un polígono simple" |
| Curvas o círculos | Solo aproximados con muchos vértices, por ejemplo un círculo con 16 a 24 puntos |
| Manzanas con patio interior (hueco) | No: si pones una manzana dentro de otra, el centroide del patio queda dentro de la grande y se cuenta como edificio |
| Manzanas que se solapan | No: el resultado es incorrecto |
| Calles más angostas que 2 × radio del agente | Sí, pero quedan bloqueadas |

---

## 3. Búsqueda A*

Está en `Navigator::findPath`.

### 3.1 El grafo

Se usan los nodos del grafo de Voronoi más **dos nodos virtuales**: `S` (inicio) y `G` (destino).

1. Se comprueba que el inicio y el destino estén en una calle y que el agente quepa ahí (`isFree`).
2. Se busca el triángulo que contiene cada uno (`locateStreetFace`).
3. **`S` se conecta** (función `connect`) con el nodo de su propio triángulo y con los nodos de los triángulos vecinos, pasando por sus portales.
4. **`G` se conecta igual**, en sentido inverso.
5. Si el inicio y el destino están en el **mismo triángulo** y hay línea recta segura entre ellos, se agrega además una conexión directa `S → G`.

Los nodos bloqueados y los portales cerrados no se usan.

### 3.2 El costo de cada arista

`Navigator::edgeCost`:

```
costo = longitud × (1 + λ / holgura)
```

- **`longitud`**: distancia nodo → portal → nodo.
- **`holgura`**: el espacio libre más pequeño a lo largo de esa arista (entre los dos nodos y el portal). Nunca se usa menos de 0,05 para no dividir por cero.
- **λ = 0:** el costo es solo la distancia, así que A* busca la ruta más corta.
- **λ alto:** pasar cerca de muros u obstáculos sale caro, así que la ruta prefiere calles anchas aunque sean más largas. En la interfaz, λ se cambia con `{` y `}`; en la línea de comandos, con `--lambda`.

### 3.3 La heurística

```
h(v) = distancia en línea recta de v al destino
```

Es **admisible**: nunca sobreestima. Cada costo es al menos la longitud del tramo (porque `1 + λ/holgura ≥ 1`), y ningún camino es más corto que la línea recta. Además es **consistente**, así que A* no necesita volver a abrir un nodo ya cerrado.

### 3.4 El ciclo principal

Es el A* clásico, con una cola de prioridad ordenada por `f = g + h`:

```
g[S] = 0;  meter S en la cola
mientras la cola no esté vacía:
    u = el nodo con menor f;  si ya estaba cerrado, saltarlo;  cerrarlo
    si u == G: terminar
    para cada vecino v de u:
        si g[u] + costo(u,v) < g[v]:
            g[v] = g[u] + costo(u,v)
            guardar de dónde vino v (y el portal por el que pasó)
            meter v en la cola con prioridad g[v] + h(v)
```

En vez de actualizar las prioridades dentro de la cola, se vuelve a meter el nodo y las entradas viejas se descartan con `closed[u]`. Si la cola se vacía sin llegar a `G`, no hay ruta: los obstáculos bloquean todas las calles posibles.

### 3.5 Reconstrucción y suavizado

- Desde `G` se sigue `came` hacia atrás hasta `S`, agregando los nodos y los portales. Esa es la ruta "cruda" (`PathResult::raw`), que zigzaguea por el eje de las calles. También se registra la **holgura mínima** de toda la ruta.
- Con el suavizado activado (tecla `S` o `--smooth`) se aplica `Navigator::smooth`, que **tensa la ruta como un hilo**: desde cada punto salta al punto más lejano de la ruta al que se puede llegar en línea recta sin acercarse a muros ni obstáculos (`segmentIsSafe`). La ruta queda más corta, pero pierde la preferencia por ir lejos de los obstáculos.

### 3.6 Qué pasa al agregar un obstáculo

1. El obstáculo se inserta en la triangulación (`addObstacle`). CGAL rehace solo los triángulos de esa zona y se clasifican solo los triángulos nuevos.
2. El grafo de Voronoi queda marcado como desactualizado (`graph_dirty_`) y se **reconstruye completo** antes del siguiente A*. Solo la triangulación es incremental; el grafo no.
3. En la interfaz se vuelve a ejecutar A* desde la **posición actual** del agente.
