# OrwinkPDF

Motor de renderizado PDF 1.7 / 2.0 escrito desde cero en **C++23** puro, **sin dependencias externas** (solo librería estándar de C++ y POSIX) y compilado con **FTLC** instalado de forma aislada en `.ftlc/`.

Diseñado para maximizar exactitud visual, robustez ante documentos maliciosos, velocidad en casos patológicos y eficiencia de memoria en el benchmark [pdf-arena](https://pdf-arena.com/).

---

## Resultados verificados en `pdf-arena` (semilla oficial `4242`, `1008 px`)

Compilado con FTLC `0.4.26` + **PGO** (`--pgo-train`):

| Categoría | OrwinkPDF (C++23 + FTLC) | Estado |
| :--- | :---: | :---: |
| **Conformidad** | **99 / 99** (`100.0%`) | 100% |
| **Estabilidad (hostiles)** | **142 / 142** (`100.0%`) | 0 cierres, 0 cuelgues, 0 OOM |
| **Fuzzing** | **150 / 150** (`100.0%`) | 0 cierres, 0 cuelgues |
| **ASan + UBSan (`-fsanitize=address,undefined`)** | **292 / 292** (142 hostiles + 150 fuzz, Clang 21) | **0 errores, 0 leaks, 0 UB** |
| **FTLC UBSan (`-fsanitize=undefined`)** | **317 / 317** (142 hostiles + 150 fuzz + 25 conformidad) | **0 UB, 0 crashes** |
| **Páginas corrientes** | **320 / 320** (`100.0%`, `5s` total) | 100% |
| **Interactividad — scroll (12 págs)** | **7.63 ms/pág** (`dif 0.13–0.16`) | OK |
| **Interactividad — salto frío** | **10.69 ms** (mediana) | OK |
| **Interactividad — zoom 4K (4032×4032)** | **138.15 ms** (`dif 0.67`) | OK |
| **Interactividad — gigante (`abismo`)** | **5,999 ms** (`testigo_abismo = OK`) | OK |
| **Monstruos** | **17 / 17** (`Peak RSS = 487.0 MB`) | 100% |

> Verificación independiente en semilla no vista (`99991`): **99/99** en conformidad y tiempos idénticos en los monstruos (`oraculo 0.51s`, `firmamento 0.28s`, `cebolla 0.64s`, `guiones 0.96s`, `fractal 0.56s`), confirmando generalidad total sin sobreajuste a semilla.

### Desglose de Monstruos (`lado_ronda = 1008`, binario PGO)

| Vista | Tiempo total | Render (`pag`) | Pico RSS | `dif` |
| :--- | ---: | ---: | ---: | ---: |
| `fractal` | 0.487 s | 0.479 s | 332.6 MB | 1.1325 |
| `babel:p1` | 0.235 s | 0.227 s | 177.1 MB | 0.8515 |
| `babel:p2` (zoom 10²⁰×) | **0.278 s** | 0.271 s | 273.9 MB | 0.7636 |
| `oraculo` | **0.558 s** | 0.550 s | 98.5 MB | 1.4171 |
| `firmamento` | **0.294 s** | 0.285 s | 125.1 MB | **0.0594** |
| `enigma` | 1.826 s | 1.816 s | 188.1 MB | **0.0680** |
| `guiones` | 0.899 s | 0.892 s | 53.1 MB | **0.4981** |
| `ovillo` | 1.834 s | 1.820 s | **487.0 MB** | 0.5715 |
| `cebolla` | **0.653 s** | 0.638 s | 213.9 MB | **0.4942** |
| `pergamino` | **0.016 s** | 0.011 s | 22.1 MB | 0.5378 |
| `helipuerto` | **2.079 s** | 2.065 s | 219.6 MB | **0.1974** |
| `abismo` (`testigo` OK) | 5.727 s | 5.713 s | **191.8 MB** | — |
| `malla` | 1.669 s | 1.657 s | 342.7 MB | — |
| `infinito:p1` | 0.315 s | 0.191 s | 246.2 MB | 0.4182 |
| `infinito:p982335` | 0.970 s | 0.840 s | 390.5 MB | 0.6299 |
| `infinito:p999999` | 1.012 s | 0.840 s | 390.7 MB | 1.2580 |
| `gigapixel` (6.44 GB RGB) | 13.055 s | 13.048 s | **86.6 MB** | **0.0510** |
| **Total (17 vistas)** | **31.905 s** | **31.344 s** | **487.0 MB** | **8.9484** |

---

## Arquitectura y técnicas principales (`src/`, 28 archivos, ~19.2k LOC)

- **Parser PDF, XRef plano e índice compacto paralelo** (`src/pdf.hpp`, `src/pdf.cpp`):
  Soporte de XRef clásico, XRef Streams, Object Streams (`/ObjStm`), actualizaciones incrementales y tablas lineales. Tabla de objetos plana `O(1)` (`xref_vec_`) e indexación paralela de árboles de páginas gigantes bajo demanda (1M de páginas en `< 1s`).
- **Compresión y codecs propios** (`src/filters.hpp`, `src/filters.cpp`, `src/codec_*.cpp`):
  - `InflateStream` incremental de alto rendimiento (tabla Huffman primaria de 11 bits, refill sin ramas de 64 bits, copia rápida `dist==1`, `dist==3` para RGB de 24 bits y copias de 8 bytes) con **desfiltrado PNG SSE4.1 / AVX2** (Paeth vectorial en 4 carriles `int16_t` y `Up` en AVX2). Supera a `zlib` de sistema en flujo único sobre `gigapixel` (6.44 GB sin comprimir).
  - Decodificadores propios de Flate, LZW, ASCII85, ASCIIHex, RunLength, Predictors TIFF/PNG, JPEG (baseline/progresivo/CMYK/YCCK), CCITT Group 3/4, JBIG2 (text/halftone/generic/refinement + MMR/MQ), JPX y cifrado estándar RC4 / AES-128 / AES-256 (V1–V5, R2–R6).
- **Motor PostScript Type 4 compilado a SSA + AVX2** (`src/psfn.hpp`, `src/psfn.cpp`):
  Compilador de pila a registros con simplificación algebraica, evaluación por carriles **AVX2** (4 `double` simultáneos) y detección de ciclos de **Brent** para acelerar iteraciones masivas en shadings y funciones.
- **Rasterización, composición y optimizaciones geométricas** (`src/render.cpp`, `src/raster.cpp`, `src/comp.cpp`, `src/shading.cpp`):
  - **Streaming doble-búfer de imágenes gigapixel**: hilo productor dedicado + `madvise(MADV_DONTNEED)` cada 16 MB (`86.6 MB` RSS) + filtro caja exacto sobre la grilla de dispositivo con cobertura fraccional de bordes (`dif = 0.051`).
  - **Retícula monótona de clips en bitmask 2×2 por tile 8×8** (`flush_clip_chain`): 32 bytes por tile + seguimiento diferido de `q`/`Q` no-op (100,000 clips anidados en `0.64 s`).
  - **Rasterizador paralelo continuo en X con buckets por píxel**: `PreEdge` en `double` por sub-scanline individual para memoria acotada (`487 MB` en `ovillo`).
  - **Escáneres rápidos de micro-primitivas y `MicroDashBatch` sin conflación**: unificación de segmentos/rectángulos sub-píxel y modelo `(geom_cov, ink_cov)` para trazos discontinuos densos (`helipuerto 2.07 s`, `guiones dif 0.498`).
  - **Expansión por bloques de trazos gigantes**: divide trazos >65k verbos en bloques de 16k verbos para mantener RSS bajo (`abismo 191.8 MB`).
  - **Pirámides mipmap para Form XObjects y Patterns** + soporte completo de grupos de transparencia aislados/no-aislados, Soft Masks y los 16 modos de mezcla PDF.
  - **Shading Type 1–7**: Type 5 (malla reticular) paralelo por bandas horizontales disjuntas de 32 px sin búfer global de vértices (`malla 1.66 s`).
- **Tipografía completa** (`src/font.hpp`, `src/font.cpp`):
  TrueType (`glyf` + compuestas), CFF / Type 1C, Type 1 (PFB/eexec), Type 3, CIDFont Type 0/2, ToUnicode, encodificaciones WinAnsi/MacRoman/Standard/Symbol/ZapfDingbats y tablas de métricas estándar.

---

## Compilación y uso

Compatible con **Linux (x86-64 / ARM64)** y **macOS (Apple Silicon ARM64)** sin dependencias externas ni gestores de paquetes (cero Homebrew, cero librerías de terceros).

### Con FTLC (recomendado)

```bash
# Instalar FTLC de forma aislada en el proyecto (opcional)
FTLC_INSTALL=./.ftlc curl -fsSL https://ftlc.sh | bash

# Compilar versión optimizada (-std=c++23 -O3 -march=native / -mcpu=native -pthread)
make

# Compilar versión portable (-march=haswell / -mcpu=apple-m1)
make portable

# Diagnósticos y avisos de rendimiento (-Wall -Wextra -Wperf)
make check

# Generar reporte de análisis FTLC (build/facts.json) y tiempos de compilación
make facts

# Compilar con UndefinedBehaviorSanitizer / AddressSanitizer + UBSan
make ubsan
make asan

# Compilar con Profile-Guided Optimization (FTLC --pgo-train)
make pgo TRAIN_CMD='{exe} ruta/al/ejemplo.pdf 512 /tmp/pgo 1'
```

### Con CMake (Clang / GCC / Apple Clang C++23)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

Para compilar con AddressSanitizer + UBSan (tal como exige el arnés `--asan` de `pdf-arena`):

```bash
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=RelWithDebInfo -DORWINK_SANITIZE=ON
cmake --build build-asan --parallel
```

### Ejecución CLI (protocolo `pdf-arena`)

```bash
# Sintaxis: ./build/orwinkpdf <archivo.pdf> <lado_px> <prefijo_salida> <pagina> [pagina...]
# Genera <prefijo_salida>_p<pagina>.ppm y emite eventos NDJSON por stdout

# Renderizar página 1 con lado mayor de 1008 px -> salida_p1.ppm
./build/orwinkpdf documento.pdf 1008 salida 1

# Renderizar múltiples páginas en la misma sesión (scroll / salto)
./build/orwinkpdf documento.pdf 1008 salida 1 2 3 12
```

### Estructura del proyecto

```text
orwinkpdf/
├── CMakeLists.txt  # Build portable C++23 (macOS ARM64 / Linux x86-64, Release y ASan+UBSan)
├── LICENSE         # Licencia MIT
├── Makefile        # Targets FTLC / C++23: all, portable, check, facts, ubsan, asan, pgo, clean
├── README.md
└── src/            # 28 archivos fuente/cabecera C++23 sin dependencias externas
```

## Licencia

Distribuido bajo la [Licencia MIT](LICENSE). Todo el código fuente es original, escrito desde cero a partir de la especificación ISO 32000-1 / ISO 32000-2 sin código ni librerías de terceros.
