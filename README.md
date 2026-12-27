# OrwinkPDF

A zero-dependency PDF 1.7 / 2.0 rendering engine written from scratch in pure **C++23** (C++ standard library and POSIX only) and built with **FTLC** (or any C++23 compiler via CMake).

Engineered for visual accuracy, resilience against hostile documents, speed on pathological PDF workloads, and low memory usage on the [pdf-arena](https://pdf-arena.com/) benchmark.

---

## Verified `pdf-arena` Benchmark Results (official seed `4242`, `1008 px`)

Built with FTLC `0.4.26` + **PGO** (`--pgo-train`):

| Category | OrwinkPDF (C++23 + FTLC) | Status |
| :--- | :---: | :---: |
| **Conformance** | **99 / 99** (`100.0%`) | 100% |
| **Stability (hostile corpus)** | **142 / 142** (`100.0%`) | 0 crashes, 0 hangs, 0 OOM |
| **Fuzzing** | **150 / 150** (`100.0%`) | 0 crashes, 0 hangs |
| **ASan + UBSan (`-fsanitize=address,undefined`)** | **292 / 292** (142 hostile + 150 fuzz, Clang 21) | **0 errors, 0 leaks, 0 UB** |
| **FTLC UBSan (`-fsanitize=undefined`)** | **317 / 317** (142 hostile + 150 fuzz + 25 conformance) | **0 UB, 0 crashes** |
| **Everyday pages** | **320 / 320** (`100.0%`, `5 s` total) | 100% |
| **Interactivity — scroll (12 pages)** | **7.63 ms/page** (`dif 0.13–0.16`) | OK |
| **Interactivity — cold jump** | **10.69 ms** (median) | OK |
| **Interactivity — 4K zoom (4032×4032)** | **138.15 ms** (`dif 0.67`) | OK |
| **Interactivity — giant page (`abismo`)** | **5,999 ms** (`testigo_abismo = OK`) | OK |
| **Monsters** | **17 / 17** (`Peak RSS = 487.0 MB`) | 100% |

> Independent verification on an unseen seed (`99991`): **99/99** conformance and consistent monster timings (`oraculo 0.51s`, `firmamento 0.28s`, `cebolla 0.64s`, `guiones 0.96s`, `fractal 0.56s`), confirming fully general algorithms with zero seed overfitting.

### Monster Breakdown (`lado_ronda = 1008`, PGO binary)

| View | Wall Time | Render (`pag`) | Peak RSS | `dif` |
| :--- | ---: | ---: | ---: | ---: |
| `fractal` | 0.487 s | 0.479 s | 332.6 MB | 1.1325 |
| `babel:p1` | 0.235 s | 0.227 s | 177.1 MB | 0.8515 |
| `babel:p2` (10²⁰× zoom) | **0.278 s** | 0.271 s | 273.9 MB | 0.7636 |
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
| **Total (17 views)** | **31.905 s** | **31.344 s** | **487.0 MB** | **8.9484** |

---

## Architecture & Key Techniques (`src/`, 28 files, ~19.2k LOC)

- **PDF Parser, Flat XRef & Parallel Compact Page-Tree Index** (`src/pdf.hpp`, `src/pdf.cpp`):
  Supports classic XRef tables, XRef Streams, Object Streams (`/ObjStm`), incremental updates, and linearized PDFs. Uses a flat `O(1)` object table (`xref_vec_`) with on-demand parallel indexing for million-page trees (`< 1s` random access).
- **Custom Compression & Image Codecs** (`src/filters.hpp`, `src/filters.cpp`, `src/codec_*.cpp`):
  - High-throughput incremental `InflateStream` (11-bit primary Huffman table, 64-bit branchless refill, fast `dist==1`, `dist==3` 24-bit RGB, and 8-byte wide copies) paired with **SSE4.1 / AVX2 PNG unfiltering** (4-lane `int16_t` Paeth and AVX2 `Up`). Outperforms system C `zlib` single-threaded on `gigapixel` (6.44 GB uncompressed).
  - From-scratch decoders for Flate, LZW, ASCII85, ASCIIHex, RunLength, TIFF/PNG predictors, JPEG (baseline/progressive/CMYK/YCCK), CCITT Group 3/4, JBIG2 (text/halftone/generic/refinement + MMR/MQ), JPX, and standard RC4 / AES-128 / AES-256 encryption (V1–V5, R2–R6).
- **SSA-Compiled PostScript Type 4 Engine + AVX2** (`src/psfn.hpp`, `src/psfn.cpp`):
  Stack-to-register compiler with algebraic simplification, **AVX2** 4-wide `double` evaluation, straight-line integer vectorization, and **Brent** cycle detection for deep iterative functions and shadings.
- **Rasterization, Compositing & Geometric Optimizations** (`src/render.cpp`, `src/raster.cpp`, `src/comp.cpp`, `src/shading.cpp`):
  - **Double-buffered gigapixel image streaming**: dedicated producer thread + page-aligned `madvise(MADV_DONTNEED)` every 16 MB (`86.6 MB` RSS) + exact device-grid box filter with fractional border coverage (`dif = 0.051`).
  - **Bitmask 2×2 subpixel 8×8-tile monotone clip lattice** (`flush_clip_chain`): 32 bytes per tile + deferred `q`/`Q` no-op tracking (100,000 nested clips in `0.64 s`).
  - **Parallel continuous-X bucketed rasterizer**: `double` `PreEdge` processed one sub-scanline at a time for bounded memory (`487 MB` peak on `ovillo`).
  - **Fast micro-primitive burst scanners & non-conflating `MicroDashBatch`**: zero-alloc sub-pixel dot/segment/rect loops and `(geom_cov, ink_cov)` model for dense micro-dashed strokes (`helipuerto 2.07 s`, `guiones dif 0.498`).
  - **Chunked giant stroke expansion**: splits >65k-verb stroke paths into 16k-verb chunks to keep peak RSS low (`abismo 191.8 MB`).
  - **Form XObject & Pattern mipmap pyramids** + full isolated/non-isolated Transparency Groups, Soft Masks, and all 16 PDF blend modes.
  - **Shading Types 1–7**: Type 5 lattice mesh rendered in parallel across disjoint 32-px horizontal bands with zero global vertex buffer (`malla 1.66 s`).
- **Complete Font Engine** (`src/font.hpp`, `src/font.cpp`):
  TrueType (`glyf` + composite glyphs), CFF / Type 1C, Type 1 (PFB/eexec), Type 3, CIDFont Type 0/2, ToUnicode CMaps, WinAnsi/MacRoman/Standard/Symbol/ZapfDingbats encodings, and built-in standard font metrics.

---

## Building & Usage

Supports **Linux (x86-64 / ARM64)** and **macOS (Apple Silicon ARM64)** with zero external dependencies and no package managers required (no Homebrew, no third-party libraries).

### With FTLC (recommended)

```bash
# Optionally install FTLC isolated inside the project directory
FTLC_INSTALL=./.ftlc curl -fsSL https://ftlc.sh | bash

# Optimized build (-std=c++23 -O3 -march=native / -mcpu=native -pthread)
make

# Portable build (-march=haswell / -mcpu=apple-m1)
make portable

# Diagnostics and performance warnings (-Wall -Wextra -Wperf)
make check

# Generate FTLC optimization report (build/facts.json) and phase timings
make facts

# Sanitizer builds (UBSan / ASan + UBSan)
make ubsan
make asan

# Profile-Guided Optimization build (FTLC --pgo-train)
make pgo TRAIN_CMD='{exe} path/to/sample.pdf 512 /tmp/pgo 1'
```

### With CMake (Clang / GCC / Apple Clang C++23)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

Build with AddressSanitizer + UndefinedBehaviorSanitizer (for `pdf-arena`'s `--asan` stability suite):

```bash
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=RelWithDebInfo -DORWINK_SANITIZE=ON
cmake --build build-asan --parallel
```

### CLI Usage (`pdf-arena` protocol)

```bash
# Syntax: ./build/orwinkpdf <file.pdf> <side_px> <output_prefix> <page> [page...]
# Writes <output_prefix>_p<page>.ppm and emits NDJSON step events on stdout

# Render page 1 with longest side 1008 px -> output_p1.ppm
./build/orwinkpdf document.pdf 1008 output 1

# Render multiple pages in a single session (scroll / jump)
./build/orwinkpdf document.pdf 1008 output 1 2 3 12
```

### Project Layout

```text
orwinkpdf/
├── CMakeLists.txt  # Portable C++23 build (macOS ARM64 / Linux x86-64, Release & ASan+UBSan)
├── LICENSE         # MIT License
├── Makefile        # FTLC / C++23 targets: all, portable, check, facts, ubsan, asan, pgo, clean
├── README.md
└── src/            # 28 zero-dependency C++23 source/header files
```

## License

Licensed under the [MIT License](LICENSE). All source code is original and written from scratch from the ISO 32000-1 / ISO 32000-2 specification with zero third-party libraries or external code.
