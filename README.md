# OrwinkPDF

A zero-dependency PDF 1.7 / 2.0 rendering engine written from scratch in pure **C++23** (C++ standard library and POSIX only), targeting **100% pure CPU** execution on both **x86-64 (AVX2)** and **Apple Silicon / ARM64 (NEON)**.

Uses a **dual-compiler workflow**: **FTLC `0.5.3`** for sub-second development iteration and strict `-Wall -Wextra -Wperf -Werror` checks (`0.59 s` full rebuild), paired with **Clang 21 / GCC 15 (`-O3 -flto`)** via CMake for maximum runtime performance on benchmarks.

Engineered for **100% visual & text fidelity**, hostile-PDF resilience (even under **ASan + UBSan**), low memory usage, and top speed on the [pdf-arena](https://pdf-arena.com/) benchmark.

---

## Verified `pdf-arena` v0.3.0 Benchmark Results (`1008 px`)

Built with **Clang 21.1.8 (`-O3 -flto`)** via `make release-clang`:

| Category | OrwinkPDF v0.3.0 | Status |
| :--- | :---: | :---: |
| **Conformance (`conformidad.py`)** | **353 / 353** (`100.0%`) | 100% |
| **Everyday pages (`paginas_corrientes.py`)** | **408 / 408** (`100.0%`, `28 s` total) | 100% |
| **Text fidelity (`texto.py`, 71,255 letters)** | **177 / 177 pages** (`100.0%`, `0` errors, `34 s`) | 100% |
| **Hostile stability — Release (`estabilidad.py`)** | **288 / 288** (`100.0%`) + **150 / 150 fuzz** | 0 crashes, 0 hangs, 0 OOM |
| **Hostile stability — ASan + UBSan (`--asan`)** | **288 / 288** (`100.0%`) + **150 / 150 fuzz** | **0 sanitizer errors, 0 hangs** |
| **Interactivity — scroll (12 pages, `pergamino`)** | **3 ms/page** (`dif_paginas = 0.12–0.15`) | OK |
| **Interactivity — cold jump / 4K zoom / giant** | **24 ms** jump · **100 ms** 4K zoom · **5.0 s** `abismo` | OK |
| **Monsters — 14 monsters / 16 views (`arena.py`)** | **16 / 16 `ok`** (`--escritura 1..3`: **27 / 27 `bien`**) | 100% |

### Monster Breakdown (`lado_ronda = 1008`, seed `4242`, Clang 21 LTO)

| View | Wall Time | Ref `dif` (mean ch.) | Status |
| :--- | ---: | ---: | :---: |
| `fractal` | **0.75 s** | `1.948` | `ok` |
| `gigapixel` (6.44 GB RGB) | **7.99 s** | `0.063` | `ok` |
| `abismo` | **5.04 s** | — | `ok` |
| `malla` (3000×3000 Type 5 lattice) | **0.60 s** | — | `ok` |
| `infinito:portada` (1M pages) | **0.59 s** | `0.965` | `ok` |
| `infinito:aleatoria` (`p982335`) | **1.17 s** | `0.834` | `ok` |
| `infinito:honda` (`p999999`) | **1.20 s** | `1.499` | `ok` |
| `babel:portada` | **0.43 s** | `0.761` | `ok` |
| `babel:zoom` (10²⁰× zoom) | **0.82 s** | `0.434` | `ok` |
| `oraculo` | **0.52 s** | `0.077` | `ok` |
| `firmamento` | **0.34 s** | — | `ok` |
| `enigma` | **4.21 s** | `0.086` | `ok` |
| `guiones` | **0.11 s** | `0.054` | `ok` |
| `ovillo` | **0.98 s** | `0.791` | `ok` |
| `cebolla` | **0.71 s** | `0.507` | `ok` |
| `helipuerto` | **12.89 s** | — | `ok` |

---

## Compiler Comparison (`FTLC 0.5.3` vs `Clang 21` vs `GCC 15`)

### Clean Full Rebuild (19 translation units, Linux x86-64)

| Compiler & Configuration | Clean Wall Time | Binary Size |
| :--- | ---: | ---: |
| **FTLC 0.5.3** (`make dev`, `-O3 -march=native`) | **0.59 s** | 2.8 MB |
| **GCC 15.2.0** (`make release-gcc`, `-O3 -flto`, CMake parallel) | **16.42 s** | 2.5 MB |
| **Clang 21.1.8** (`make release-clang`, `-O3 -flto`, CMake parallel) | **18.55 s** | 2.3 MB |
| **Clang 21.1.8 Scalar** (`make scalar-clang`, `-mno-avx2 -mno-sse4.1`) | **18.57 s** | 2.2 MB |
| **Clang 21.1.8 ASan+UBSan** (`make asan`, `-fsanitize=address,undefined`) | **42.58 s** | 25 MB |

FTLC compiles the entire codebase **~28×–31× faster** than GCC/Clang, enabling instant `-Wall -Wextra -Wperf -Werror` iteration during development while Clang/GCC `-O3 -flto` builds the peak-performance benchmark binary.

### Runtime & Scalar/Portable Parity (`1008 px`)

| Monster | Clang 21 LTO | GCC 15 LTO | FTLC 0.5.3 | Clang Scalar | `\|AVX2 - Scalar\|` |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `fractal` | **0.75 s** | 0.78 s | 0.88 s | 0.77 s | `0.00000` |
| `oraculo` | 0.55 s | 0.59 s | **0.52 s** | 1.98 s | `0.00000` |
| `enigma` | **4.30 s** | 4.31 s | 5.25 s | 9.46 s | `0.00000` |
| `guiones` | **0.11 s** | 0.12 s | 0.14 s | 0.12 s | `0.00000` |
| `ovillo` | **1.04 s** | 1.23 s | 1.48 s | 1.07 s | `0.05841` |
| `malla` | **0.63 s** | 0.67 s | 0.77 s | 0.70 s | `0.00000` |

---

## Architecture & Key Techniques (`src/`, 35 files)

- **PDF Parser, Flat XRef, Incremental Trailers & Repair** (`src/pdf.hpp`, `src/pdf.cpp`):
  Supports classic XRef tables, XRef Streams, Object Streams (`/ObjStm`), incremental `/Prev` trailer backfill, sorted wide dictionaries, stream metadata caching, OCMD visibility caching, malformed-file XRef & ObjStm repair scanning, linearized PDFs, and an `O(1)` flat object table (`xref_vec_`) with parallel compact page-tree indexing for million-page documents.
- **Parallel DEFLATE, Streaming Filter Chains & Pure-CPU Image Codecs** (`src/pinflate.cpp`, `src/filters.cpp`, `src/codec_*.cpp`):
  - **Speculative Parallel DEFLATE** (`src/pinflate.cpp`): discovers dynamic Huffman block boundaries in parallel across threads, decodes with symbolic back-reference prefixes, enforces strict `max_out` memory caps, and stitches exact sliding-window output with zero-init `ByteVec` buffers and automatic serial `InflateStream` fallback.
  - **Composable streaming `ByteSource` chains** (`src/filters.cpp`): handles arbitrarily chained Flate/LZW/ASCII85/ASCIIHex/RunLength/Predictor streams (`--escritura 0..3`) with bounded memory and pure-whitespace decompression-bomb protection.
  - **From-scratch codecs**: JPEG (baseline/progressive/CMYK/YCCK, truncated-scan tolerance, 8× DC downsampling), CCITT Group 3/4 (partial-row EOF retention + row-streaming decoder), full **JBIG2** (generic, refinement, symbol dictionary, halftone, Huffman/MQ, globals), full **JPEG 2000 / JP2** (EBCOT Tier-1/Tier-2, 5/3 & 9/7 IDWT, RCT/ICT, ROI, POC, `pclr`/`cmap`/`cdef`/`sYCC`), and RC4 / AES-128 / AES-256 encryption (V1–V5, R2–R6).
- **Color Management** (`src/color.hpp`, `src/color.cpp`):
  - Full **ICC v2 / v4** profile engine supporting matrix-TRC (`rXYZ`/`gXYZ`/`bXYZ` + `curv`/`para` TRC), `kTRC` grayscale, `mft1`/`mft2`/`mAB` CLUT (`A2B0`/`A2B1`/`A2B2`) with L1-cached 3D/4D lookup tables, XYZ/Lab PCS, `/Range` normalization, and `/DefaultGray`/`/DefaultRGB`/`/DefaultCMYK` substitution.
  - Exact 16-corner quadrilinear **SWAR SWOP v2 CMYK-to-sRGB** transform (branchless 64-bit packed interpolation), CalGray, CalRGB, CIE Lab (Bradford chromatic adaptation), 64-ink Separation & DeviceN, Indexed, and Pattern color spaces.
- **4-Tier Font, CJK CMap & System-Font Engine** (`src/font.hpp`, `src/font.cpp`, `src/font_tables.cpp`, `src/cmap_tables.cpp`, `src/sysfont.cpp`):
  1. Embedded **TrueType** (`glyf` + composite + `post` 2.0 + symbolic/MacRoman/Unicode cmaps + tricky CJK system-font fallback), **CFF / Type 1C** (including CID `FDArray` per-FD `FontMatrix`, `hflex`/`flex`/`hflex1`/`flex1`, and `seac`), **Type 1** (PFB/eexec + built-in `/Encoding` + `seac`), and **Type 3** fonts.
  2. **Embedded compressed predefined Adobe CJK CMaps** (`src/cmap_tables.cpp`, BSD-3 licensed — see [`NOTICE`](NOTICE)) covering GB1, CNS1, Japan1, Korea1, UCS2/UTF-16/UTF-8/UTF-32, and reverse CID-to-Unicode tables for 100% zero-dependency CJK text rendering.
  3. Lazy `mmap` **system font resolver** (`.ttf` and `.ttc` collections on macOS and Linux) with `O(log N)` Format 4/12 cmap lookup, lazy OpenType GSUB `vert`/`vrt2` vertical substitution, CJK/Serif/Sans/Mono/Symbol/Dingbats role matching, and `cmap`-only Unicode fallback scanning.
  4. Exact **Standard-14** widths (including Arial / Times New Roman / Courier New aliases), AGL/Cyrillic/Symbol/Latin-Ext-A glyph name tables, vertical metrics (`Identity-V` / `W2`), synthetic diacritic composition, and 2-level glyph mask caching.
- **SSA-Compiled PostScript Type 4 Engine (AVX2 + ARM64 NEON)** (`src/psfn.hpp`, `src/psfn.cpp`):
  Stack-to-register compiler with algebraic simplification, `#pragma STDC FP_CONTRACT OFF` IEEE-754 reproducibility, unsigned 32-bit fused Feistel/Barrett-mod spans with pinned-register 4×-interleaved AVX2 and ARM64 NEON kernels, Brent cycle detection for iterative loops, and 64-ink function evaluation.
- **Rasterization, Compositing, Shadings & AcroForm** (`src/render.cpp`, `src/raster.cpp`, `src/comp.cpp`, `src/shading.cpp`, `src/simd.hpp`):
  - **Pure-CPU SIMD** (`src/simd.hpp`): AVX2 and ARM64 NEON kernels for Porter-Duff `source-over`, solid & glyph span compositing, PNG unfiltering, and sRGB quantization, plus zero-copy `writev` PPM output.
  - **macOS Apple Silicon concurrency**: `ThreadPool` spawns 4 MB-stack `pthread` workers with `QOS_CLASS_USER_INTERACTIVE`, 128-byte cache-line alignment on Apple Silicon, and per-job P-core/E-core wake control.
  - **Cropped transparency & clipping**: tight cropped `SoftMask`, `ClipState`, and `Surface` allocations eliminate 4K full-screen allocation spikes.
  - **High-accuracy rasterizers**: analytic scanline AA with continuous-X opposite-winding seam replay, L2-cached 16×64 cell-winding comb for dense tangles (`ovillo`), streaming zero-edge-buffer comb for multi-million-edge clips (`recorte_millones`), deferred 8×8 subpixel `MicroDashBatch` compositor (`guiones`), pointwise nonlinear Form DAG caching (`fractal`), 16×16 nested tiling supersampling (`babel`), ISO 32000-1 §10.7.4 subpixel upright image strip expansion, Shading Types 1–7 (with continued-fraction rational axis recovery for `oraculo` and reverse-order 64-bit occluded banded Type 5 mesh rendering for `malla`), and full **AcroForm / Annotation** isolation & appearance synthesis.

---

## Building & Usage

Supports **Linux (x86-64 / ARM64)** and **macOS (Apple Silicon ARM64)** with zero external dependencies and no package managers required.

### Dual-Compiler Workflow (`Makefile`)

```bash
# Optional: install FTLC isolated inside the project directory
FTLC_INSTALL=./.ftlc curl -fsSL https://ftlc.sh | bash

# Sub-second dev check (-Wall -Wextra -Wperf -Werror) and build via FTLC
make check
make dev

# Optimized LTO release builds for benchmarks (recommended)
make release-clang
make release-gcc

# Validate portable / non-AVX2 code paths (ARM64 simulation on x86-64)
make scalar-clang

# Sanitizer builds (ASan + UBSan via Clang, or UBSan via FTLC)
make asan
make ubsan

# FTLC optimization report (build/facts.json) and phase timings
make facts
```

### With CMake directly (Clang / GCC / Apple Clang C++23)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DORWINK_LTO=ON
cmake --build build --parallel
```

Build with AddressSanitizer + UndefinedBehaviorSanitizer:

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
├── CMakeLists.txt  # Portable C++23 build (macOS ARM64 / Linux x86-64, LTO, ASan+UBSan)
├── LICENSE         # MIT License
├── NOTICE          # Third-party attribution for embedded Adobe BSD-3 CMap tables
├── Makefile        # Dual-compiler targets: dev, check, release-clang, release-gcc, scalar-clang, asan, ubsan, facts
├── README.md
└── src/            # 35 zero-dependency C++23 source/header files
```

## License

Licensed under the [MIT License](LICENSE). All engine code is original and written from scratch from the ISO 32000-1 / ISO 32000-2 specification with zero external runtime dependencies. Embedded predefined CJK CMap data in `src/cmap_tables.cpp` is derived from Adobe's `cmap-resources` under the 3-Clause BSD License (see [`NOTICE`](NOTICE)).
