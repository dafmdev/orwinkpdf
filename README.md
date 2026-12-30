# OrwinkPDF

A zero-dependency PDF 1.7 / 2.0 rendering engine written from scratch in pure **C++23** (C++ standard library and POSIX only), targeting **100% pure CPU** execution on both **x86-64 (AVX2)** and **Apple Silicon / ARM64 (NEON)**.

Uses a **dual-compiler workflow**: **FTLC `0.5.3`** for sub-second development iteration and strict `-Werror -Wperf` checks (`~0.43 s` full rebuild), paired with **Clang 21 / GCC 15 (`-O3 -flto`)** via CMake for maximum runtime performance on benchmarks.

Engineered for visual fidelity, resilience against hostile PDFs, speed on pathological workloads, and low memory usage on the [pdf-arena](https://pdf-arena.com/) benchmark.

---

## Verified `pdf-arena` v0.2.0 Benchmark Results (official seed `4242`, `1008 px`)

Built with **Clang 21.1.8 (`-O3 -flto`)** via `make release-clang`:

| Category | OrwinkPDF v0.2.0 | Status |
| :--- | :---: | :---: |
| **Conformance** | **124 / 124** (`100.0%`) | 100% |
| **Everyday pages** | **400 / 400** (`100.0%`, `15 s` total) | 100% |
| **Stability (hostile corpus)** | **211 / 211** (`100.0%`) | 0 crashes, 0 hangs, 0 OOM |
| **Fuzzing** | **150 / 150** (`100.0%`) | 0 crashes, 0 hangs |
| **ASan + UBSan (`-fsanitize=address,undefined`)** | **0 errors, 0 leaks, 0 UB** (conformance + monsters + hostile) | Clean |
| **Interactivity — scroll (12 pages)** | **3 ms/page** (`inter = 0.32`) | OK |
| **Interactivity — cold jump** | **14 ms** (median) | OK |
| **Interactivity — 4K zoom (4032×4032)** | **101 ms** (`dif = 0.67`) | OK |
| **Interactivity — giant page (`abismo`)** | **2,211 ms** (`testigo_abismo = OK`) | OK |
| **Monsters (16 views)** | **16 / 16 `ok`** (`testigos_fallados = []`) | 100% |

### Monster Breakdown (`lado_ronda = 1008`, Clang 21 LTO)

| View | Wall Time | Status |
| :--- | ---: | :---: |
| `fractal` | **0.44 s** | `ok` |
| `gigapixel` (6.44 GB RGB) | **10.72 s** | `ok` |
| `abismo` | **2.24 s** | `ok` |
| `malla` (3000×3000 Type 5 lattice) | **0.75 s** | `ok` |
| `infinito:portada` (1M pages) | **0.44 s** | `ok` |
| `infinito:aleatoria` | **1.49 s** | `ok` |
| `infinito:honda` | **1.05 s** | `ok` |
| `babel:portada` | **0.25 s** | `ok` |
| `babel:zoom` (10²⁰× zoom) | **0.34 s** | `ok` |
| `oraculo` | **0.52 s** | `ok` |
| `firmamento` | **0.34 s** | `ok` |
| `enigma` | **1.43 s** | `ok` |
| `guiones` | **0.19 s** | `ok` |
| `ovillo` | **1.32 s** | `ok` |
| `cebolla` | **0.75 s** | `ok` |
| `helipuerto` | **2.97 s** | `ok` |

---

## Compile-Time Comparison (`FTLC 0.5.3` vs `Clang 21` vs `GCC 15`)

Clean full rebuild of all 18 translation units (~28k LOC of C++23) on an idle 16-thread Linux x86-64 workstation:

| Compiler & Configuration | Wall Time (`real`) | CPU Time (`user + sys`) | Binary Size |
| :--- | ---: | ---: | ---: |
| **FTLC 0.5.3** (`-O3`, single invocation) | **0.43 s** | 1.73 s | 1.6 MB |
| **Clang 21.1.8** (`-O3`, CMake `-j16`) | 12.01 s | 96.24 s | 1.6 MB |
| **Clang 21.1.8** (`-O3 -flto`, CMake `-j16`) | 13.10 s | 98.07 s | 1.6 MB |
| **GCC 15.2.0** (`-O3`, CMake `-j16`) | 16.18 s | 106.93 s | 1.8 MB |
| **GCC 15.2.0** (`-O3 -flto`, CMake `-j16`) | 13.13 s | 117.94 s | 1.7 MB |

FTLC compiles the entire codebase **~28×–37× faster** than Clang/GCC, enabling instant syntax, warning, and `-Wperf` checks during development while Clang/GCC `-O3 -flto` builds the peak-performance benchmark binary.

---

## Architecture & Key Techniques (`src/`, 33 files, ~28k LOC)

- **PDF Parser, Flat XRef, Incremental Trailers & Repair** (`src/pdf.hpp`, `src/pdf.cpp`):
  Supports classic XRef tables, XRef Streams, Object Streams (`/ObjStm`), incremental `/Prev` trailer backfill, malformed-file XRef & ObjStm repair scanning, linearized PDFs, and an `O(1)` flat object table (`xref_vec_`) with parallel compact page-tree indexing for million-page documents.
- **Parallel DEFLATE & Pure-CPU Image Codecs** (`src/pinflate.cpp`, `src/filters.cpp`, `src/codec_*.cpp`):
  - **Speculative Parallel DEFLATE** (`src/pinflate.cpp`): discovers dynamic Huffman block boundaries in parallel across threads, decodes with symbolic back-reference prefixes, and stitches exact sliding-window output with zero-init `ByteVec` buffers and automatic serial `InflateStream` fallback.
  - **From-scratch codecs**: Flate, LZW, ASCII85, ASCIIHex, RunLength, TIFF/PNG predictors (SSE4.1/AVX2 + ARM64 NEON), JPEG (baseline/progressive/CMYK/YCCK + 8× DC downsampling), CCITT Group 3/4, full **JBIG2** (generic, refinement, symbol dictionary, halftone, Huffman/MQ, globals), full **JPEG 2000 / JP2** (EBCOT Tier-1/Tier-2, 5/3 & 9/7 IDWT, RCT/ICT, ROI, POC, `pclr`/`cmap`/`cdef`/`sYCC`), and RC4 / AES-128 / AES-256 encryption (V1–V5, R2–R6).
- **Color Management** (`src/color.hpp`, `src/color.cpp`):
  - Full **ICC v2 / v4** profile engine supporting matrix-TRC (`rXYZ`/`gXYZ`/`bXYZ` + `curv`/`para` TRC), `kTRC` grayscale, `mft1`/`mft2`/`mAB` CLUT (`A2B0`/`A2B1`/`A2B2`) with XYZ/Lab PCS and `/Range` normalization, plus near-sRGB fast-path detection.
  - Perceptual **US Web Coated (SWOP) v2** 16-corner Neugebauer CMYK-to-sRGB transform, plus CalGray, CalRGB, CIE Lab (Bradford chromatic adaptation), Separation, DeviceN, Indexed, and Pattern color spaces.
- **4-Tier Font & System-Font Engine** (`src/font.hpp`, `src/font.cpp`, `src/font_tables.cpp`, `src/sysfont.hpp`, `src/sysfont.cpp`):
  1. Embedded **TrueType** (`glyf` + composite + `post` 2.0 + symbolic/MacRoman/Unicode cmaps), **CFF / Type 1C** (including CID `FDArray` per-FD `FontMatrix`, `hflex`/`flex`/`hflex1`/`flex1`, and `seac`), **Type 1** (PFB/eexec + built-in `/Encoding` + `seac`), and **Type 3** fonts.
  2. Lazy `mmap` **system font resolver** (`.ttf` and `.ttc` collections on macOS and Linux) with CJK/Serif/Sans/Mono/Symbol/Dingbats role matching and `cmap`-only Unicode fallback scanning.
  3. Exact **Standard-14** widths (including Arial / Times New Roman / Courier New aliases), AGL/Cyrillic/Symbol/Latin-Ext-A glyph name tables, and vertical metrics (`Identity-V` / `W2`).
  4. Synthetic diacritic composition and built-in vector fallback outlines.
- **SSA-Compiled PostScript Type 4 Engine (AVX2 + Portable ARM64 NEON)** (`src/psfn.hpp`, `src/psfn.cpp`):
  Stack-to-register compiler with algebraic simplification, unsigned 32-bit fused Feistel/Barrett-mod spans, Brent cycle detection for iterative loops, 4-wide `double` / 8-wide `u32` AVX2 kernels, and a portable auto-vectorized columnar backend for ARM64 NEON.
- **Rasterization, Compositing, Shadings & AcroForm** (`src/render.cpp`, `src/raster.cpp`, `src/comp.cpp`, `src/shading.cpp`, `src/simd.hpp`):
  - **Pure-CPU SIMD** (`src/simd.hpp`): AVX2 and ARM64 NEON kernels for Porter-Duff `source-over`, solid span compositing, PNG unfiltering, and sRGB quantization.
  - **macOS Apple Silicon concurrency**: `ThreadPool` spawns 4 MB-stack `pthread` workers with `QOS_CLASS_USER_INTERACTIVE` and per-job P-core/E-core wake control.
  - **Double-buffered gigapixel streaming**: parallel DEFLATE + page-aligned `madvise(MADV_DONTNEED)` + exact fractional area-weighted box filter.
  - **Bitmask 2×2 subpixel 8×8-tile monotone clip lattice**, idempotent clip-path hash caching, compact CSR band rasterizer for >8k-edge paths, exact 4×-AA direct scanline single-segment and hairline strokers, non-conflating `MicroDashBatch`, Form/Pattern mipmap pyramids, full Transparency Groups (isolated & knockout) + Soft Masks + all 16 blend modes, Shading Types 1–7 (with reverse-order 64-bit occluded banded Type 5 mesh rendering), and **AcroForm / Annotation** appearance synthesis (widgets, multiline text, checkboxes/radios, highlights, stamps, ink).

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
├── Makefile        # Dual-compiler targets: dev, check, release-clang, release-gcc, scalar-clang, asan, ubsan, facts
├── README.md
└── src/            # 33 zero-dependency C++23 source/header files
```

## License

Licensed under the [MIT License](LICENSE). All source code is original and written from scratch from the ISO 32000-1 / ISO 32000-2 specification with zero third-party libraries or external code.
