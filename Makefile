UNAME_M := $(shell uname -m)
UNAME_S := $(shell uname -s)

FTLC ?= $(shell if [ -x ./.ftlc/bin/ftlc ]; then echo ./.ftlc/bin/ftlc; elif command -v ftlc >/dev/null 2>&1; then command -v ftlc; else echo ""; fi)
CXX_DEV := $(if $(FTLC),$(FTLC),$(or $(CXX),c++))
CLANG ?= clang++
GCC ?= g++

TARGET ?= build/orwinkpdf
SRCS := $(wildcard src/*.cpp)
HDRS := $(wildcard src/*.hpp)

ifeq ($(UNAME_M),arm64)
  ARCH_FLAGS := $(if $(filter Darwin,$(UNAME_S)),-mcpu=apple-m1,-mcpu=native)
  PORTABLE_ARCH := -mcpu=apple-m1
else ifeq ($(UNAME_M),aarch64)
  ARCH_FLAGS := -mcpu=native
  PORTABLE_ARCH := -march=armv8-a
else
  ARCH_FLAGS := -march=native
  PORTABLE_ARCH := -march=haswell
endif

CXXFLAGS := -std=c++23 -O3 $(ARCH_FLAGS) -pthread
PORTABLE_FLAGS := -std=c++23 -O3 $(PORTABLE_ARCH) -pthread
WARN_FLAGS := -Wall -Wextra $(if $(FTLC),-Wperf -Wno-padding -Werror,)

.PHONY: all dev release-clang release-gcc scalar-clang portable check facts ubsan asan pgo clean

all: $(TARGET)

# Fast development build via FTLC (sub-second compile)
dev: $(TARGET)

$(TARGET): $(SRCS) $(HDRS) | build
	$(CXX_DEV) $(CXXFLAGS) -o $@ $(SRCS)

# Mature compiler optimized release builds for benchmarks (LTO + native arch)
release-clang: $(SRCS) $(HDRS) | build
	cmake -S . -B build/cmake-clang -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=$(CLANG) -DORWINK_LTO=ON
	cmake --build build/cmake-clang --parallel
	cp build/cmake-clang/orwinkpdf $(TARGET)

release-gcc: $(SRCS) $(HDRS) | build
	cmake -S . -B build/cmake-gcc -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=$(GCC) -DORWINK_LTO=ON
	cmake --build build/cmake-gcc --parallel
	cp build/cmake-gcc/orwinkpdf $(TARGET)

# Scalar (no AVX2/SSE4.1) build check to validate ARM64/portable code paths on x86-64
scalar-clang: $(SRCS) $(HDRS) | build
	cmake -S . -B build/cmake-scalar -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=$(CLANG) -DORWINK_NATIVE=OFF -DCMAKE_CXX_FLAGS="-mno-avx2 -mno-sse4.1"
	cmake --build build/cmake-scalar --parallel
	cp build/cmake-scalar/orwinkpdf build/orwinkpdf-scalar

portable: $(SRCS) $(HDRS) | build
	$(CXX_DEV) $(PORTABLE_FLAGS) -o build/orwinkpdf-portable $(SRCS)

check: $(SRCS) $(HDRS) | build
	$(CXX_DEV) $(CXXFLAGS) $(WARN_FLAGS) -fsyntax-only $(SRCS)

facts: $(SRCS) $(HDRS) | build
	@test -n "$(FTLC)" || (echo "FTLC required for make facts" && exit 1)
	$(FTLC) $(CXXFLAGS) --facts=build/facts.json --time -o $(TARGET) $(SRCS)

ubsan: $(SRCS) $(HDRS) | build
	$(CXX_DEV) -std=c++23 -O3 -g -fsanitize=undefined -pthread -o build/orwinkpdf-ubsan $(SRCS)

asan: $(SRCS) $(HDRS) | build
	cmake -S . -B build/cmake-asan -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_COMPILER=$(CLANG) -DORWINK_SANITIZE=ON
	cmake --build build/cmake-asan --parallel
	cp build/cmake-asan/orwinkpdf build/orwinkpdf-asan

pgo: $(SRCS) $(HDRS) | build
	@test -n "$(FTLC)" || (echo "FTLC required for make pgo" && exit 1)
	@test -n "$(TRAIN_CMD)" || (echo "Set TRAIN_CMD='...' with {exe}" && exit 1)
	$(FTLC) $(CXXFLAGS) --pgo-train="$(TRAIN_CMD)" -o $(TARGET) $(SRCS)

build:
	mkdir -p build

clean:
	rm -rf build
