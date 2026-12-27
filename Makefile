UNAME_M := $(shell uname -m)
UNAME_S := $(shell uname -s)

FTLC ?= $(shell if [ -x ./.ftlc/bin/ftlc ]; then echo ./.ftlc/bin/ftlc; elif command -v ftlc >/dev/null 2>&1; then command -v ftlc; else echo ""; fi)
CXX_BIN := $(if $(FTLC),$(FTLC),$(or $(CXX),c++))

TARGET ?= build/orwinkpdf
SRCS := $(wildcard src/*.cpp)
HDRS := $(wildcard src/*.hpp)

ifeq ($(UNAME_M),arm64)
  ARCH_FLAGS := -mcpu=native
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
WARN_FLAGS := -Wall -Wextra $(if $(FTLC),-Wperf,)

.PHONY: all portable check facts ubsan asan pgo clean

all: $(TARGET)

$(TARGET): $(SRCS) $(HDRS) | build
	$(CXX_BIN) $(CXXFLAGS) -o $@ $(SRCS)

portable: $(SRCS) $(HDRS) | build
	$(CXX_BIN) $(PORTABLE_FLAGS) -o build/orwinkpdf-portable $(SRCS)

check: $(SRCS) $(HDRS) | build
	$(CXX_BIN) $(CXXFLAGS) $(WARN_FLAGS) -fsyntax-only $(SRCS)

facts: $(SRCS) $(HDRS) | build
	@test -n "$(FTLC)" || (echo "FTLC required for make facts" && exit 1)
	$(FTLC) $(CXXFLAGS) --facts=build/facts.json --time -o $(TARGET) $(SRCS)

ubsan: $(SRCS) $(HDRS) | build
	$(CXX_BIN) -std=c++23 -O3 -g -fsanitize=undefined -pthread -o build/orwinkpdf-ubsan $(SRCS)

asan: $(SRCS) $(HDRS) | build
	$(CXX_BIN) -std=c++23 -O2 -g -fno-omit-frame-pointer -fsanitize=address,undefined -pthread -o build/orwinkpdf-asan $(SRCS)

pgo: $(SRCS) $(HDRS) | build
	@test -n "$(FTLC)" || (echo "FTLC required for make pgo" && exit 1)
	@test -n "$(TRAIN_CMD)" || (echo "Set TRAIN_CMD='...' with {exe}" && exit 1)
	$(FTLC) $(CXXFLAGS) --pgo-train="$(TRAIN_CMD)" -o $(TARGET) $(SRCS)

build:
	mkdir -p build

clean:
	rm -rf build
