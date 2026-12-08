# nanoemu - Arduino Nano / Mega / ATtiny2313 emulator with a terminal debugger (C++11; UI: Graphicx).
#
#   make            nanoemu (and build/lib/libgraphicx.a from the Graphicx sources); first fetches /
#                   updates the submodules (recursively): make UPDATE=0 leaves them alone
#   make test       build and run tests/test_nanoemu (offscreen UI tests included)
#   make examples   rebuild the example firmware (needs arduino-cli with the arduino:avr core)
#   make logos      regenerate logos/ from tools/logo.cpp
#   make clean
#
# Variables: GRAPHICX=path (default external/Graphicx, the submodule), UPDATE=0 (no submodule
# update), CXX=..., CXXFLAGS=... (e.g. sanitizers:
# make clean && CXXFLAGS="-O1 -g -fsanitize=address,undefined" make test).

# Submodules: `make` fetches / updates them (recursively) first; `make UPDATE=0` leaves them alone.
UPDATE ?= 1
ifeq ($(UPDATE),1)
ifneq ($(wildcard .git),)
SUBMODULES_UPDATED := $(shell git submodule sync --recursive >/dev/null 2>&1; git submodule update --init --recursive >/dev/null 2>&1 || echo "warning: git submodule update failed (offline?); building with the submodules as they are; UPDATE=0 skips this" >&2)
endif
endif

CXX      ?= c++
GRAPHICX ?= external/Graphicx
CXXFLAGS ?= -O2 -Wall -Wextra -Wno-unused-parameter
# Always added, even when CXXFLAGS is given on the command line (make CXXFLAGS="-O2 -Werror").
NANO_FLAGS = -std=c++11 -MMD -MP -I$(GRAPHICX)/include -isystem $(GRAPHICX)/third_party

ifeq ($(shell uname),Darwin)
LIBS =
else
LIBS = -lutil
endif

ifeq ($(wildcard $(GRAPHICX)/include/graphicx/charts.h),)
  $(error Graphicx not found at $(GRAPHICX): run "git submodule update --init --recursive" (or set GRAPHICX=path))
endif

GFX_SRCS := $(wildcard $(GRAPHICX)/src/*.cpp)
GFX_OBJS := $(patsubst $(GRAPHICX)/src/%.cpp,build/gfx/%.o,$(GFX_SRCS))
LIB_GFX  := build/lib/libgraphicx.a
HEADERS  := $(wildcard src/*.h)

.PHONY: all test examples clean

all: nanoemu

build/gfx/%.o: $(GRAPHICX)/src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -c $< -o $@

$(LIB_GFX): $(GFX_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	ar rcs $@ $^

nanoemu: nanoemu.cpp $(HEADERS) $(LIB_GFX)
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -o $@ nanoemu.cpp $(LIB_GFX) $(LIBS)

bin/test_nanoemu: tests/test_nanoemu.cpp $(HEADERS) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -o $@ tests/test_nanoemu.cpp $(LIB_GFX) $(LIBS)

test: bin/test_nanoemu
	./bin/test_nanoemu

# Rebuild the example firmware (needs arduino-cli with the arduino:avr core)
examples:
	./examples/build.sh

# Regenerate the logo set in logos/ (SVG + RGBA PNG + ASCII/ANSI) from tools/logo.cpp
.PHONY: logos
bin/logo: tools/logo.cpp $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -I$(GRAPHICX)/src -o $@ tools/logo.cpp $(LIB_GFX) $(LIBS)

logos: bin/logo
	@mkdir -p logos
	./bin/logo logos

clean:
	rm -rf nanoemu bin build

-include $(GFX_OBJS:.o=.d)
