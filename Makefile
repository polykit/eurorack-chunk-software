# CHUNK - 4-voice WAV player for Eurorack
# https://polykit.rocks/chunk
# License: CC BY-NC-SA 4.0, see LICENSE.txt
#
# Makefile for the CHUNK firmware (Raspberry Pi Pico 2 / RP2350)
# Builds using CMake and outputs to build/ directory

# Firmware version, printed over USB serial at startup
VERSION := 1.0.0

BUILD_DIR := build
CMAKE := cmake
MAKE := make
UF2 := $(BUILD_DIR)/polykit_chunk_$(VERSION).uf2
# Mount point of the Pico 2 in BOOTSEL mode (shows up as a USB drive named RP2350)
UF2_MOUNT ?= /media/$(USER)/RP2350
PICOTOOL ?= picotool

# Default target
.PHONY: all
all: $(BUILD_DIR)/CMakeCache.txt
	@echo "Building project..."
	$(MAKE) -C $(BUILD_DIR)

# Configure CMake if needed
$(BUILD_DIR)/CMakeCache.txt: CMakeLists.txt Makefile
	@echo "Configuring CMake..."
	@mkdir -p $(BUILD_DIR)
	cd $(BUILD_DIR) && $(CMAKE) -DCHUNK_VERSION=$(VERSION) ..

# Build target (same as all)
.PHONY: build
build: all

# Clean build artifacts
.PHONY: clean
clean:
	@echo "Cleaning build directory..."
	rm -rf $(BUILD_DIR)

# Rebuild from scratch
.PHONY: rebuild
rebuild: clean all

# Update git submodules
.PHONY: submodules
submodules:
	@echo "Updating git submodules..."
	git submodule update --init --recursive

# Publish a GitHub release: clean build, tag v$(VERSION) on the current commit, push the tag and
# create the release with the UF2 attached (needs a clean working tree and the gh CLI)
.PHONY: release
release:
	@test -z "$$(git status --porcelain)" || { echo "Working tree not clean: commit your changes first"; exit 1; }
	@! git rev-parse -q --verify "refs/tags/v$(VERSION)" >/dev/null || { echo "Tag v$(VERSION) exists: bump VERSION in the Makefile"; exit 1; }
	$(MAKE) rebuild
	git tag -a v$(VERSION) -m "CHUNK firmware v$(VERSION)"
	git push origin v$(VERSION)
	gh release create v$(VERSION) $(UF2) --verify-tag --title "CHUNK firmware v$(VERSION)" --generate-notes

# Copy the firmware to a Pico 2 in BOOTSEL mode
.PHONY: upload
upload: all
	@test -d "$(UF2_MOUNT)" || { echo "$(UF2_MOUNT) not found: hold BOOTSEL while plugging in the Pico, or set UF2_MOUNT=..."; exit 1; }
	cp $(UF2) "$(UF2_MOUNT)/" && sync
	@echo "Uploaded, the Pico restarts with the new firmware."

# Flash with picotool (Pico in BOOTSEL mode, or running CHUNK firmware with USB serial)
.PHONY: upload-picotool
upload-picotool: all
	$(PICOTOOL) load -x -f $(UF2)

# Show help
.PHONY: help
help:
	@echo "Available targets:"
	@echo "  all        - Build the project (default)"
	@echo "  build      - Same as 'all'"
	@echo "  clean      - Remove build directory"
	@echo "  rebuild    - Clean and rebuild from scratch"
	@echo "  submodules - Update git submodules (init and recursive)"
	@echo "  release    - Clean build, tag v$(VERSION) and publish a GitHub release with the UF2"
	@echo "  upload     - Build and copy the UF2 to a Pico 2 in BOOTSEL mode (UF2_MOUNT=$(UF2_MOUNT))"
	@echo "  upload-picotool - Build and flash with picotool"
	@echo "  help       - Show this help message"
	@echo ""
	@echo "Build output goes to: $(BUILD_DIR)/"

