# Decompilation harness for ec_fw.bin (ITE IT5570E 8051, Keil C51 banked)
PYTHON ?= python3
ORACLE ?= ec_fw.bin
GHIDRA_HEADLESS ?= /opt/ghidra/support/analyzeHeadless
PROJECT_DIR ?= $(CURDIR)
PROJECT_NAME ?= ec_clean
PROGRAM_NAME ?= ec_fw.bin

# SDCC 4.6.0 (active toolchain for syntax/compile checks of src/*.c)
SDCC ?= sdcc
SDCC_CFLAGS ?= -mmcs51 --model-large --std-c99 --opt-code-size -Iinclude
BUILD_DIR ?= build
SRC_C := $(wildcard src/*.c)
REL_OBJ := $(patsubst src/%.c,$(BUILD_DIR)/%.rel,$(SRC_C))

.PHONY: help check-oracle progress dirty export-asm compile-c check-syntax clean-build

help:
	@echo "Targets:"
	@echo "  compile-c     Compile src/*.c into $(BUILD_DIR)/*.rel with SDCC"
	@echo "  check-syntax  Alias for compile-c (SDCC syntax/type check of src/*.c)"
	@echo "  clean-build   Remove generated files in $(BUILD_DIR)/"
	@echo "  check-oracle  Verify ec_fw.bin SHA-256 and all function hashes"
	@echo "  progress      Show Tier 1-3 cleanliness and oracle matching progress"
	@echo "  dirty         Show top 10 dirtiest C files in src/ by Tier 3 %"
	@echo "  export-asm    Re-run scripts/ExportAsmSplits.java headless (-readOnly)"

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.rel: src/%.c | $(BUILD_DIR)
	$(SDCC) $(SDCC_CFLAGS) -c $< -o $@

compile-c: $(REL_OBJ)
	@if [ -z "$(SRC_C)" ]; then echo "No .c files in src/"; else echo "Compiled $(words $(REL_OBJ)) file(s) into $(BUILD_DIR)/"; fi

check-syntax: compile-c

clean-build:
	rm -rf $(BUILD_DIR)/*.asm $(BUILD_DIR)/*.lst $(BUILD_DIR)/*.rel $(BUILD_DIR)/*.rst $(BUILD_DIR)/*.sym

check-oracle:
	$(PYTHON) tools/verify.py --check-oracle

progress:
	$(PYTHON) tools/progress.py

dirty:
	$(PYTHON) tools/progress.py --dirty 10

export-asm:
	$(GHIDRA_HEADLESS) $(PROJECT_DIR) $(PROJECT_NAME) -process $(PROGRAM_NAME) -readOnly -noanalysis \
		-scriptPath $(CURDIR)/scripts -postScript ExportAsmSplits.java $(CURDIR)
