# Decompilation harness for ec_fw.bin (ITE IT5570E 8051, Keil C51 banked)
PYTHON ?= python3
ORACLE ?= ec_fw.bin
GHIDRA_HEADLESS ?= /opt/ghidra/support/analyzeHeadless
PROJECT_DIR ?= $(CURDIR)
PROJECT_NAME ?= ec_clean
PROGRAM_NAME ?= ec_fw.bin

# SDCC 4.6.0 (active toolchain for compile & banked IT5570 linking)
SDCC ?= sdcc
SDAS ?= sdas8051
SDCC_CFLAGS ?= -mmcs51 --model-large --stack-auto --norestartseqatomics --std-c99 --opt-code-size -DEC_BANKED_BUILD=1 -Iinclude
SDAS_FLAGS ?= -plosgff
BUILD_DIR ?= build
SRC_C := $(wildcard src/*.c)
REL_OBJ := $(patsubst src/%.c,$(BUILD_DIR)/%.rel,$(SRC_C))
ASM_OBJ := $(BUILD_DIR)/ite_bank.rel
IHX_OUT := $(BUILD_DIR)/ec_fw_sdcc.ihx
BIN_OUT := $(BUILD_DIR)/ec_fw_sdcc.bin

# 4-bank IT5570 partition (COMMON = 0x0070..0x7FFF; BANK0/1/2 = P1[2:0] 1/2/3)
BANK0_MODS := smbus_i2c pd greenpak
BANK1_MODS := gpio kbc_hid host_cmd
BANK2_MODS := pmic fan_thermal flash_smfi battery adc_sensors

# Keep ec_main.rel first (IVT at 0x0000) and flash_smfi.rel first in BANK2
# (so flash_smfi.rel starts at 0x38000, 1 KiB-aligned for .bndry 0x0400 SCAR0 pages).
LINK_ORDER := $(BUILD_DIR)/ec_main.rel \
	$(BUILD_DIR)/flash_smfi.rel \
	$(filter-out $(BUILD_DIR)/ec_main.rel $(BUILD_DIR)/flash_smfi.rel,$(REL_OBJ)) \
	$(ASM_OBJ)

# Linker flags:
#   - XRAM at 0x8A00..0x8DFF (1 KiB stock-verified unused window inside the
#     6 KiB 0x8000..0x97FF IT5570E SRAM; avoids unverified 0x0200..0x0FFF /
#     SCAR0, MMIO 0x1000..0x2FFF, g_pd_fw_rx_buf 0x8900, and g_pd_tx_buf 0x8E00)
#   - HOME stays at 0x0000 (__interrupt_vect only, 0x0000..0x002D)
#   - ITEHDR is ABS at 0x0040..0x006F (from src/ite_bank.asm)
#   - GSINIT0..GSFINAL start after HOME/ITEHDR; BANK0/1/2 map to P1[2:0] = 1/2/3
SDCC_LDFLAGS ?= -mmcs51 --model-large --stack-auto \
	--xram-loc 0x8a00 --xram-size 0x0400 \
	-Wl-r \
	-Wl-bGSINIT0=0x0070 \
	-Wl-bBANK0=0x18000 \
	-Wl-bBANK1=0x28000 \
	-Wl-bBANK2=0x38000

.PHONY: help check-oracle check-stack test-sim progress dirty export-asm compile-c link check-syntax clean-build

help:
	@echo "Targets:"
	@echo "  compile-c     Compile src/*.c into $(BUILD_DIR)/*.rel with SDCC"
	@echo "  link          Assemble ite_bank.asm, link 4-bank IHX, and pack $(BIN_OUT)"
	@echo "  check-syntax  Alias for compile-c (SDCC syntax/type check of src/*.c)"
	@echo "  clean-build   Remove generated files in $(BUILD_DIR)/"
	@echo "  check-stack   Run static stack analyzer and enforce >= 32B SSEG margin"
	@echo "  test-sim      Run headless ucsim_51 boot smoke test and SDCC unit tests"
	@echo "  check-oracle  Verify ec_fw.bin SHA-256 and all function hashes"
	@echo "  progress      Show Tier 1-3 cleanliness and oracle matching progress"
	@echo "  dirty         Show top 10 dirtiest C files in src/ by Tier 3 %"
	@echo "  export-asm    Re-run scripts/ExportAsmSplits.java headless (-readOnly)"

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Per-bank --codeseg / --constseg assignment (COMMON modules use default CSEG/CONST)
$(patsubst %,$(BUILD_DIR)/%.rel,$(BANK0_MODS)): CODESEG_FLAG := --codeseg BANK0 --constseg BANK0
$(patsubst %,$(BUILD_DIR)/%.rel,$(BANK1_MODS)): CODESEG_FLAG := --codeseg BANK1 --constseg BANK1
$(patsubst %,$(BUILD_DIR)/%.rel,$(BANK2_MODS)): CODESEG_FLAG := --codeseg BANK2 --constseg BANK2

$(BUILD_DIR)/%.rel: src/%.c | $(BUILD_DIR)
	$(SDCC) $(SDCC_CFLAGS) $(CODESEG_FLAG) -c $< -o $@

$(ASM_OBJ): src/ite_bank.asm | $(BUILD_DIR)
	$(SDAS) $(SDAS_FLAGS) -o $@ $<

compile-c: $(REL_OBJ)
	@if [ -z "$(SRC_C)" ]; then echo "No .c files in src/"; else echo "Compiled $(words $(REL_OBJ)) file(s) into $(BUILD_DIR)/"; fi

link: $(REL_OBJ) $(ASM_OBJ)
	$(SDCC) $(SDCC_LDFLAGS) $(LINK_ORDER) -o $(IHX_OUT)
	$(PYTHON) tools/ihx2ecbin.py $(IHX_OUT) $(BIN_OUT) $(ORACLE)

check-syntax: compile-c

clean-build:
	rm -rf $(BUILD_DIR)/*.asm $(BUILD_DIR)/*.lst $(BUILD_DIR)/*.rel $(BUILD_DIR)/*.rst $(BUILD_DIR)/*.sym \
		$(BUILD_DIR)/*.ihx $(BUILD_DIR)/*.map $(BUILD_DIR)/*.mem $(BUILD_DIR)/*.lk $(BUILD_DIR)/*.bin \
		$(BUILD_DIR)/sim_tests

check-stack:
	$(PYTHON) tools/stack_audit.py

test-sim:
	$(PYTHON) tools/sim_test.py

check-oracle:
	$(PYTHON) tools/verify.py --check-oracle

progress:
	$(PYTHON) tools/progress.py

dirty:
	$(PYTHON) tools/progress.py --dirty 10

export-asm:
	$(GHIDRA_HEADLESS) $(PROJECT_DIR) $(PROJECT_NAME) -process $(PROGRAM_NAME) -readOnly -noanalysis \
		-scriptPath $(CURDIR)/scripts -postScript ExportAsmSplits.java $(CURDIR)
