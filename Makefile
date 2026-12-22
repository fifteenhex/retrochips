# retrochips - SystemVerilog recreations of catalogue chips used across
# many retro machines.
#
#   make check      lint, then every testbench
#   make lint       verilator -Wall over every block and pad layer
#   make mutants    put known defects back; each must fail its testbench
#   make area       yosys cell and flop counts per block
#   make pins       re-run every pin-table extraction (needs the documents)
#   make clean
#
# ADDING A BLOCK: in rtl/<part>/block.mk, append it to BLOCKS and set
# SRC_<block>; set TOP_<block> when the top module is not called <block>,
# and PARAMS_<block> for -G overrides. tb/tb_<block>.cpp and
# tb/mutants-<block>.sh are found by name. Variables are := (immediate),
# so define a SRC_ list before any other list that uses it; fragments are
# read in directory-name order.
#
# FILE LISTS FOR CONSUMERS: `make srclist B=<block>` prints the sources
# of a block relative to this directory, so a machine repo can take them
# from here instead of copying the list.
#
# SPDX-License-Identifier: GPL-2.0-or-later

VERILATOR ?= verilator
YOSYS     ?= yosys

VFLAGS := --cc --exe --build -j 0 -O2 --x-assign fast --x-initial fast
VINC   := $(addprefix -I,$(wildcard rtl/*/))
VLT    := rtl/retrochips.vlt
COMMON := rtl/common/rc_sync.sv

# ---- blocks -------------------------------------------------------------
#
# Each part's directory has a `block.mk` that appends to these lists, so
# adding a part touches no shared file:
#
#   BLOCKS     simulated: tb/tb_<block>.cpp is built against SRC_<block>
#   PINS       pad layers: linted only (a tristate cannot be simulated
#              honestly)
#   LINT_ONLY  linted alone, tested through a block that contains them
#   AREA_ONLY  measured by `make area` as well as the BLOCKS

BLOCKS    :=
PINS      :=
LINT_ONLY :=
AREA_ONLY :=
include $(sort $(wildcard rtl/*/block.mk))

LINT_TOPS := $(BLOCKS) $(LINT_ONLY) $(PINS)

# ---- targets ------------------------------------------------------------

CHECKS    := $(addprefix check-,$(BLOCKS))
MUT_NAMES := $(patsubst tb/mutants-%.sh,%,$(wildcard tb/mutants-*.sh))
MUTANTS   := $(addprefix mutants-,$(MUT_NAMES))

# Static pattern rules: GNU make does not apply implicit pattern rules
# to targets listed in .PHONY, so a plain `check-%:` would be skipped.
.PHONY: all check lint mutants area clean pins srclist $(CHECKS) $(MUTANTS)

all: check

check: lint $(CHECKS)
	@echo "retrochips: all checks passed"

lint:
	@set -e; for t in $(LINT_TOPS); do \
		$(MAKE) -s lint-one T=$$t; done
	@echo "lint: clean"

lint-one:
	@$(VERILATOR) --lint-only -Wall $(VINC) --top-module $(or $(TOP_$(T)),$(T)) \
		$(PARAMS_$(T)) $(VLT) $(SRC_$(T)) > /dev/null

# A testbench log is capped (ulimit -f, kilobytes) like a mutant's.
$(CHECKS): check-%:
	@rm -rf obj/$* && mkdir -p obj
	@$(VERILATOR) $(VFLAGS) $(VINC) -Mdir obj/$* \
		--top-module $(or $(TOP_$*),$*) $(PARAMS_$*) \
		$(VLT) $(SRC_$*) tb/tb_$*.cpp > /dev/null
	@(ulimit -f 20480; ./obj/$*/V$(or $(TOP_$*),$*) > obj/$*.log) || { tail -50 obj/$*.log; exit 1; }
	@tail -1 obj/$*.log
	@rm -rf obj/$*

mutants: $(MUTANTS)

$(MUTANTS): mutants-%:
	@./tb/mutants-$*.sh

# Generic synthesis: cell counts, not LUTs for a particular part.
area:
	@for b in $(BLOCKS) $(AREA_ONLY); do \
		printf '%-18s' "$$b"; \
		$(MAKE) -s area-one B=$$b; done

area-one:
	@$(YOSYS) -p "read_verilog -sv $(SRC_$(B)); \
		$(if $(PARAMS_$(B)),chparam $(subst -G,-set ,$(subst =, ,$(PARAMS_$(B)))) $(or $(AREA_TOP_$(B)),$(TOP_$(B)),$(B));) \
		synth -flatten -top $(or $(AREA_TOP_$(B)),$(TOP_$(B)),$(B)); stat" 2>&1 | \
	awk '/Printing statistics/{c=0; f=0; s=0} \
	     /^ +[0-9]+ +cells$$/{c=$$1} /\$$scopeinfo/{s=$$1} \
	     /\$$_S?DFF/{f+=$$1} END{printf "%6d cells %5d flops\n", c-s, f}'

srclist:
	@echo $(SRC_$(B))

pins:
	@./tools/pins.sh

clean:
	rm -rf obj
