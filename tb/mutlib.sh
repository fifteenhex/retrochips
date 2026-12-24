# mutlib.sh - shared runner for the per-block mutation suites.
#
# Sourced by tb/mutants-<block>.sh, which sets
#
#     MUT_TOP   top module of the testbench build
#     MUT_TB    testbench source (tb/tb_<block>.cpp)
#     MUT_SRC   RTL sources, paths relative to rtl/
#     MUT_INC   include directories, relative to rtl/
#     MUT_TOP_PARAMS  optional -G overrides the testbench was built with
#
# and then calls `mutate NAME FILE PYTHON [FILE PYTHON ...]` once per
# defect. Each call copies the pristine rtl/ tree, applies the edit(s),
# builds the testbench against the edited tree and runs it. The
# testbench must FAIL. Three outcomes are reported:
#
#   caught     the testbench failed: the defect is covered
#   MISSED     the testbench passed with the defect in place
#   BROKEN     the edit matched nothing, or the result did not build;
#              either way nothing was tested, so it counts as a failure
#              of the suite and not as a catch
#
# Every testbench RUN is capped at MUT_FSIZE kilobytes of output
# (`ulimit -f`, default 20480): a defect that makes a testbench print
# forever would otherwise fill the disk this VM shares with every other
# job. A run killed by the cap has not passed, so it counts as caught;
# its log says SIGXFSZ. The BUILD is not capped: Verilator's precompiled
# headers for a large part are about 100 MB, and a capped build reports
# every mutant BROKEN.
#
# The edit is a Python snippet over the file's text in `s`. It must
# change `s`; an edit that leaves the text alone is BROKEN rather than
# silently testing the unmodified design.
#
# SPDX-License-Identifier: GPL-2.0-or-later

MUT_FSIZE=${MUT_FSIZE:-20480}
MUT_RC=0
MUT_N=0
MUT_CAUGHT=0
MUT_WORK=""

mut_init() {
    MUT_WORK=$(mktemp -d)
    cp -r rtl "$MUT_WORK/pristine"
    trap 'rm -rf "$MUT_WORK"' EXIT
    echo "mutants-$MUT_TOP"
}

mutate() {
    local name="$1"; shift
    MUT_N=$((MUT_N + 1))
    rm -rf "$MUT_WORK/rtl" "$MUT_WORK/obj"
    cp -r "$MUT_WORK/pristine" "$MUT_WORK/rtl"
    while [ $# -ge 2 ]; do
        if ! python3 -I -c '
import sys
p = sys.argv[1]
s = open(p).read()
orig = s
exec(sys.argv[2])
if s == orig:
    sys.exit("edit matched nothing")
open(p, "w").write(s)
' "$MUT_WORK/rtl/$1" "$2" 2>"$MUT_WORK/edit.log"; then
            printf '  BROKEN  %-50s %s\n' "$name" "$(tail -1 "$MUT_WORK/edit.log")"
            MUT_RC=1
            return
        fi
        shift 2
    done
    local srcs="" incs="" f
    for f in $MUT_SRC; do
        case "$f" in /*) srcs="$srcs $f" ;; *) srcs="$srcs $MUT_WORK/rtl/$f" ;; esac
    done
    for f in $MUT_INC; do incs="$incs -I$MUT_WORK/rtl/$f"; done
    if ! (verilator --cc --exe --build -j ${MUT_JOBS:-0} -O1 --x-assign fast --x-initial fast \
            $incs -Mdir "$MUT_WORK/obj" --top-module "$MUT_TOP" ${MUT_TOP_PARAMS:-} \
            "$MUT_WORK/rtl/retrochips.vlt" $srcs "$PWD/$MUT_TB" \
            >"$MUT_WORK/build.log" 2>&1); then
        printf '  BROKEN  %-50s did not build\n' "$name"
        MUT_RC=1
        return
    fi
    # a testbench that hangs under a defect has not passed: ten minutes
    if (ulimit -f "$MUT_FSIZE"; timeout 600 "$MUT_WORK/obj/V$MUT_TOP" >"$MUT_WORK/run.log" 2>&1); then
        printf '  MISSED  %-50s testbench passed\n' "$name"
        MUT_RC=1
    else
        printf '  caught  %-50s\n' "$name"
        MUT_CAUGHT=$((MUT_CAUGHT + 1))
    fi
}

mut_done() {
    if [ $MUT_RC -eq 0 ]; then
        echo "mutants-$MUT_TOP: $MUT_CAUGHT of $MUT_N caught"
    else
        echo "mutants-$MUT_TOP: $MUT_CAUGHT of $MUT_N caught -- SUITE FAILED"
    fi
    exit $MUT_RC
}
