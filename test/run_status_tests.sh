#!/bin/bash

# Test --status: decode the Master's reset trace from some way in, with the state
# that the whole trace shows there. All of the rest must come out the same.

DECODE=../decode6502
DATA=master/reset.tmp
OPTIONS="--machine=master --phi2= --rdy= --sync= --rnw= --rst= --mem=FFF -a -h -i -s -r -Y"

gunzip < master/reset.bin.gz > ${DATA}
${DECODE} ${OPTIONS} ${DATA} | sed -n '/RESET/,$p' > master/status_full.tmp
tail -n +2 master/status_full.tmp | grep -E '^[0-9A-F]{8} : ' > master/status_ref.tmp

fails=0
total=$(wc -l < master/status_ref.tmp)
for n in 100 1000 5000 $((total / 4)) $((total / 2)) $((total * 3 / 4))
do
    before=$(sed -n "${n}p" master/status_ref.tmp)
    first=$(sed -n "$((n + 1))p" master/status_ref.tmp)
    count=${first%% *}
    # The last writes to the paging registers before that
    writes=$(sed "/^${count} /,\$d" master/status_full.tmp)
    romsel=$(grep -E 'Wr: .*FE30 = ' <<< "${writes}" | tail -1 | sed 's/.*= \(..\).*/\1/')
    acccon=$(grep -E 'Wr: .*FE34 = ' <<< "${writes}" | tail -1 | sed 's/.*= \(..\).*/\1/')
    {
        echo "# Other lines are ignored"
        echo "start_sample = $((16#${count} - 1))"
        echo "start_pc = $(sed -E 's/^[^:]*: *(.:)? *([0-9A-F]{4}) .*/\2/' <<< "${first}")"
        for reg in A X Y SP
        do
            value=$(sed -E "s/.* ${reg}=(..).*/\1/" <<< "${before}")
            name=$(tr 'AXY' 'axy' <<< "${reg/SP/s}")
            echo "start_${name} = ${value/\?\?/unknown}"
        done
        flags=""
        for flag in N V D I Z C
        do
            case $(sed -E "s/.* ${flag}=(.).*/\1/" <<< "${before}") in
                1) flags+=${flag} ;;
                0) flags+=$(tr 'NVDIZC' 'nvdizc' <<< ${flag}) ;;
                *) flags+="?" ;;
            esac
        done
        echo "start_flags = ${flags}"
        echo "start_romsel = ${romsel:-unknown}"
        echo "start_acccon = ${acccon:-unknown}"
    } > master/status.tmp
    tail -n +$((n + 1)) master/status_ref.tmp > master/status_want.tmp
    # The trace doesn't show the phase, so one of the two must be right. Use a pipe for one.
    result=FAIL
    for phase in 0 1
    do
        echo "start_phase = ${phase}" >> master/status.tmp
        if [ ${phase} == 0 ]; then
            ${DECODE} ${OPTIONS} --status=master/status.tmp ${DATA}
        else
            cat ${DATA} | ${DECODE} ${OPTIONS} --status=master/status.tmp
        fi | grep -E '^[0-9A-F]{8} : ' | cmp -s - master/status_want.tmp && result=PASS
    done
    echo "${result}: from instruction $((n + 1)), sample $((16#${count} - 1))"
    [ ${result} == PASS ] || fails=1
done

# A recording of 500 cycles from the middle of a program, with the state that was recorded
# with it. All of it must be right, from the first instruction.
gunzip < master/short.bin.gz > master/status_short.tmp
if ${DECODE} --byte --machine=master -a -h -i -s -r -Y --status=master/short.status master/status_short.tmp | cmp -s - master/short.lst; then
    echo "PASS: 500 cycle recording"
else
    echo "FAIL: 500 cycle recording"
    fails=1
fi

# What it must refuse
for bad in "start_a = 100" "start_pc = xyz" "start_flags = NQ" "start_phase = 2" "pc = 1234"
do
    echo "${bad}" > master/status.tmp
    if ${DECODE} ${OPTIONS} --status=master/status.tmp ${DATA} > /dev/null 2>&1; then
        echo "FAIL: accepted ${bad}"
        fails=1
    fi
done
rm -f master/status*.tmp
exit ${fails}
