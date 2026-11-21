#!/bin/bash

TEST_NAME=""

show_help() {
    cat << EOF
Usage: ${0##*/} [-h] [-l] [-t TEST_NAME]

Options:
    -h, --help              Show this help message and exit
    -l, --list              List available tests
    -t, --test TEST_NAME    Run test

Examples:
    ./${0##*/}              runs all the tests
    ./${0##*/} -t keyboard  run only keyboard test
EOF
}

list_tests() {
    cat tests/list.txt
}

run_test() {
    local test_name=$1 test_dir="tests/$1"
    local test_script="$test_dir/run.sh" result_file="$test_dir/result"
    local result_outs_dir="$test_dir/result.outs" exit_code expected_result

    if [[ ! $test_name =~ ^[[:alnum:]_][[:alnum:]_.+-]*$ ]]; then
        echo "Error: invalid test name '$test_name'" >&2
        return 1
    fi

    if [[ ! -x "$test_script" ]]; then
        echo "$test_name [Failed] ($test_script is not executable or missing)"
        return 1
    fi

    # Check if result.outs directory exists and contains at least out.1
    if [[ ! -d "$result_outs_dir" || ! -f "$result_outs_dir/out.1" ]]; then
        echo "$test_name [Failed] ($result_outs_dir/out.1 is missing)"
        return 1
    fi

    if ! wait_udc; then
        echo -e "$test_name \e[31m[Failed]\e[0m (dummy_udc.0 is busy or missing)"
        return 1
    fi
    echo "Running test: $test_name"
    # Never compare a file left by an earlier invocation.
    rm -f -- "$result_file" || return 1
    timeout 60 "$test_script"
    exit_code=$?

    if [[ $exit_code -eq 70 ]]; then
        echo -e "$test_name \e[36m[Skip]\e[0m"
        return 0
    fi
    if [[ $exit_code -eq 124 ]]; then
        echo -e "$test_name \e[31m[Timeout]\e[0m"
        return 1
    fi
    if [[ $exit_code -ne 0 ]]; then
        echo -e "$test_name \e[31m[Failed]\e[0m (exit $exit_code)"
        [[ ! -f "$result_file" ]] || cat "$result_file"
        return 1
    fi
    if [[ ! -f "$result_file" ]]; then
        echo -e "$test_name \e[31m[Failed]\e[0m (No result file)"
        return 1
    fi

    # Do not let an extra fixture turn a reported serial error into a pass.
    if [[ $test_name == serial-* ]] && grep -q '^\[TEST\] ERR:' "$result_file"; then
        echo -e "$test_name \e[31m[Failed]\e[0m"
        grep '^\[TEST\] ERR:' "$result_file"
        return 1
    fi

    for expected_result in "$result_outs_dir"/out.*; do
        if diff -q "$result_file" "$expected_result" &>/dev/null; then
            echo -e "$test_name \e[32m[Ok]\e[0m"
            return 0
        fi
    done
    echo -e "$test_name \e[31m[Failed]\e[0m"
    diff "$result_outs_dir/out.1" "$result_file"
    return 1
}

cd -- "$(dirname "$(readlink -e "$0")")" || exit 1

while [[ $# -gt 0 ]]; do
    case $1 in
    -h|--help)
        show_help
        exit 0
        ;;
    -l|--list)
        list_tests
        exit 0
        ;;
    -t|--test)
        if [[ -z ${2:-} || $2 == -* ]]; then
            echo "Error: Option $1 requires an argument" >&2
            show_help
            exit 1
        fi
        TEST_NAME="$2"
        shift 2
        ;;
    -*)
        echo "Error: Unknown option $1" >&2
        show_help
        exit 1
        ;;
    *)
        echo "Error: Unknown argument $1" >&2
        show_help
        exit 1
        ;;
    esac
done

# Check if /dev/raw-gadget exists, otherwise load raw_gadget module
if [[ ! -e /dev/raw-gadget ]]; then
    modprobe raw_gadget
    sleep 1  # Give some time for the device to appear
    if [[ ! -e /dev/raw-gadget ]]; then
        echo "Error: /dev/raw-gadget is missing after loading raw_gadget module."
        exit 1
    fi
fi

# A timed-out process may keep the UDC bound while the tty closes.
# Read a single snapshot. Other uevent keys do not mean the UDC is busy.
udc_event=/sys/class/udc/dummy_udc.0/uevent
wait_udc() {
    local event i
    for ((i=0; i<=30; i++)); do
        if [[ -r $udc_event ]]; then
            event=$'\n'"$(<"$udc_event")"$'\n'
            if [[ $event == *$'\nUSB_UDC_NAME=dummy_udc\n'* &&
                  $event != *$'\nUSB_UDC_DRIVER='* ]]; then
                return 0
            fi
        fi
        (( i == 30 )) || sleep 1
    done
    return 1
}

if [[ ! -e $udc_event ]]; then
    modprobe dummy_hcd
fi

if [ -n "$TEST_NAME" ]; then
    run_test "$TEST_NAME"
    exit $?
else
    status=0
    [[ -s tests/list.txt ]] || { echo "No tests in tests/list.txt" >&2; exit 1; }
    while IFS= read -r test_name || [[ -n $test_name ]]; do
        [[ -n $test_name ]] || continue
        run_test "$test_name" || status=1
    done < tests/list.txt
    exit "$status"
fi
