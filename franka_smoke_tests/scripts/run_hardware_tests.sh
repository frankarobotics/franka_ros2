#!/bin/bash

# Fail pipelines if any element fails, so a curl/parse failure inside a
# pipeline is not masked by the exit status of the last command.
set -o pipefail

# Configuration
if [ $# -eq 0 ]; then
    echo "Usage: $0 <robot_ip> [credentials] [ctest tests-regex]"
    exit 1
fi

ROBOT_IP=$1
BASE_URL="https://$ROBOT_IP"
CREDENTIALS="${2:-${FRANKA_USER:+$FRANKA_USER:$FRANKA_PASSWORD}}"
if [ -z "$CREDENTIALS" ]; then
    echo "ERROR: Desk credentials missing (pass 'user:password' or set FRANKA_USER/FRANKA_PASSWORD)." >&2
    exit 1
fi
# Optional ctest --tests-regex selecting the hardware test cases to run; the
# default runs the complete hardware suite.
TEST_REGEX="${3:-test_hardware}"
TOKEN=""

# ---------------------------------------------------------------------------
# Real-time core layout (see franka_ros2/.ci/controllers.ci.yaml),
# derived before touching the robot, so a misconfigured agent fails fast:
#   core 0     NIC IRQs (pinned on the host), outside the container cpuset
#   core 1     controller_manager real-time thread (opt-in overlay)
#   cores 2-3  other real-time threads (broadcaster publish thread, same)
#   cores 4+   all non-real-time threads (and the host's default IRQ affinity)
# Every process in the test tree inherits the non-real-time cores from the
# taskset wrapper below; the real-time threads pin themselves to their own
# zones, which a thread may do for any core of the container cpuset,
# independent of the inherited mask.
# FRANKA_HW_TEST_ZONES_REQUIRED=0 degrades the failure to a warning (e.g. for
# agents too small for the layout).
# ---------------------------------------------------------------------------
if ! ZONES=$(python3 - <<'EOF'
import os
import sys

CM_CORE = 1
RT_WORKER_CORES = (2, 3)

affinity = set(os.sched_getaffinity(0))
required = {CM_CORE, *RT_WORKER_CORES}
non_rt_cores = sorted(affinity - required - {0})
if not required <= affinity or not non_rt_cores:
    print(f'required cores {sorted(required)} or a non-real-time core outside '
          f'core 0 missing; container cpuset is {sorted(affinity)}',
          file=sys.stderr)
    sys.exit(1)


def compact(cores):
    ranges = []
    for core in cores:
        if ranges and core == ranges[-1][1] + 1:
            ranges[-1][1] = core
        else:
            ranges.append([core, core])
    return ','.join(str(lo) if lo == hi else f'{lo}-{hi}' for lo, hi in ranges)


print(CM_CORE, compact(RT_WORKER_CORES), compact(non_rt_cores))
EOF
); then
    if [ "${FRANKA_HW_TEST_ZONES_REQUIRED:-1}" != "0" ]; then
        echo "ERROR: Cannot establish the real-time core layout on this agent." \
             "Refusing to run the hardware tests without isolation" \
             "(FRANKA_HW_TEST_ZONES_REQUIRED=0 overrides)." >&2
        exit 1
    fi
    echo "      -> WARNING: no real-time core layout, running without isolation."
fi
TASKSET=()
if [ -n "$ZONES" ]; then
    read -r CM_CORE RT_WORKER_CORES NONRT_CORES <<< "$ZONES"
    echo "Real-time zones: CM core $CM_CORE, RT worker cores $RT_WORKER_CORES;" \
         "test tree confined to cores: $NONRT_CORES"
    TASKSET=(taskset -c "$NONRT_CORES")
    # Opt the launched nodes into the layout (controllers.ci.yaml overlay).
    export FRANKA_CI_AGENT_CORE_LAYOUT=1
fi

# Retries of a failed test case, passed to ctest as --repeat until-pass:N+1
# when > 0 (defaults to 0 so failures are not masked by retries).
RETRY_COUNT="${FRANKA_HW_TEST_RETRY_COUNT:-0}"
if ! [[ "$RETRY_COUNT" =~ ^[0-9]+$ ]]; then
    echo "ERROR: FRANKA_HW_TEST_RETRY_COUNT must be a non-negative integer," \
         "got '$RETRY_COUNT'." >&2
    exit 1
fi

# ---------------------------------------------------------------------------
# Helper Function
# ---------------------------------------------------------------------------
call_api() {
    local endpoint=$1
    local payload=$2
    local extra_headers=()

    # If we have a token, add the header
    if [ ! -z "$TOKEN" ]; then
        extra_headers+=(-H "X-Control-Token: $TOKEN")
    fi

    # Perform the request; append HTTP status code on a separate line.
    # `--max-time` is set to avoid hanging API calls (using a generous timeout,
    # since unlocking joints takes a few seconds).
    local raw
    raw=$(curl -s -k --max-time 60 -w "\n%{http_code}" -X 'POST' \
        "$BASE_URL$endpoint" \
        -u "$CREDENTIALS" \
        -H 'accept: application/json;charset=utf-8' \
        -H 'Content-Type: application/json;charset=utf-8' \
        "${extra_headers[@]}" \
        -d "$payload")

    local http_status
    http_status=$(echo "$raw" | tail -1)
    local body
    body=$(echo "$raw" | head -n -1)

    if [[ "$http_status" =~ ^2 ]]; then
        echo "      [HTTP $http_status OK] $endpoint" >&2
        echo "$body"
    else
        echo "      [HTTP $http_status ERROR] $endpoint" >&2
        echo "$body" >&2
        return 1
    fi
}

# Teardown: deactivate FCI, lock the joints and release the control token.
# Registered as an EXIT trap below, so it runs on every exit from here on —
# normal completion, early exits (e.g. a failed setup step after the token was
# acquired) and aborts — not only on the happy path. Best-effort: a failing
# call warns but must not fail the trap or mask the script's exit code.
# Guarded by the token: before it is acquired there is nothing to clean up,
# and after a successful release a re-entry is a no-op.
#
# Note: Two properties matter on the abort path (Jenkins "Abort" / timeout):
#   The pipeline stops the docker container roughly a second after interrupting
#   the test step, so the teardown races that stop. Therefore it must be fast (no
#   sleeps between the calls) and must not be interruptible itself — a second
#   SIGTERM (e.g. from the container stop) would otherwise abort the teardown
#   mid-flight, because bash runs pending signal traps between its commands.
#   What we cannot survive is the final SIGKILL; hence it might happen, that not
#   all three calls are executed in this case. For this some extra (forced) cleanup
#   is considered in the pipeline `post` section.
teardown() {
    # Once cleaning up, ignore further interrupts (see above).
    trap '' INT TERM

    if [ -z "$TOKEN" ]; then
        return
    fi

    echo "[4/6] Deactivating FCI..."
    call_api "/api/fci:deactivate" '' || echo "      -> WARNING: Failed to deactivate FCI."

    echo "[5/6] Locking Joints..."
    call_api "/api/arm/joints:lock" '' || echo "      -> WARNING: Failed to lock joints."

    echo "[6/6] Releasing Control Token..."
    call_api "/api/system/control-token:release" '' || echo "      -> WARNING: Failed to release control token."
    TOKEN=""
}

# SIGINT/SIGTERM (Ctrl-C, Jenkins abort/timeout) are converted to plain exits
# with the conventional 128+signal codes, because bash skips the EXIT trap when
# it dies from an untrapped fatal signal.
trap teardown EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# ---------------------------------------------------------------------------
# Main Execution Steps
# ---------------------------------------------------------------------------

echo "[1/6] Requesting Control Token..."
if ! RESPONSE=$(call_api "/api/system/control-token:take" '{ "owner": "franka" }'); then
    echo "Error: Failed to acquire control token (non-2xx response)."
    exit 1
fi

# Extract token
TOKEN=$(echo "$RESPONSE" | python3 -c "import sys, json; print(json.load(sys.stdin)['token'])")

if [ -z "$TOKEN" ]; then
    echo "Error: Failed to acquire token. Response: $RESPONSE"
    exit 1
fi
echo "      -> Token acquired."

echo "[2/6] Unlocking Joints..."
if ! call_api "/api/arm/joints:unlock" ''; then
    echo "Error: Failed to unlock joints."
    exit 1
fi
echo "      -> Joints unlocked."

echo "[3/6] Activating FCI..."
if ! call_api "/api/fci:activate" ''; then
    echo "Error: Failed to activate FCI."
    exit 1
fi
echo "      -> FCI Active."
sleep 5

# ---------------------------------------------------------------------------
# Run Hardware Tests
# ---------------------------------------------------------------------------
echo "Running franka_ros2 hardware tests..."

# How long each example controller has to stay active, read by
# franka_smoke_tests.controller_test_utils.
# Optional manual overrides read by franka_smoke_tests:
#   FRANKA_HW_TEST_ROBOT_TYPE    robot_type launch arg override (default from test_0.config.yaml)
#   FRANKA_HW_TEST_LOAD_GRIPPER  true, false, or auto (default: load_gripper from the test config
#                                YAML; probes TCP port 1338 only when set to auto)
#   FRANKA_HW_TEST_CASES         comma-separated subset of single-arm controllers to run
export FRANKA_HW_TEST_CONTROLLER_RUN_SEC="${FRANKA_HW_TEST_CONTROLLER_RUN_SEC:-5}"
echo "Example controller run duration: ${FRANKA_HW_TEST_CONTROLLER_RUN_SEC}s" \
     "(FRANKA_HW_TEST_CONTROLLER_RUN_SEC)"

echo "Retries per failed test case: $RETRY_COUNT (FRANKA_HW_TEST_RETRY_COUNT)"
echo "Test case selection: $TEST_REGEX (ctest --tests-regex)"

CTEST_ARGS=(--tests-regex "$TEST_REGEX" --no-tests=error)
if [ "$RETRY_COUNT" -gt 0 ]; then
    CTEST_ARGS+=(--repeat "until-pass:$((RETRY_COUNT + 1))")
fi

HW_RESULT_DIR="build/franka_smoke_tests/test_results/franka_smoke_tests"
rm -rf "${HW_RESULT_DIR}"/*test_hardware*

"${TASKSET[@]}" colcon test \
    --base-paths src \
    --packages-select franka_smoke_tests \
    --event-handlers console_direct+ \
    --return-code-on-test-failure \
    --ctest-args "${CTEST_ARGS[@]}"
COLCON_EXIT=$?
colcon test-result --test-result-base build/franka_smoke_tests --verbose
RESULT_EXIT=$?

MISSING_XML=0
if [ "$TEST_REGEX" = "test_hardware" ]; then
    EXPECTED_XML_FILES=(
        "${HW_RESULT_DIR}/test_test_hardware_controllers.py.xunit.xml"
    )
    for xml_file in "${EXPECTED_XML_FILES[@]}"; do
        if [ ! -s "$xml_file" ]; then
            echo "ERROR: Expected hardware test result XML missing or empty: $xml_file" >&2
            MISSING_XML=1
        fi
    done
elif ! compgen -G "${HW_RESULT_DIR}/*test_hardware*.xml" > /dev/null; then
    echo "ERROR: No hardware test result XML produced under ${HW_RESULT_DIR} for regex '$TEST_REGEX'." >&2
    MISSING_XML=1
fi

# ---------------------------------------------------------------------------
# Teardown (FCI deactivate, joint lock, token release) runs via the EXIT trap
# registered above — on normal completion as well as on early exits and aborts.
# ---------------------------------------------------------------------------

if [ $COLCON_EXIT -ne 0 ] || [ $RESULT_EXIT -ne 0 ] || [ $MISSING_XML -ne 0 ]; then
    exit 1
fi
