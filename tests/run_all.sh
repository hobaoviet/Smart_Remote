#!/usr/bin/env bash
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"
PREVIEW_DIR="${SCRIPT_DIR}/previews"
LVGL_DIR="${ROOT_DIR}/remote_c3_proto/managed_components/lvgl__lvgl"

mkdir -p "${BUILD_DIR}/lvgl_obj" "${PREVIEW_DIR}"

STATUS_STATIC="FAIL"
STATUS_INPUT="FAIL"
STATUS_GATT="FAIL"
STATUS_UI="FAIL"
OVERALL_RC=0

echo ">>> [1/4] Running Static & Cross-Config Audit..."
if python3 "${SCRIPT_DIR}/test_static_audit.py"; then
    STATUS_STATIC="PASS"
else
    OVERALL_RC=1
fi

echo ""
echo ">>> [2/4] Building & Running input_2btn Unit Tests..."
if gcc -O2 -Wall -Wextra -Werror \
    -I"${SCRIPT_DIR}/mocks" \
    -I"${ROOT_DIR}/remote_c3_proto/main" \
    "${SCRIPT_DIR}/test_input_2btn.c" \
    -o "${BUILD_DIR}/test_input_2btn" \
    && "${BUILD_DIR}/test_input_2btn"; then
    STATUS_INPUT="PASS"
else
    OVERALL_RC=1
fi

echo ""
echo ">>> [3/4] Building & Running target_s3_led GATT Unit Tests..."
if gcc -O2 -Wall -Wextra -Werror \
    -I"${SCRIPT_DIR}/mocks" \
    "${SCRIPT_DIR}/test_s3_gatt.c" \
    -o "${BUILD_DIR}/test_s3_gatt" \
    && "${BUILD_DIR}/test_s3_gatt"; then
    STATUS_GATT="PASS"
else
    OVERALL_RC=1
fi

echo ""
echo ">>> [4/4] Building & Running LVGL 8.4.0 128x64 UI Simulator..."
LVGL_LIB="${BUILD_DIR}/liblvgl_host.a"
if [ ! -f "${LVGL_LIB}" ]; then
    echo "Compiling LVGL 8.4.0 core sources for Linux host (one-time cache)..."
    LVGL_SRCS=$(find "${LVGL_DIR}/src" -name "*.c" \
        ! -path "*/gpu/*" \
        ! -path "*/extra/libs/*")
    OBJ_LIST=()
    COMPILE_OK=1
    for src in ${LVGL_SRCS}; do
        rel="${src#${LVGL_DIR}/src/}"
        obj="${BUILD_DIR}/lvgl_obj/${rel//\//_}.o"
        if ! gcc -O2 -DLV_CONF_INCLUDE_SIMPLE \
            -I"${SCRIPT_DIR}/lvgl_host" \
            -I"${LVGL_DIR}" \
            -c "${src}" -o "${obj}"; then
            COMPILE_OK=0
            break
        fi
        OBJ_LIST+=("${obj}")
    done
    if [ "${COMPILE_OK}" -eq 1 ]; then
        ar rcs "${LVGL_LIB}" "${OBJ_LIST[@]}"
    else
        echo "[FAIL] Failed to compile LVGL host library"
        OVERALL_RC=1
    fi
fi

if [ -f "${LVGL_LIB}" ]; then
    if gcc -O2 -Wall -Wextra -Werror -DLV_CONF_INCLUDE_SIMPLE \
        -I"${SCRIPT_DIR}/lvgl_host" \
        -I"${LVGL_DIR}" \
        -I"${SCRIPT_DIR}/mocks" \
        -I"${ROOT_DIR}/remote_c3_proto/main" \
        "${SCRIPT_DIR}/test_ui_preview.c" \
        "${LVGL_LIB}" -lm \
        -o "${BUILD_DIR}/test_ui_preview" \
        && "${BUILD_DIR}/test_ui_preview" "${PREVIEW_DIR}"; then
        STATUS_UI="PASS"
    else
        OVERALL_RC=1
    fi
fi

echo ""
echo "============================================================"
echo "  PRE-HARDWARE TEST SUITE FINAL SUMMARY"
echo "============================================================"
printf "  1. Static & Cross-Config Audit : %s\n" "${STATUS_STATIC}"
printf "  2. input_2btn Unit Tests       : %s\n" "${STATUS_INPUT}"
printf "  3. target_s3_led GATT Tests    : %s\n" "${STATUS_GATT}"
printf "  4. LVGL 128x64 UI Simulator    : %s\n" "${STATUS_UI}"
echo "  Preview images directory       : ${PREVIEW_DIR}"
echo "============================================================"

exit "${OVERALL_RC}"
