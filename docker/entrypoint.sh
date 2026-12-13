#!/usr/bin/env bash
# Avoid `set -u` because ROS 2 ament setup hooks reference optional unset variables.

MOSQUITTO_CONF="${MOSQUITTO_CONF:-/etc/mosquitto/mosquitto.conf}"
MQTT_PORT_NUM="${MQTT_PORT:-1883}"
MOSQUITTO_READY_TIMEOUT_SEC="${MOSQUITTO_READY_TIMEOUT_SEC:-15}"
LOG_MODE="${LOG_MODE:-NORMAL}"
APP_LOG_FILE="${APP_LOG_FILE:-/tmp/ur5e_system.log}"
HMI_CONSOLE_LOG="${HMI_CONSOLE_LOG:-/tmp/ur5e_hmi_console.log}"

MOSQ_PID=""
APP_PID=""
TAIL_PID=""
FIFO_PATH=""

is_pick_place_launch() {
    case "$*" in
        *pick_place.launch.py*) return 0 ;;
        *) return 1 ;;
    esac
}

stop_mosquitto() {
    if [ -n "${MOSQ_PID}" ] && kill -0 "${MOSQ_PID}" 2>/dev/null; then
        kill -TERM "${MOSQ_PID}" 2>/dev/null || true
        for _ in $(seq 1 30); do
            if ! kill -0 "${MOSQ_PID}" 2>/dev/null; then
                break
            fi
            sleep 0.1
        done
        if kill -0 "${MOSQ_PID}" 2>/dev/null; then
            kill -KILL "${MOSQ_PID}" 2>/dev/null || true
        fi
        wait "${MOSQ_PID}" 2>/dev/null || true
    fi
}

stop_streamers() {
    if [ -n "${TAIL_PID}" ] && kill -0 "${TAIL_PID}" 2>/dev/null; then
        sleep 0.15
        kill -TERM "${TAIL_PID}" 2>/dev/null || true
        wait "${TAIL_PID}" 2>/dev/null || true
    fi
    if [ -n "${FIFO_PATH}" ] && [ -p "${FIFO_PATH}" ]; then
        rm -f "${FIFO_PATH}" 2>/dev/null || true
    fi
}

forward_signal() {
    local sig="$1"
    if [ -n "${APP_PID}" ] && kill -0 "${APP_PID}" 2>/dev/null; then
        kill "-${sig}" "-${APP_PID}" 2>/dev/null || kill "-${sig}" "${APP_PID}" 2>/dev/null || true
    fi
}

trap 'forward_signal INT' INT
trap 'forward_signal TERM' TERM

USE_HMI_STREAM=0
if is_pick_place_launch "$@"; then
    USE_HMI_STREAM=1
fi

MODE_UPPER="$(printf '%s' "${LOG_MODE}" | tr '[:lower:]' '[:upper:]')"

if [ "${USE_HMI_STREAM}" -eq 1 ]; then
    echo "========================================================================"
    echo "                    UR5e PICK AND PLACE APPLICATION"
    echo "========================================================================"
    echo "[INFO] ROS 2 Distribution : ${ROS_DISTRO:-lyrical}"
    echo "[INFO] Robot Model        : ur5e"
    echo "[INFO] Logging Mode       : ${MODE_UPPER} (set LOG_MODE=DEBUG for full ROS/Gazebo/MoveIt logs)"
    echo "[INFO] Detailed Log File  : ${APP_LOG_FILE}"
    echo "------------------------------------------------------------------------"
    echo "[INFO] MQTT Broker        : Starting Mosquitto on 127.0.0.1:${MQTT_PORT_NUM}..."
fi

# Start local Mosquitto broker as a supervised child process inside this container
mosquitto -c "${MOSQUITTO_CONF}" >/dev/null 2>&1 &
MOSQ_PID=$!

# Wait for genuine MQTT broker readiness on localhost (bounded timeout, no blind sleep)
ready=0
max_checks=$((MOSQUITTO_READY_TIMEOUT_SEC * 10))
for _ in $(seq 1 "${max_checks}"); do
    if ! kill -0 "${MOSQ_PID}" 2>/dev/null; then
        echo "[ERROR] Mosquitto failed to start:" >&2
        cat /tmp/mosquitto.log >&2 2>/dev/null || true
        exit 1
    fi
    if mosquitto_pub -h 127.0.0.1 -p "${MQTT_PORT_NUM}" -t "system/broker/ready" -n -q 0 >/dev/null 2>&1; then
        ready=1
        break
    fi
    sleep 0.1
done

if [ "${ready}" -ne 1 ]; then
    echo "[ERROR] Timed out waiting for Mosquitto on 127.0.0.1:${MQTT_PORT_NUM}" >&2
    cat /tmp/mosquitto.log >&2 2>/dev/null || true
    stop_mosquitto
    exit 1
fi

if [ "${USE_HMI_STREAM}" -eq 1 ]; then
    echo "[OK] MQTT Broker        : Ready on 127.0.0.1:${MQTT_PORT_NUM}"
fi

set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f "/ros2_ws/install/setup.bash" ]; then
    source "/ros2_ws/install/setup.bash"
fi
set +e

if [ "$#" -eq 0 ]; then
    set -- bash
fi

export APP_LOG_FILE
export LOG_MODE="${MODE_UPPER}"

if [ "${USE_HMI_STREAM}" -eq 1 ] && [ "${MODE_UPPER}" != "DEBUG" ]; then
    : > "${APP_LOG_FILE}"
    : > "${HMI_CONSOLE_LOG}"
    export HMI_CONSOLE_LOG
    export HMI_CONSOLE_ONLY_FILE=1
    export HMI_SKIP_BANNER=1

    tail -n +1 -f "${HMI_CONSOLE_LOG}" &
    TAIL_PID=$!

    set -m
    "$@" >"${APP_LOG_FILE}" 2>&1 &
    APP_PID=$!
    set +m
elif [ "${USE_HMI_STREAM}" -eq 1 ]; then
    : > "${APP_LOG_FILE}"
    export HMI_CONSOLE_LOG=""
    export HMI_CONSOLE_ONLY_FILE=0
    export HMI_SKIP_BANNER=1

    FIFO_PATH="/tmp/ur5e_debug_log.fifo"
    rm -f "${FIFO_PATH}"
    mkfifo "${FIFO_PATH}"
    tee "${APP_LOG_FILE}" < "${FIFO_PATH}" &
    TAIL_PID=$!

    set -m
    "$@" >"${FIFO_PATH}" 2>&1 &
    APP_PID=$!
    set +m
else
    # Normal foreground command execution (e.g., colcon test, vision.launch.py, bash)
    set -m
    "$@" &
    APP_PID=$!
    set +m
fi

APP_EXIT=0
while true; do
    wait "${APP_PID}"
    rc=$?
    if ! kill -0 "${APP_PID}" 2>/dev/null; then
        APP_EXIT="${rc}"
        break
    fi
done

trap '' INT TERM
stop_streamers
stop_mosquitto

if [ "${USE_HMI_STREAM}" -eq 1 ]; then
    if [ "${APP_EXIT}" -ne 0 ] && [ "${APP_EXIT}" -ne 130 ]; then
        echo "[ERROR] Application exited abnormally with code ${APP_EXIT}." >&2
        if [ "${MODE_UPPER}" != "DEBUG" ] && [ -f "${APP_LOG_FILE}" ]; then
            echo "[ERROR] Last 30 lines of ${APP_LOG_FILE}:" >&2
            tail -n 30 "${APP_LOG_FILE}" >&2
        fi
    else
        echo "[OK] Clean shutdown complete. Detailed logs saved to ${APP_LOG_FILE}."
    fi
fi

exit "${APP_EXIT}"
