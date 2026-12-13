#!/usr/bin/env bash
# Avoid `set -u` because ROS 2 ament setup hooks reference optional unset variables.

MOSQUITTO_CONF="${MOSQUITTO_CONF:-/etc/mosquitto/mosquitto.conf}"
MQTT_PORT_NUM="${MQTT_PORT:-1883}"
MOSQUITTO_READY_TIMEOUT_SEC="${MOSQUITTO_READY_TIMEOUT_SEC:-15}"

MOSQ_PID=""
APP_PID=""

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

forward_signal() {
    local sig="$1"
    if [ -n "${APP_PID}" ] && kill -0 "${APP_PID}" 2>/dev/null; then
        kill "-${sig}" "-${APP_PID}" 2>/dev/null || kill "-${sig}" "${APP_PID}" 2>/dev/null || true
    fi
}

trap 'forward_signal INT' INT
trap 'forward_signal TERM' TERM

# Start local Mosquitto broker as a supervised child process inside this container
mosquitto -c "${MOSQUITTO_CONF}" >/dev/null 2>&1 &
MOSQ_PID=$!

# Wait for genuine MQTT broker readiness on localhost (bounded timeout, no blind sleep)
ready=0
max_checks=$((MOSQUITTO_READY_TIMEOUT_SEC * 10))
for _ in $(seq 1 "${max_checks}"); do
    if ! kill -0 "${MOSQ_PID}" 2>/dev/null; then
        echo "[entrypoint] Mosquitto failed to start:" >&2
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
    echo "[entrypoint] Timed out waiting for Mosquitto on 127.0.0.1:${MQTT_PORT_NUM}" >&2
    cat /tmp/mosquitto.log >&2 2>/dev/null || true
    stop_mosquitto
    exit 1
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

# Enable job control (`set -m`) before backgrounding the app so it does NOT inherit
# SIG_IGN for SIGINT and gets its own process group for clean Ctrl+C teardown.
set -m
"$@" &
APP_PID=$!
set +m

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
stop_mosquitto
exit "${APP_EXIT}"
