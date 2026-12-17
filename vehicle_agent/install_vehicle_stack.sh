#!/bin/sh
# This script runs inside the enrollment session after the resource agent is installed.
set -eu
temp=$1
username=$2
runtime_url=${3:-}
runtime_digest=${4:-}
chassis=carladt-vehicle-chassis.service
camera=carladt-vehicle-camera.service
agent=/usr/local/libexec/carladt

install_chassis() {
    sudo -u "$username" -H /bin/bash -c '
        source /opt/ros/humble/setup.bash || exit 1
        for overlay in "$HOME/ros2_ws/install" "$HOME/yahboomcar_ros2_ws/yahboomcar_ws/install"; do
            if test -f "$overlay/local_setup.bash"; then source "$overlay/local_setup.bash"; fi
        done
        ros2 pkg executables yahboomcar_bringup | grep -qx "yahboomcar_bringup Ackman_driver_A1"
    ' || return 1
    install -m 0755 "$temp/chassis.sh" "$agent/vehicle_chassis.sh" &&
        install -m 0644 "$temp/chassis.service" "/etc/systemd/system/$chassis" &&
        systemctl daemon-reload && systemctl enable "$chassis" || return 1
    if systemctl is-active --quiet "$chassis"; then
        echo CARLADT_CHASSIS_READY
    elif command -v fuser >/dev/null && fuser -s /dev/ttyUSB0; then
        echo CARLADT_CHASSIS_ENABLED
    elif systemctl start "$chassis"; then
        sleep 2
        if systemctl is-active --quiet "$chassis"; then echo CARLADT_CHASSIS_READY; else return 1; fi
    else
        return 1
    fi
}

install_camera() {
    if systemctl is-active --quiet camera-stream.service; then
        echo CARLADT_CAMERA_EXISTING
        return
    fi
    test "$(uname -m)" = aarch64 && test -r /usr/hobot/lib/libmultimedia.so.1 || return 1
    dest=$agent/camera
    install -d -m 0755 "$dest" &&
        install -m 0644 "$temp/camera_webrtc.py" "$temp/capture_nv12.py" "$dest" &&
        install -m 0755 "$temp/rdk_h264" "$dest" || return 1
    python=$dest/venv/bin/python
    if ! test -x "$python"; then
        /usr/bin/python3 -m venv --system-site-packages "$dest/venv" || return 1
    fi
    if ! "$python" -c 'import aiohttp, aiortc, av' >/dev/null 2>&1 && test -n "$runtime_url"; then
        archive=$dest/.runtime-$runtime_digest.partial
        site=$("$python" -c 'import sysconfig; print(sysconfig.get_path("platlib"))') || return 1
        checksum=$(printf '%s  %s' "$runtime_digest" "$archive")
        if ! printf '%s\n' "$checksum" | sha256sum -c - >/dev/null 2>&1; then
            if curl --noproxy '*' -fsS --connect-timeout 5 --max-time 220 --continue-at - "$runtime_url" -o "$archive" &&
                ! printf '%s\n' "$checksum" | sha256sum -c - >/dev/null; then
                rm -f -- "$archive"
            fi
        fi
        if printf '%s\n' "$checksum" | sha256sum -c - >/dev/null 2>&1; then
            tar -xzf "$archive" --no-same-owner --no-same-permissions -C "$site" || return 1
            rm -f -- "$archive"
        fi
    fi
    if ! "$python" -c 'import aiohttp, aiortc, av' >/dev/null 2>&1; then
        timeout -k 5 125 "$python" -m pip --isolated --disable-pip-version-check install --only-binary=:all: \
            --retries 1 --timeout 12 'aiohttp==3.11.18' 'aiortc==1.14.0' 'av==16.1.0' 'cryptography==45.0.7' || return 1
    fi
    install -m 0644 "$temp/camera.service" "/etc/systemd/system/$camera" &&
        systemctl daemon-reload && systemctl enable "$camera" && systemctl restart "$camera" || return 1
    sleep 1
    systemctl is-active --quiet "$camera" || return 1
    echo CARLADT_CAMERA_READY
}

install_chassis || echo CARLADT_CHASSIS_FAILED
install_camera || echo CARLADT_CAMERA_FAILED
