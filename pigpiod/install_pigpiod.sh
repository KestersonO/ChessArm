#!/bin/bash
# Builds and installs the pigpio daemon (pigpiod) from the bundled source.
# Needs no internet. Run it on the Pi:   bash install_pigpiod.sh
# pigpio v79 source: public domain (see src/UNLICENCE).
set -e
cd "$(dirname "$0")"

if [ "$(id -u)" -ne 0 ]; then
    exec sudo bash "$0" "$@"
fi

if command -v pigpiod >/dev/null 2>&1; then
    echo "pigpiod is already installed at $(command -v pigpiod); using that one."
else
    if ! command -v gcc >/dev/null 2>&1; then
        echo "gcc (the C compiler) is not installed, so pigpiod can't be built."
        echo "Install pigpio from .deb files instead (README section 2b)."
        exit 1
    fi
    echo "Building pigpiod (takes about a minute)..."
    gcc -O3 -pthread -o pigpiod src/pigpiod.c src/pigpio.c src/command.c -pthread -lrt
    install -m 755 pigpiod /usr/local/bin/pigpiod
    rm -f pigpiod
    echo "Installed /usr/local/bin/pigpiod"
fi

if ! systemctl cat pigpiod.service >/dev/null 2>&1; then
    sed "s|@PIGPIOD@|$(command -v pigpiod)|" pigpiod.service > /etc/systemd/system/pigpiod.service
    systemctl daemon-reload
    echo "Installed the pigpiod service."
fi

systemctl enable --now pigpiod
sleep 1
if systemctl is-active --quiet pigpiod; then
    echo "pigpiod is running, and will start automatically at boot."
else
    echo "pigpiod did not start. See: systemctl status pigpiod"
    exit 1
fi
