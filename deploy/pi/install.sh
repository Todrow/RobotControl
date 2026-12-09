#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID != 0 || $# != 2 ]]; then
    printf 'Usage: sudo bash %s <robot-user> <local-built-robot>\n' "$0" >&2
    exit 2
fi

user=$1
[[ $user =~ ^[a-z_][a-z0-9_-]*$ && $(id -u "$user") != 0 ]]
binary=$(realpath -- "$2")
[[ -x $binary ]]
timeout 10s runuser -u "$user" -- "$binary" --help >/dev/null
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
state=/var/lib/robotcontrol

install -d -m 755 /etc/robotcontrol /usr/local/lib/robotcontrol
install -d -m 750 -o "$user" -g "$(id -gn "$user")" "$state"
if [[ ! -x $state/current/robot ]]; then
    install -d -m 750 -o "$user" -g "$(id -gn "$user")" "$state/local"
    install -m 755 "$binary" "$state/local/robot"
    ln -sfnT local "$state/current"
fi
if [[ ! -e /etc/robotcontrol/robotcontrol.conf ]]; then
    install -m 644 "$here/robotcontrol.conf" /etc/robotcontrol/robotcontrol.conf
fi
install -m 755 "$here/update.sh" /usr/local/lib/robotcontrol/update.sh
for unit in robotcontrol.service robotcontrol-update.service robotcontrol-status.socket robotcontrol-status@.service; do
    sed "s/@ROBOT_USER@/$user/g" "$here/$unit" > "/etc/systemd/system/$unit"
done
systemctl daemon-reload
systemctl enable robotcontrol.service robotcontrol-status.socket
printf 'Enabled at next boot. Configure /etc/robotcontrol/robotcontrol.conf before testing.\n'
