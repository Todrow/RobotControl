#!/usr/bin/env bash
# One-time setup of the USB black box on the Raspberry Pi.
#
#   sudo ./setup_blackbox.sh [USER]      # USER defaults to whoever ran sudo
#
# Safe to run again: it checks before it changes anything. What it does:
#   1. finds the stick by UUID (the /dev/sdX name changes between boots);
#   2. adds one line to /etc/fstab -- with `nofail`, so a missing stick never
#      stops the Pi from booting -- after backing the file up;
#   3. mounts it and gives USER the log directory.
set -euo pipefail

UUID=96c69de6-d237-48a1-923c-b6eb1adb1d04
MOUNT=/mnt/blackbox
FSTAB_LINE="UUID=$UUID  $MOUNT  ext4  defaults,noatime,nofail  0  2"
OWNER=${1:-${SUDO_USER:-}}

if [[ $EUID -ne 0 ]]; then
    echo "run with sudo" >&2
    exit 1
fi
if [[ -z $OWNER || $OWNER == root ]]; then
    echo "say which user runs the robot: sudo $0 <user>" >&2
    exit 1
fi

# 1. The stick itself.
lsblk -o NAME,SIZE,FSTYPE,LABEL,UUID,MOUNTPOINT
DEVICE=$(blkid -U "$UUID" || true)
if [[ -z $DEVICE ]]; then
    echo "no filesystem with UUID $UUID -- is the stick plugged in?" >&2
    exit 1
fi
FSTYPE=$(blkid -s TYPE -o value "$DEVICE")
if [[ $FSTYPE != ext4 ]]; then
    echo "$DEVICE is $FSTYPE, expected ext4" >&2
    exit 1
fi
echo "black box: $DEVICE ($(blkid -s LABEL -o value "$DEVICE"))"

# 2. fstab.
mkdir -p "$MOUNT"
if grep -q "^[^#]*UUID=$UUID" /etc/fstab; then
    echo "fstab already has the black box"
else
    cp /etc/fstab "/etc/fstab.bak.$(date +%Y%m%d%H%M%S)"
    echo "$FSTAB_LINE" >> /etc/fstab
    systemctl daemon-reload
    echo "fstab: added '$FSTAB_LINE'"
fi
findmnt --verify --tab-file /etc/fstab

# 3. Mount and hand it over.
mountpoint -q "$MOUNT" || mount "$MOUNT"
# Everything except lost+found, which fsck expects to stay root's.
chown "$OWNER:$OWNER" "$MOUNT"
find "$MOUNT" -mindepth 1 -maxdepth 1 ! -name lost+found -exec chown -R "$OWNER:$OWNER" {} +
sudo -u "$OWNER" sh -c "echo ok > '$MOUNT/.write_test' && sync && rm '$MOUNT/.write_test'"
findmnt "$MOUNT"
echo "done: $MOUNT is mounted and writable by $OWNER"
