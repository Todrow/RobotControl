#!/usr/bin/env bash
# Mount an existing USB filesystem; never formats or erases a device.
# Usage: sudo bash setup_blackbox.sh FILESYSTEM_UUID ROBOT_USER
set -euo pipefail
UUID=${1:?Usage: sudo bash setup_blackbox.sh FILESYSTEM_UUID ROBOT_USER}
OWNER=${2:?Specify the user running robot}
MOUNT=/mnt/blackbox
[[ $EUID -eq 0 && $OWNER != root ]] || { echo 'Run with sudo and a non-root robot user' >&2; exit 1; }
[[ $UUID =~ ^[a-zA-Z0-9-]+$ ]] || { echo 'Invalid UUID' >&2; exit 1; }
id "$OWNER" >/dev/null
DEVICE=$(blkid -U "$UUID")
FSTYPE=$(blkid -s TYPE -o value "$DEVICE")
UID_NUMBER=$(id -u "$OWNER")
GID_NUMBER=$(id -g "$OWNER")
case "$FSTYPE" in
  ext4) OPTIONS=defaults,noatime,nofail; CHECK=2 ;;
  vfat|exfat) OPTIONS="defaults,noatime,nofail,uid=$UID_NUMBER,gid=$GID_NUMBER,umask=0077"; CHECK=0 ;;
  *) echo "Unsupported filesystem $FSTYPE; use an existing ext4, FAT or exFAT stick" >&2; exit 1 ;;
esac
mkdir -p "$MOUNT"
EXISTING=$(findmnt -rn -M "$MOUNT" -o UUID || true)
[[ -z $EXISTING || $EXISTING == "$UUID" ]] || { echo 'Another filesystem is already mounted there' >&2; exit 1; }
if ! grep -Eq "^[^#]*UUID=$UUID[[:space:]]+$MOUNT[[:space:]]" /etc/fstab; then
  if grep -Eq "^[^#]+[[:space:]]+$MOUNT[[:space:]]" /etc/fstab; then
    echo 'fstab already defines this mount point; resolve the conflicting entry first' >&2; exit 1
  fi
  cp -- /etc/fstab "/etc/fstab.bak.$(date +%Y%m%d%H%M%S)"
  printf 'UUID=%s %s %s %s 0 %s\n' "$UUID" "$MOUNT" "$FSTYPE" "$OPTIONS" "$CHECK" >> /etc/fstab
  systemctl daemon-reload
fi
findmnt --verify --tab-file /etc/fstab
mountpoint -q "$MOUNT" || mount "$MOUNT"
mkdir -p "$MOUNT/RobotControl"
[[ $FSTYPE != ext4 ]] || chown "$OWNER:$OWNER" "$MOUNT/RobotControl"
sudo -u "$OWNER" test -w "$MOUNT/RobotControl"
printf 'USB logging ready: %s/RobotControl\n' "$MOUNT"
