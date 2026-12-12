#!/usr/bin/env bash
set -euo pipefail

# Build Triplex QNX 8.0 x86_64 binaries and package a 4-vCPU QEMU VM via mkqnximage.
# Run inside WSL2 Ubuntu 24.04 after installing QNX SDP 8.0.

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDP_ROOT="${QNX_SDP_ROOT:-$HOME/qnx800}"
VM_DIR="${TRIPLEX_VM_DIR:-$HOME/triplex-vm}"
SECPOL_MODE="${TRIPLEX_SECPOL_MODE:-open}" # open | secure

if [ ! -f "$SDP_ROOT/qnxsdp-env.sh" ]; then
    echo "ERROR: QNX SDP 8.0 environment script not found at $SDP_ROOT/qnxsdp-env.sh" >&2
    echo "Install SDP 8.0 via QNX Software Center or export QNX_SDP_ROOT=/path/to/qnx800" >&2
    exit 1
fi

# Ensure KVM is enabled on WSL2 (Intel nestedVirtualization)
if [ ! -e /dev/kvm ]; then
    echo "[build_and_boot_vm] /dev/kvm missing; attempting sudo modprobe kvm_intel..."
    sudo modprobe kvm_intel || sudo modprobe kvm || true
fi
if [ -e /dev/kvm ]; then
    ls -l /dev/kvm
else
    echo "WARNING: /dev/kvm unavailable; QEMU will run in software TCG emulation."
fi

# shellcheck disable=SC1091
source "$SDP_ROOT/qnxsdp-env.sh"

echo "[build_and_boot_vm] Cross-compiling Triplex for QNX 8.0 (x86_64)..."
cd "$REPO_DIR"
make qnx

mkdir -p "$VM_DIR"
cd "$VM_DIR"

SSH_OPT=()
if [ -f "$HOME/.ssh/id_ed25519.pub" ]; then
    SSH_OPT=(--ssh-ident="$HOME/.ssh/id_ed25519.pub")
elif [ -f "$HOME/.ssh/id_rsa.pub" ]; then
    SSH_OPT=(--ssh-ident="$HOME/.ssh/id_rsa.pub")
fi

echo "[build_and_boot_vm] Initializing mkqnximage in $VM_DIR..."
if [ "$SECPOL_MODE" = "secure" ]; then
    mkqnximage --type=qemu --arch=x86_64 --cpus=4 \
        --secpol=secure --policy="$REPO_DIR/image/policy.txt" \
        "${SSH_OPT[@]}" --noprompt --build || true
else
    mkqnximage --type=qemu --arch=x86_64 --cpus=4 \
        --secure-procfs=no --secpol=open \
        "${SSH_OPT[@]}" --noprompt --build || true
fi

mkdir -p "$VM_DIR/local/snippets"
# Rewrite relative paths in system_files.custom to absolute repo paths
sed "s|=build/qnx/|=$REPO_DIR/build/qnx/|g; s|=dashboard/|=$REPO_DIR/dashboard/|g" \
    "$REPO_DIR/image/snippets/system_files.custom" > "$VM_DIR/local/snippets/system_files.custom"
cp "$REPO_DIR/image/snippets/post_start.custom" "$VM_DIR/local/snippets/post_start.custom"

echo "[build_and_boot_vm] Rebuilding QEMU disk image with Triplex binaries and boot scripts..."
mkqnximage --build

echo ""
echo "=== Triplex QNX 8.0 QEMU VM Ready ==="
echo "Start VM (4 vCPUs):  cd $VM_DIR && mkqnximage --run"
echo "Get VM IP:           cd $VM_DIR && mkqnximage --getip"
echo "Forward dashboard:   ssh -L 8080:<vm-ip>:8080 root@<vm-ip>"
echo "Open in browser:     http://localhost:8080"
echo "Run live TUI on VM:  ssh root@<vm-ip> /usr/bin/triplex-tui"
echo "Run evidence suite:  $REPO_DIR/evidence/run_qnx_campaign.sh <vm-ip>"
