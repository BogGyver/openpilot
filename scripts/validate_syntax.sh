#!/bin/bash
# Syntax validation script for OpenPilot 0.10.3 port
# Run this on development machine before installation

set -e
cd "$(dirname "$0")/.."

echo "============================================"
echo "OpenPilot 0.10.3 Port - Syntax Validation"
echo "============================================"

echo ""
echo "[1/4] Checking Python syntax..."
python3 -m py_compile selfdrive/controls/controlsd.py && echo "  ✓ controlsd.py"
python3 -m py_compile selfdrive/controls/plannerd.py && echo "  ✓ plannerd.py"
python3 -m py_compile selfdrive/controls/lib/ldw.py && echo "  ✓ ldw.py"
python3 -m py_compile selfdrive/controls/lib/longitudinal_planner.py && echo "  ✓ longitudinal_planner.py"
python3 -m py_compile selfdrive/controls/lib/lateral_planner.py && echo "  ✓ lateral_planner.py"
python3 -m py_compile selfdrive/controls/lib/drive_helpers.py && echo "  ✓ drive_helpers.py"
python3 -m py_compile selfdrive/modeld/constants.py && echo "  ✓ modeld/constants.py"
python3 -m py_compile cereal/services.py && echo "  ✓ services.py"
python3 -m py_compile common/constants.py && echo "  ✓ common/constants.py"

echo ""
echo "[2/4] Checking Tesla-specific files..."
python3 -m py_compile selfdrive/car/tesla/carstate.py && echo "  ✓ tesla/carstate.py"
python3 -m py_compile selfdrive/car/tesla/carcontroller.py && echo "  ✓ tesla/carcontroller.py"
python3 -m py_compile selfdrive/car/tesla/interface.py && echo "  ✓ tesla/interface.py"
python3 -m py_compile selfdrive/car/tesla/values.py && echo "  ✓ tesla/values.py"

echo ""
echo "[3/4] Checking Cap'n Proto schemas..."
cd cereal
capnp compile -oc++ log.capnp && echo "  ✓ log.capnp"
capnp compile -oc++ car.capnp && echo "  ✓ car.capnp"
capnp compile -oc++ legacy.capnp && echo "  ✓ legacy.capnp"
capnp compile -oc++ custom.capnp && echo "  ✓ custom.capnp"
cd ..

echo ""
echo "[4/4] Checking generated files..."
test -f cereal/gen/cpp/log.capnp.h && echo "  ✓ log.capnp.h generated"
test -f cereal/gen/cpp/car.capnp.h && echo "  ✓ car.capnp.h generated"
test -f cereal/services.h && echo "  ✓ services.h generated"

echo ""
echo "============================================"
echo "✓ ALL SYNTAX CHECKS PASSED"
echo "============================================"
echo ""
echo "Next steps for Comma 3 installation:"
echo "1. SSH into Comma 3: ssh comma@<device-ip>"
echo "2. Stop openpilot: tmux kill-server"
echo "3. Backup existing: mv /data/openpilot /data/openpilot.bak"
echo "4. Transfer files: scp -r . comma@<device-ip>:/data/openpilot/"
echo "5. Reboot device: sudo reboot"
echo ""
echo "For testing, run on device:"
echo "  cd /data/openpilot && python3 scripts/validate_port.py"
