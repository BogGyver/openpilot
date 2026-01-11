#!/usr/bin/env python3
"""
OpenPilot 0.10.3 Port Validation Script
Validates that all critical imports and components work correctly.
"""

import sys
import traceback

def test_import(module_path: str, description: str) -> bool:
    """Test importing a module."""
    try:
        __import__(module_path)
        print(f"  ✓ {description}")
        return True
    except Exception as e:
        print(f"  ✗ {description}")
        print(f"    Error: {e}")
        traceback.print_exc()
        return False

def test_cereal_messages() -> bool:
    """Test that cereal messages can be created."""
    try:
        from cereal import log, car
        import cereal.messaging as messaging
        
        # Test new message types
        msg = messaging.new_message('selfdriveState')
        msg.selfdriveState.enabled = True
        msg.selfdriveState.active = False
        msg.selfdriveState.state = log.SelfdriveState.OpenpilotState.disabled
        msg.selfdriveState.experimentalMode = False
        print("  ✓ selfdriveState message creation")
        
        msg = messaging.new_message('driverAssistance')
        msg.driverAssistance.leftLaneDeparture = False
        msg.driverAssistance.rightLaneDeparture = False
        print("  ✓ driverAssistance message creation")
        
        msg = messaging.new_message('longitudinalPlan')
        msg.longitudinalPlan.aTarget = 0.0
        msg.longitudinalPlan.shouldStop = False
        msg.longitudinalPlan.allowBrake = True
        msg.longitudinalPlan.allowThrottle = True
        print("  ✓ longitudinalPlan new fields")
        
        msg = messaging.new_message('carOutput')
        print("  ✓ carOutput message creation")
        
        return True
    except Exception as e:
        print(f"  ✗ Cereal message test failed: {e}")
        traceback.print_exc()
        return False

def test_constants() -> bool:
    """Test that constants module works."""
    try:
        from openpilot.common.constants import CV, ACCELERATION_DUE_TO_GRAVITY
        assert CV.MPH_TO_KPH == 1.609344
        assert ACCELERATION_DUE_TO_GRAVITY == 9.81
        print("  ✓ common.constants CV class")
        return True
    except Exception as e:
        print(f"  ✗ Constants test failed: {e}")
        traceback.print_exc()
        return False

def main():
    print("=" * 60)
    print("OpenPilot 0.10.3 Port Validation")
    print("=" * 60)
    
    all_passed = True
    
    print("\n[1/4] Testing core imports...")
    imports = [
        ("cereal", "Cereal base"),
        ("cereal.log", "Cereal log"),
        ("cereal.messaging", "Cereal messaging"),
        ("openpilot.common.params", "Params"),
        ("openpilot.common.conversions", "Conversions (legacy)"),
    ]
    for module, desc in imports:
        if not test_import(module, desc):
            all_passed = False
    
    print("\n[2/4] Testing constants module...")
    if not test_constants():
        all_passed = False
    
    print("\n[3/4] Testing control modules...")
    control_imports = [
        ("openpilot.selfdrive.controls.lib.ldw", "Lane Departure Warning"),
        ("openpilot.selfdrive.controls.lib.longitudinal_planner", "Longitudinal Planner"),
        ("openpilot.selfdrive.controls.lib.lateral_planner", "Lateral Planner"),
        ("openpilot.selfdrive.controls.lib.drive_helpers", "Drive Helpers"),
        ("openpilot.selfdrive.modeld.constants", "Model Constants"),
    ]
    for module, desc in control_imports:
        if not test_import(module, desc):
            all_passed = False
    
    print("\n[4/4] Testing cereal messages...")
    if not test_cereal_messages():
        all_passed = False
    
    print("\n" + "=" * 60)
    if all_passed:
        print("✓ ALL TESTS PASSED - Ready for installation")
        print("=" * 60)
        return 0
    else:
        print("✗ SOME TESTS FAILED - Fix issues before installation")
        print("=" * 60)
        return 1

if __name__ == "__main__":
    sys.exit(main())
