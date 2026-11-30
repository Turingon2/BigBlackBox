"""Build wrapper: SensorTriggerSpace.exe (--space baked in)."""
import sys
import sensor

sys.argv = [sys.argv[0], "--space"] + sys.argv[1:]
sensor.main()
