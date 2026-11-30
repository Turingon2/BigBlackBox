"""Build wrapper: SensorTriggerEnter.exe (--enter baked in)."""
import sys
import sensor

sys.argv = [sys.argv[0], "--enter"] + sys.argv[1:]
sensor.main()
