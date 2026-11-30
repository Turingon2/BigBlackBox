"""Build wrapper: SensorTriggerUSBEnter.exe (--enter --backend usb baked in)."""
import sys
import sensor

sys.argv = [sys.argv[0], "--enter", "--backend", "usb"] + sys.argv[1:]
sensor.main()
