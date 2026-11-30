#!/usr/bin/env python3
"""
sensor_trigger.py -- read the CH340 sensor black box and react to its pulses
=============================================================================
The box (WCH CH340, USB 1a86:7523) signals by pulsing the RS-232 line CTS
(seen in xcount.pcapng and live as modem-status bytes 9f ee <-> 9e ee).

Modes (pick one):
  --normal   print "sensor activated" on every sensor pulse        (default)
  --debug    additionally dump every raw modem-status poll
  --enter    like --normal, but also press ENTER on the keyboard on every pulse
             (needs pynput: pip install pynput  -- or xdotool on X11)

Backend:
  --backend auto|serial|usb   (default auto = serial port if present, else raw USB)
  --port COM3                force a specific port (default: auto-detect by USB ID)

Examples:
  python sensor_trigger.py                          # normal, auto backend + auto port
  python sensor_trigger.py --debug                  # raw status dump + events
  python sensor_trigger.py --enter                  # prints + presses Enter
  python sensor_trigger.py --backend usb --debug
  python sensor_trigger.py --port COM3

Windows notes:
  - The serial backend is recommended (CH340 driver creates COMx).
  - Auto-detection scans COM ports for VID 1a86 / PID 7523.
  - The CH340 driver must be installed once on each machine.

Build a Windows exe with PyInstaller (build ON Windows):
  pip install pyinstaller pyserial pynput
  pyinstaller --onefile --name SensorTrigger sensor_trigger.py
  -> dist\SensorTrigger.exe

Linux notes:
  - usb backend detaches the ch341 kernel driver while running and re-attaches
    it on exit; if /dev/ttyUSB0 is missing, replug the box once.
  - pynput needs X11 (not Wayland); xdotool is the X11 fallback.
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import time

VID, PID = 0x1A86, 0x7523            # WCH CH340
REQ_READ_REG, REQ_WRITE_REG = 0x95, 0x9A
REQ_MODEM_CTRL = 0xA4
CH341_BIT_RTS, CH341_BIT_DTR = 1 << 6, 1 << 5
MS_CTS_ON = 0x10                     # Windows encoding of CTS (byte1 bit 0x10)
DEBOUNCE = 0.010                     # xnsw.ini [ExternalControl] SkipBounce = 10 ms
POLL_INTERVAL = 0.001                # CH340 interrupt EP fires every 1 ms


def detect_port():
    """Cross-platform: find the CH340's serial port by USB VID/PID."""
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.vid == VID and p.pid == PID:
                return p.device        # "COM3" on Windows, "/dev/ttyUSB0" on Linux
    except Exception:
        pass
    return None


def resolve_port(port):
    """Return a usable port: the requested one if valid, else auto-detect."""
    if port:
        if port.lower().startswith("com") or os.path.exists(port):
            return port               # Windows COMx never exists as a file path
    det = detect_port()
    if det:
        return det
    cands = (sorted(glob.glob("/dev/serial/by-id/*1a86*"))
             + sorted(glob.glob("/dev/serial/by-id/*usb*"))
             + sorted(glob.glob("/dev/ttyUSB*")))
    if cands:
        print(f"note: no port given, using {cands[0]} instead", file=sys.stderr)
        return cands[0]
    return None


class SerialBackend:
    name = "serial"

    def __init__(self, port):
        try:
            import serial
        except ImportError:
            sys.exit("pyserial missing for THIS interpreter - run: python -m pip install pyserial")
        port = resolve_port(port)
        if not port:
            raise RuntimeError("no CH340 (1a86:7523) serial port found - is the box plugged in?")
        self.ser = serial.Serial(port, 9600, timeout=0.1)
        self.ser.rts = True   # the box loops RTS(pin7) -> CTS(pin8); drive outputs on
        self.ser.dtr = True

    def poll(self):
        s = self.ser
        return {"raw": None, "cts": bool(s.cts), "dsr": bool(s.dsr),
                "ri": bool(s.ri), "cd": bool(s.cd), "win_cts": None, "ch341_cts": None}

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class UsbBackend:
    name = "usb"

    def __init__(self):
        try:
            import usb.core
            import usb.util
            self.usb_core, self.usb_util = usb.core, usb.util
        except ImportError:
            sys.exit("pyusb missing for THIS interpreter - run: python -m pip install pyusb\n"
                      "(plus libusb-1.0, e.g. sudo apt install libusb-1.0-0)")
        self.dev = None

    def open(self):
        """(Re)open the CH340. Returns False while the box is unplugged."""
        dev = self.usb_core.find(idVendor=VID, idProduct=PID)
        if dev is None:
            return False
        try:
            dev.detach_kernel_driver(0)          # free from ch341 driver (Linux)
        except Exception:
            pass                                  # not applicable on Windows
        try:
            dev.set_configuration()
            self.usb_util.claim_interface(dev, 0)
        except self.usb_core.USBError as e:
            if getattr(e, "errno", None) == 13:  # EACCES
                sys.exit("USB access denied - add the udev rule:\n"
                         '  echo \'SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="7523", MODE=="0666"\' \\\n'
                         "    | sudo tee /etc/udev/rules.d/99-ch340.rules\n"
                         "  sudo udevadm control --reload-rules && sudo udevadm trigger\n"
                         "then unplug/replug the box, or run with: sudo .venv/bin/python sensor_trigger.py ...")
            raise
        # force RTS+DTR on, like xnsw_special.exe (MODEM_CTRL 0xA4, wValue = ~control)
        dev.ctrl_transfer(0x40, REQ_MODEM_CTRL, (~(CH341_BIT_RTS | CH341_BIT_DTR)) & 0xFFFF, 0)
        self.dev = dev
        return True

    def poll(self):
        """One status read. Returns None if the box was unplugged (errno 19)."""
        try:
            st = bytes(self.dev.ctrl_transfer(0xC0, REQ_READ_REG, 0x0706, 0, 2))
            self.dev.ctrl_transfer(0x40, REQ_WRITE_REG, 0x2727, 0)  # ack event
        except self.usb_core.USBError as e:
            if getattr(e, "errno", None) == 19:  # ENODEV: disconnected
                return None
            raise
        msr = (~st[0]) & 0x0F        # kernel ch341 encoding: CTS=1 DSR=2 RI=4 CD=8
        return {"raw": st.hex(), "win_cts": bool(st[1] & MS_CTS_ON),
                "ch341_cts": bool(msr & 0x01),
                "cts": bool(st[1] & MS_CTS_ON) or bool(msr & 0x01),
                "dsr": bool(msr & 0x02), "ri": bool(msr & 0x04), "cd": bool(msr & 0x08)}

    def close(self):
        if self.dev is None:
            return
        try:
            self.usb_util.release_interface(self.dev, 0)
        except Exception:
            pass
        try:
            self.dev.attach_kernel_driver(0)  # give it back so /dev/ttyUSB* works again
        except Exception:
            pass
        try:
            self.usb_util.dispose_resources(self.dev)
        except Exception:
            pass
        self.dev = None


def make_key_presser(pynput_key_name, xdotool_key):
    """Return a function that presses the given key, or (None, reason)."""
    try:
        from pynput.keyboard import Controller, Key
        key = getattr(Key, pynput_key_name)
        kb = Controller()

        def press():
            kb.press(key)
            kb.release(key)
        return press, "pynput"
    except ImportError:
        pass
    if shutil.which("xdotool"):
        return (lambda: subprocess.run(["xdotool", "key", xdotool_key],
                                        check=False)), "xdotool"
    return None, None


def make_enter_presser():
    return make_key_presser("enter", "Return")


def make_space_presser():
    return make_key_presser("space", "space")


def make_space_presser():
    """Return a function that presses Space, or (None, reason)."""
    try:
        from pynput.keyboard import Controller, Key
        kb = Controller()

        def press():
            kb.press(Key.space)
            kb.release(Key.space)
        return press, "pynput"
    except ImportError:
        pass
    if shutil.which("xdotool"):
        return (lambda: subprocess.run(["xdotool", "key", "Return"], check=False)), "xdotool"
    return None, None


def open_backend(args):
    if args.backend in ("auto", "serial"):
        try:
            be = SerialBackend(args.port)
            if args.backend == "auto" or args.debug:
                print(f"backend: serial ({be.ser.name})", file=sys.stderr)
            return be
        except Exception as e:
            if args.backend == "serial":
                sys.exit(f"cannot open serial port {args.port!r}: {e}\n"
                         "The /dev/ttyUSB* node disappears when the box is unplugged or while the\n"
                         "ch341 driver is detached (e.g. after a usb-backend run). Replug the box once,\n"
                         "or use --backend usb (works without the serial driver).")
            print(f"serial backend unavailable ({e}); falling back to raw usb", file=sys.stderr)
    be = UsbBackend()
    if not be.open():
        sys.exit(f"CH340 (1a86:7523) not found - is the box plugged in? (lsusb | grep 1a86)")
    if args.debug:
        print("backend: usb (raw CH340 control transfers)", file=sys.stderr)
    return be


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--normal", action="store_true", help="print 'sensor activated' per pulse (default)")
    g.add_argument("--debug", action="store_true", help="dump every raw modem-status poll + events")
    g.add_argument("--enter", action="store_true", help="also press ENTER on each pulse (pynput/xdotool)")
    g.add_argument("--space", action="store_true",
                   help="also press SPACE on each pulse (pynput/xdotool)")
    ap.add_argument("--backend", choices=["auto", "serial", "usb"], default="auto")
    ap.add_argument("--port", default=None,
                    help="force a port (e.g. COM3); default: auto-detect the CH340 by USB ID")
    args = ap.parse_args()
    mode = ("debug" if args.debug else
        "enter" if args.enter else
        "space" if args.space else
        "normal")

    press = None
    if mode in ("enter", "space"):
        press, how = make_enter_presser() if mode == "enter" else make_space_presser()
        if press is None:
            print("warning: no keyboard injection available - install pynput "
                  "(python -m pip install pynput) or xdotool; continuing without key presses",
                  file=sys.stderr)
        else:
            keyname = "ENTER" if mode == "enter" else "SPACE"
            print(f"keyboard injection via {how}: {keyname} will be pressed on each sensor pulse",
                  file=sys.stderr)

    be = open_backend(args)
    print(f"mode={mode} backend={be.name} - watching CTS (debounce {DEBOUNCE * 1000:.0f} ms), Ctrl-C to stop",
          file=sys.stderr)

    last = None          # None until first poll
    last_change = 0.0
    events = 0
    disconnected = False
    try:
        while True:
            if be.name == "usb" and be.dev is None:
                # box was unplugged: wait for replug
                if not disconnected:
                    print("box disconnected - waiting for replug...", file=sys.stderr)
                    disconnected = True
                if be.open():
                    disconnected = False
                    print("box reconnected", file=sys.stderr)
                else:
                    time.sleep(0.5)
                    continue
            p = be.poll()
            if p is None:    # usb backend: ENODEV
                be.dev = None
                continue
            if args.debug:
                if p["raw"]:
                    print(f"status={p['raw']}  CTS={int(p['cts'])}  "
                          f"(win-enc CTS={int(p['win_cts'])}, ch341-enc CTS={int(p['ch341_cts'])} "
                          f"DSR={int(p['dsr'])} RI={int(p['ri'])} CD={int(p['cd'])})")
                else:
                    print(f"cts={int(p['cts'])} dsr={int(p['dsr'])} ri={int(p['ri'])} cd={int(p['cd'])}")
            now = time.monotonic()
            if last is None:
                last, last_change = p["cts"], now
            elif p["cts"] != last and (now - last_change) >= DEBOUNCE:
                last, last_change = p["cts"], now
                if p["cts"]:  # rising edge = sensor activated
                    events += 1
                    if mode == "debug":
                        print(f"{now:12.3f}  sensor activated (event #{events})")
                    else:
                        print("sensor activated")
                    if press:
                        press()
            time.sleep(POLL_INTERVAL)
    except KeyboardInterrupt:
        pass
    finally:
        be.close()
        print(f"stopped after {events} sensor event(s)", file=sys.stderr)


if __name__ == "__main__":
    main()
