"""armctl-check: find the ODrive and print what armctl needs (no motion).

    armctl-check           read only
    armctl-check --clear   also clear errors and read again
"""
import sys
import time


def main() -> None:
    import odrive
    from odrive.enums import ODriveError

    def names(v):
        return [e.name for e in ODriveError if e.value & int(v)] or "none"

    print("searching USB for ODrives (5 s)...")
    try:
        d = odrive.find_any(timeout=5)
    except TimeoutError:
        print("none found. Check: 24 V on, USB-C cable, WinUSB driver (Zadig), Web GUI closed.")
        sys.exit(1)

    ax = d.axis0
    print(f"serial   : {d.serial_number:X}   <- put this in arm.toml")
    print(f"firmware : {d.fw_version_major}.{d.fw_version_minor}.{d.fw_version_revision}")
    print(f"vbus     : {d.vbus_voltage:.1f} V")
    print(f"state    : {int(ax.current_state)}  (1 = IDLE)")
    print(f"position : {ax.pos_estimate:.4f} motor turns")
    print(f"errors   : {names(ax.active_errors)}")
    print(f"disarm   : {names(ax.disarm_reason)}   <- root cause of the last motor-off")

    if "--clear" in sys.argv:
        d.clear_errors()
        time.sleep(1.0)
        print("--- after clear_errors ---")
        print(f"vbus     : {d.vbus_voltage:.1f} V")
        print(f"errors   : {names(ax.active_errors)}")
        print(f"disarm   : {names(ax.disarm_reason)}")


if __name__ == "__main__":
    main()