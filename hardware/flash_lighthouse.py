#!/usr/bin/env python3
"""
SwarmLab / SwarmLab Lyon SwarmLab — One-Click Lighthouse Config Flasher
Scans for a Crazyflie / Bolt address across radio channels, flashes & persists
the given Lighthouse V2 config.yaml (4-BS or 16-BS firmware), verifies readback,
and optionally migrates the drone to radio channel 80.
"""

import argparse
import logging
import os
import sys
import threading
import time

logging.getLogger("cflib.crazyflie.log").setLevel(logging.ERROR)

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.mem import LighthouseMemHelper, MemoryElement
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.localization import LighthouseConfigFileManager, LighthouseConfigWriter
from cflib.utils.power_switch import PowerSwitch


def resolve_uri(addr_str):
    s = addr_str.strip()
    if s.startswith("radio://"):
        return s, None
    s_clean = s.lstrip("0x").lstrip("0X")
    if "/" in s_clean:
        ch, a = s_clean.split("/", 1)
        a = a.lstrip("0x").lstrip("0X").upper()
        return f"radio://0/{ch}/2M/{a}", int(a, 16)
    addr_hex = s_clean.upper()
    addr_int = int(addr_hex, 16)
    print(f"[SCAN] Searching all radio channels for address 0x{addr_hex}...")
    found = cflib.crtp.scan_interfaces(addr_int)
    if found:
        uri = found[0][0]
        print(f"[FOUND] {uri}")
        return uri, addr_int
    # Fallback try default channel 80 directly
    fallback = f"radio://0/80/2M/{addr_hex}"
    print(f"[SCAN] Not seen in scan; attempting direct connect to {fallback}...")
    return fallback, addr_int


def flash_drone(addr_str, config_path, set_ch80=False):
    if not os.path.exists(config_path):
        print(f"[ERROR] Config file not found: {config_path}")
        return 1

    cflib.crtp.init_drivers()
    uri, addr_int = resolve_uri(addr_str)

    print(f"[CONNECT] Opening link to {uri}...")
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        cf.log.reset()
        time.sleep(0.25)

        lh_deck = cf.param.get_value("deck.bcLighthouse4")
        print(f"[INFO] deck.bcLighthouse4 = {lh_deck}")
        if str(lh_deck) == "0":
            print("[WARNING] Lighthouse deck not detected (deck.bcLighthouse4 == 0)!")

        geos, calibs, sys_type = LighthouseConfigFileManager.read(config_path)
        print(f"[CONFIG] Loaded {os.path.basename(config_path)} | systemType={sys_type} | BS={list(geos.keys())}")

        if sys_type is not None:
            cf.param.set_value("lighthouse.systemType", sys_type)
            time.sleep(0.4)

        ev = threading.Event()
        res = {}

        def on_stored(ok):
            res["ok"] = ok
            ev.set()

        print("[FLASH] Writing & persisting Lighthouse geometry/calibration (4-BS mode)...")
        LighthouseConfigWriter(cf, nr_of_base_stations=4).write_and_store_config(on_stored, geos=geos, calibs=calibs)
        ev.wait(12.0)
        if not res.get("ok"):
            print("[FLASH] Retrying in 16-BS mode...")
            ev.clear()
            res.clear()
            LighthouseConfigWriter(cf, nr_of_base_stations=16).write_and_store_config(on_stored, geos=geos, calibs=calibs)
            ev.wait(12.0)

        if not res.get("ok"):
            print("[ERROR] Failed to persist Lighthouse config (is_stored = False).")
            return 2

        print("[OK] Lighthouse configuration persisted cleanly (is_stored = True)!")

        # Readback verification
        helper = LighthouseMemHelper(cf)
        ev2 = threading.Event()
        geos_read = {}

        def on_geos(g):
            geos_read.update(g)
            ev2.set()

        helper.read_all_geos(on_geos)
        ev2.wait(5.0)
        for k in sorted(geos_read.keys()):
            if geos_read[k].valid:
                print(f"  [VERIFIED BS {k}] origin={[round(v, 3) for v in geos_read[k].origin]}")

        # Quick live telemetry check
        cf.param.set_value("kalman.resetEstimation", "1")
        time.sleep(0.1)
        cf.param.set_value("kalman.resetEstimation", "0")
        time.sleep(0.8)

        samples = []
        lg = LogConfig(name="LHVerify", period_in_ms=200)
        lg.add_variable("stateEstimate.x", "float")
        lg.add_variable("stateEstimate.y", "float")
        lg.add_variable("stateEstimate.z", "float")
        lg.add_variable("lighthouse.status", "uint8_t")
        lg.add_variable("lighthouse.bsActive", "uint16_t")
        lg.add_variable("pm.vbat", "float")
        lg.data_received_cb.add_callback(lambda ts, d, lc: samples.append(d))
        cf.log.add_config(lg)
        lg.start()
        time.sleep(1.0)
        lg.stop()
        if samples:
            d = samples[-1]
            print(
                f"[LIVE] pos=({d['stateEstimate.x']:+.3f}, {d['stateEstimate.y']:+.3f}, {d['stateEstimate.z']:+.3f}) "
                f"| status={d['lighthouse.status']} | bsActive=0x{d['lighthouse.bsActive']:x} | vbat={d['pm.vbat']:.2f}V"
            )

        # Optional: switch radio channel to 80
        need_reboot = False
        if set_ch80:
            mems = cf.mem.get_mems(MemoryElement.TYPE_I2C)
            if mems:
                m = mems[0]
                ev_r = threading.Event()
                m.update(lambda mem: ev_r.set())
                ev_r.wait(4.0)
                if m.elements.get("radio_channel") != 80:
                    print(f"[RADIO] Switching radio_channel {m.elements.get('radio_channel')} -> 80...")
                    m.elements["radio_channel"] = 80
                    ev_w = threading.Event()
                    m.write_data(lambda mem, addr: ev_w.set())
                    ev_w.wait(4.0)
                    need_reboot = True
                else:
                    print("[RADIO] Already on channel 80.")

    if need_reboot:
        print("[REBOOT] Rebooting drone over-the-air so channel 80 takes effect...")
        ps = PowerSwitch(uri)
        ps.stm_power_cycle()
        ps.close()
        time.sleep(2.5)
        if addr_int is not None:
            print("[VERIFY] Scan after reboot:", cflib.crtp.scan_interfaces(addr_int))

    print("\n[DONE] Drone is flashed and ready to fly!")
    return 0


def main():
    parser = argparse.ArgumentParser(description="Flash & verify Lighthouse V2 config onto a Crazyflie/Bolt.")
    parser.add_argument("--addr", required=True, help="Drone hex address or URI (e.g. b2, 9, 70/9, radio://0/80/2M/B2)")
    parser.add_argument("--config", default=None, help="Path to Lighthouse config.yaml")
    parser.add_argument("--set-ch80", action="store_true", help="Also move drone to radio channel 80 and reboot")
    args = parser.parse_args()

    cfg = args.config
    if not cfg:
        cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "lighthouse_example.yaml")
    sys.exit(flash_drone(args.addr, cfg, set_ch80=args.set_ch80))


if __name__ == "__main__":
    main()
