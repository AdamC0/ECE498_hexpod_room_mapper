#!/usr/bin/env python3
"""Boot-time Wi-Fi priority manager for the JetHexa robot.

The vendor image normally supports one station followed by its create_ap
fallback.  This wrapper preserves that hotspot behavior but accepts an ordered
list of station profiles from /etc/Hiwonder/hw_wifi_priority.yaml.
"""

import argparse
import logging
import os
import subprocess
import sys
import time

import yaml


DEFAULT_CONFIG = "/etc/Hiwonder/hw_wifi_priority.yaml"
VENDOR_SCRIPTS = "/home/hiwonder/hiwonder_wifi/scripts"


def load_priority_config(path):
    with open(path, "r") as stream:
        data = yaml.safe_load(stream) or {}

    networks = data.get("networks")
    if not isinstance(networks, list) or not networks:
        raise ValueError("networks must be a non-empty list")

    normalized = []
    for index, network in enumerate(networks):
        if not isinstance(network, dict):
            raise ValueError("network {} must be a mapping".format(index + 1))
        ssid = network.get("ssid")
        password = network.get("password")
        if not isinstance(ssid, str) or not ssid:
            raise ValueError("network {} has an invalid SSID".format(index + 1))
        if not isinstance(password, str) or len(password) < 8:
            raise ValueError("network {} has an invalid password".format(index + 1))
        normalized.append({"ssid": ssid, "password": password})

    timeout = data.get("timeout", 30)
    if not isinstance(timeout, int) or not 5 <= timeout <= 120:
        raise ValueError("timeout must be an integer from 5 through 120")
    return normalized, timeout


def stop_program(name):
    subprocess.run(
        ["pkill", name],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )


def select_interface(pywifi_module, name):
    interfaces = pywifi_module.PyWiFi().interfaces()
    for interface in interfaces:
        if interface.name() == name:
            return interface
    if interfaces:
        return interfaces[-1]
    raise RuntimeError("no Wi-Fi interface is available")


def connect_station(interface, pywifi_module, network, timeout, logger):
    interface.remove_all_network_profiles()
    profile = pywifi_module.Profile()
    profile.auth = pywifi_module.const.AUTH_ALG_OPEN
    profile.akm.append(pywifi_module.const.AKM_TYPE_WPA2PSK)
    profile.cipher = pywifi_module.const.CIPHER_TYPE_CCMP
    profile.ssid = network["ssid"]
    profile.key = network["password"]
    saved_profile = interface.add_network_profile(profile)

    logger.info("Trying station SSID %s", network["ssid"])
    interface.connect(saved_profile)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if interface.status() == pywifi_module.const.IFACE_CONNECTED:
            logger.info("Connected to station SSID %s", network["ssid"])
            return True
        time.sleep(1)

    interface.disconnect()
    logger.warning("Could not connect to station SSID %s", network["ssid"])
    return False


def start_hotspot(vendor_config, logger):
    ap = vendor_config.ap
    args = ["create_ap"]
    if ap.nat == "":
        args.extend(["-n", vendor_config.iface])
    else:
        args.extend([vendor_config.iface, ap.nat])
    args.extend(
        [
            "--ieee80211n",
            "--no-virt",
            "-g",
            ap.gateway,
            "--country",
            ap.country,
            "--freq-band",
            str(ap.freq_band),
            "-c",
            str(ap.channel),
            ap.ssid,
            ap.password,
        ]
    )
    logger.info("Starting fallback hotspot SSID %s", ap.ssid)
    return subprocess.call(args)


def configure_logging(log_file):
    logging.basicConfig(
        filename=log_file,
        level=logging.INFO,
        format="JetHexa WiFi - %(asctime)s - %(levelname)s - %(message)s",
    )
    return logging.getLogger("jethexa_wifi")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=DEFAULT_CONFIG)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()

    networks, timeout = load_priority_config(args.config)
    if args.check:
        print("Valid priority configuration: {} station profiles".format(len(networks)))
        return 0

    sys.path.insert(0, VENDOR_SCRIPTS)
    import pywifi
    from common import load_config

    vendor_config = load_config()
    log_file = vendor_config.log_file
    if not os.path.isabs(log_file):
        log_file = os.path.join("/home/hiwonder/hiwonder_wifi/log", log_file)
    logger = configure_logging(log_file)

    stop_program("create_ap")
    stop_program("hostapd")
    stop_program("wpa_supplicant")
    stop_program("dhclient")
    os.makedirs("/var/run/wpa_supplicant", exist_ok=True)

    supplicant = subprocess.Popen(
        ["wpa_supplicant", "-i{}".format(vendor_config.iface), "-C", "/var/run/wpa_supplicant"]
    )
    time.sleep(2)
    interface = select_interface(pywifi, vendor_config.iface)

    for network in networks:
        if connect_station(interface, pywifi, network, timeout, logger):
            subprocess.Popen(["dhclient", vendor_config.iface])
            return supplicant.wait()

    logger.warning("No configured station connected; using the fallback hotspot")
    supplicant.terminate()
    try:
        supplicant.wait(timeout=5)
    except subprocess.TimeoutExpired:
        supplicant.kill()
        supplicant.wait()
    return start_hotspot(vendor_config, logger)


if __name__ == "__main__":
    sys.exit(main())
