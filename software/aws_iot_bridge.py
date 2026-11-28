"""
aws_iot_bridge.py
=============================================================================
Hierarchical Cloud-Edge Orchestration: AWS IoT Core Live Telemetry Bridge
-----------------------------------------------------------------------------
Streams real-time rover telemetry directly to AWS IoT Core topic:
    'rover/telemetry'
and subscribes to remote commands on:
    'rover/command'

Uses standard paho-mqtt with mutual TLS (mTLS) authentication.
=============================================================================
"""

import os
import sys
import time
import json
import re
import glob
import ssl
import argparse

try:
    import serial
except ImportError:
    serial = None

try:
    import paho.mqtt.client as mqtt
except ImportError:
    print("[ERROR] paho-mqtt not installed. Run: pip install paho-mqtt")
    sys.exit(1)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CERTS_DIR = os.path.join(BASE_DIR, 'certs')
CONFIG_PATH = os.path.join(BASE_DIR, 'aws_config.json')
TELEMETRY_DATA_PATH = os.path.join(BASE_DIR, 'real_telemetry_parsed.json')


def load_aws_config():
    """Load endpoint and cert names from aws_config.json if available."""
    if os.path.exists(CONFIG_PATH):
        try:
            with open(CONFIG_PATH, 'r') as f:
                return json.load(f)
        except Exception:
            pass
    return {}


def save_aws_config(config):
    """Save config to aws_config.json for easy reuse."""
    with open(CONFIG_PATH, 'w') as f:
        json.dump(config, f, indent=4)


def auto_detect_certs():
    """Automatically find AWS certificates in the certs/ directory."""
    ca_files = glob.glob(os.path.join(CERTS_DIR, "*RootCA*.pem")) + glob.glob(os.path.join(CERTS_DIR, "root-CA*.crt"))
    cert_files = glob.glob(os.path.join(CERTS_DIR, "*certificate.pem.crt")) + glob.glob(os.path.join(CERTS_DIR, "*.cert.pem"))
    key_files = glob.glob(os.path.join(CERTS_DIR, "*private.pem.key")) + glob.glob(os.path.join(CERTS_DIR, "*.private.key"))

    ca_path = ca_files[0] if ca_files else os.path.join(CERTS_DIR, "AmazonRootCA1.pem")
    cert_path = cert_files[0] if cert_files else None
    key_path = key_files[0] if key_files else None

    return ca_path, cert_path, key_path


def parse_telemetry_line(line):
    """
    Parses rover HUD format:
    [IEEE-ROVER] L: 56.9 C: 16.2 R:200.0 cm | HAZARD_BOOST(240M) | AI:FORWARD(62%) | EXEC:RIGHT [SHIELD_INTERVENE] | I:2154.2mA
    """
    if '[IEEE-ROVER]' not in line:
        return None

    match_dist = re.search(r'L:\s*([\d\.]+)\s+C:\s*([\d\.]+)\s+R:\s*([\d\.]+)', line)
    match_cur = re.search(r'I:\s*([\-\d\.]+)mA', line)
    match_exec = re.search(r'EXEC:([A-Z_]+)', line)
    match_ai = re.search(r'AI:([A-Z_]+)\((\d+)%\)', line)
    is_shield = '[SHIELD_INTERVENE]' in line
    is_clear = 'CLEAR_THROT' in line

    if match_dist and match_cur:
        payload = {
            "device_id": "esp32-rover-01",
            "timestamp_ms": int(time.time() * 1000),
            "sensors": {
                "left_cm": float(match_dist.group(1)),
                "center_cm": float(match_dist.group(2)),
                "right_cm": float(match_dist.group(3))
            },
            "current_mA": abs(float(match_cur.group(1))),
            "est_power_mW": abs(float(match_cur.group(1))) * 3.3 + 120.0,
            "cognitive_state": "CLEAR_THROTTLED" if is_clear else "HAZARD_BOOST",
            "cpu_mhz": 80 if is_clear else 240,
            "action": {
                "ai_suggested": match_ai.group(1) if match_ai else "FORWARD",
                "ai_confidence_pct": int(match_ai.group(2)) if match_ai else 0,
                "authoritative_exec": match_exec.group(1) if match_exec else "FORWARD",
                "shield_intervened": is_shield
            }
        }
        return payload
    return None


def on_connect(client, userdata, flags, rc, properties=None):
    if rc == 0:
        print("\n[AWS IoT Core] \033[92mSUCCESS: Connected to AWS IoT Core MQTT Broker!\033[0m")
        client.subscribe("rover/command", qos=1)
        print("[AWS IoT Core] Subscribed to downlink command topic: 'rover/command'")
        print("[AWS IoT Core] Publishing uplink telemetry topic:    'rover/telemetry'\n")
    else:
        print(f"\n[AWS IoT Core ERROR] Connection failed with result code {rc}")


def on_message(client, userdata, msg):
    print(f"\n[AWS CLOUD COMMAND RECEIVED] Topic: {msg.topic} -> Payload: {msg.payload.decode('utf-8')}")


def main():
    parser = argparse.ArgumentParser(description="AWS IoT Core Bridge for ESP32 Rover")
    parser.add_argument("--endpoint", help="AWS IoT ATS Data Endpoint (e.g., xxxxx-ats.iot.us-east-1.amazonaws.com)")
    parser.add_argument("--port", default="COM5", help="Serial COM Port (default: COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--sim", action="store_true", help="Stream real empirical telemetry directly (useful while rover battery is charging)")
    args = parser.parse_args()

    print("=" * 70)
    print("   IEEE ROVER: AWS IOT CORE MQTT CLOUD TELEMETRY BRIDGE")
    print("=" * 70)

    config = load_aws_config()
    endpoint = args.endpoint or config.get("endpoint")

    if not endpoint:
        print("\nEnter your AWS IoT Data Endpoint:")
        print("(Find in AWS Console -> AWS IoT Core -> Settings -> 'Device data endpoint')")
        print("Example: a3xxxxxxxxxx-ats.iot.ap-south-1.amazonaws.com")
        try:
            endpoint = input("AWS IoT Endpoint: ").strip()
        except EOFError:
            endpoint = ""
        if endpoint:
            config["endpoint"] = endpoint
            save_aws_config(config)

    if not endpoint:
        print("[ERROR] An AWS IoT Endpoint is required to connect to AWS IoT Core.")
        print("You can also run with --help or specify --endpoint.")
        sys.exit(1)

    ca_path, cert_path, key_path = auto_detect_certs()

    print(f"\n  AWS Endpoint   : {endpoint}")
    print(f"  Port           : 8883 (MQTTS)")
    print(f"  Root CA        : {ca_path} ({'Found' if os.path.exists(ca_path) else 'Missing'})")
    print(f"  Device Cert    : {cert_path} ({'Found' if cert_path and os.path.exists(cert_path) else 'Missing'})")
    print(f"  Private Key    : {key_path} ({'Found' if key_path and os.path.exists(key_path) else 'Missing'})")

    if not cert_path or not key_path:
        print("\n\033[93m[NOTICE] Certificate or Private Key file not found in 'certs/' folder!\033[0m")
        print("Please copy your downloaded AWS IoT certificate and private key files into:")
        print(f"  -> {CERTS_DIR}")
        print("Expected file names: *.certificate.pem.crt and *.private.pem.key")
        sys.exit(1)

    # Initialize Paho MQTT with TLS Mutual Auth
    try:
        # Paho v2 callback API
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="ESP32_Autonomous_Rover_01")
    except Exception:
        client = mqtt.Client(client_id="ESP32_Autonomous_Rover_01")

    client.on_connect = on_connect
    client.on_message = on_message

    # Configure mTLS with AWS Root CA and Device Certificates
    context = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=ca_path)
    context.load_cert_chain(certfile=cert_path, keyfile=key_path)
    client.tls_set_context(context)

    print("\n[CONNECTING] Establishing secure TLS 1.2 connection to AWS IoT Core...")
    try:
        client.connect(endpoint, 8883, keepalive=60)
        client.loop_start()
        time.sleep(1.5)
    except Exception as e:
        print(f"[CONNECTION ERROR] Failed to connect to AWS IoT Core: {e}")
        sys.exit(1)

    # Stream Telemetry
    if args.sim:
        print("\n[MODE] Streaming Empirical Telemetry to AWS IoT Core (Rover Simulator Mode)...")
        if os.path.exists(TELEMETRY_DATA_PATH):
            with open(TELEMETRY_DATA_PATH, 'r') as f:
                telemetry_samples = json.load(f)
        else:
            telemetry_samples = []

        print(f"[INFO] Streaming {len(telemetry_samples)} hardware telemetry packets at 2 Hz...")
        try:
            for idx, sample in enumerate(telemetry_samples):
                payload = {
                    "device_id": "esp32-rover-01",
                    "sample_index": idx,
                    "timestamp_ms": int(time.time() * 1000),
                    "sensors": {
                        "left_cm": sample.get("L", 200.0),
                        "center_cm": sample.get("C", 200.0),
                        "right_cm": sample.get("R", 200.0)
                    },
                    "current_mA": abs(sample.get("I", 1800.0)),
                    "cognitive_state": sample.get("state", "HAZARD_BOOST"),
                    "action": {
                        "authoritative_exec": sample.get("exec", "FORWARD"),
                        "shield_intervened": sample.get("shield", False)
                    }
                }
                client.publish("rover/telemetry", json.dumps(payload), qos=1)
                print(f"[AWS UPLINK #{idx+1}] C: {payload['sensors']['center_cm']:.1f}cm | I: {payload['current_mA']:.1f}mA | Exec: {payload['action']['authoritative_exec']}")
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\n[STOP] Telemetry stream stopped.")
    else:
        # Live Serial Stream from ESP32 COM Port
        if serial is None:
            print("[ERROR] pyserial is not installed. Please run: pip install pyserial")
            sys.exit(1)

        print(f"\n[MODE] Reading live serial from {args.port} @ {args.baud} baud...")
        print("Make sure Arduino IDE Serial Monitor is closed so this bridge can read the COM port.\n")

        try:
            ser = serial.Serial(args.port, args.baud, timeout=1)
            print(f"[SERIAL] Successfully opened {args.port}! Listening for [IEEE-ROVER] telemetry frames...")
        except Exception as e:
            print(f"[SERIAL ERROR] Could not open {args.port}: {e}")
            print("Tip: If the rover battery is dead and charging, run with '--sim' to stream empirical testbed telemetry directly to AWS:")
            print("   python aws_iot_bridge.py --sim")
            client.loop_stop()
            client.disconnect()
            sys.exit(1)

        try:
            count = 0
            while True:
                raw_line = ser.readline().decode('utf-8', errors='ignore').strip()
                if not raw_line:
                    continue

                payload = parse_telemetry_line(raw_line)
                if payload:
                    count += 1
                    client.publish("rover/telemetry", json.dumps(payload), qos=1)
                    print(f"[AWS UPLINK #{count}] C: {payload['sensors']['center_cm']:5.1f}cm | I: {payload['current_mA']:6.1f}mA | State: {payload['cognitive_state']:15s} | Exec: {payload['action']['authoritative_exec']}")

        except KeyboardInterrupt:
            print("\n[STOP] Bridge stopped by user.")
        finally:
            ser.close()

    client.loop_stop()
    client.disconnect()
    print("[AWS IoT Core] Disconnected cleanly.")


if __name__ == "__main__":
    main()
