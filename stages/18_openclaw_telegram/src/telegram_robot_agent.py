#!/usr/bin/env python3

import os
import time
import subprocess
import requests
from llm_client import ask_llm
from vision_client import describe_camera_view


BOT_TOKEN = os.environ.get("TELEGRAM_BOT_TOKEN", "")
ALLOWED_CHAT_ID = os.environ.get("TELEGRAM_ALLOWED_CHAT_ID", "")

API_URL = f"https://api.telegram.org/bot{BOT_TOKEN}"


def log(text):
    print(text, flush=True)


def send_message(text):
    log(f"[SEND] {text[:120]}")
    r = requests.post(
        f"{API_URL}/sendMessage",
        data={"chat_id": ALLOWED_CHAT_ID, "text": text},
        timeout=10,
    )
    log(f"[SEND STATUS] {r.status_code} {r.text[:200]}")


def run_cmd(cmd):
    try:
        result = subprocess.run(
            cmd,
            shell=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=20,
        )
        return result.stdout.strip() or "(empty output)"
    except Exception as e:
        return f"Command error: {e}"


def handle_command(text):
    log(f"[HANDLE] {text}")

    t = text.strip()

    if t == "/start":
        return (
            "PiCar-X OpenClaw Telegram channel active.\n\n"
            "Commands:\n"
            "/status\n"
            "/nodes\n"
            "/tf\n"
            "/start_exploration\n"
            "/stop_exploration\n"
            "/camera"
        )

#    if t == "/status":
#        return run_cmd("ros2 topic list | grep -E '/map|/scan|/odometry/filtered|/cmd_vel|/navigate_to_pose'")

    if t == "/status":
        return run_cmd(
            "echo '--- NODES ---'; "
            "ros2 node list | head -50; "
            "echo ''; "
            "echo '--- TOPICS ---'; "
            "ros2 topic list | grep -E '/map|/scan|/odometry/filtered|/cmd_vel|/navigate_to_pose|/tf' || true"
        )

    if t == "/nodes":
        return run_cmd("ros2 node list | head -50")

    if t == "/tf":
        return run_cmd("ros2 topic info /tf -v | grep 'Node name' | head -30")

    if t == "/start_exploration":
        subprocess.Popen("bash -lc '~/robot_runtime/scripts/start_exploration_mode.sh'", shell=True)
        return "Starting exploration mode..."

    if t == "/stop_exploration":
        subprocess.Popen("bash -lc '~/robot_runtime/scripts/stop_exploration_mode.sh'", shell=True)
        return "Stopping exploration mode..."

    if t == "/camera":
        try:
            return describe_camera_view()
        except Exception as e:
            return f"Kameros klaida: {e}"

    if not t.startswith("/"):
        try:
            log("[LLM] asking...")
            decision = ask_llm(t)
            log(f"[LLM] decision={decision}")

            action = decision.get("action", "unknown")

            if action == "status":
                return handle_command("/status")
            if action == "nodes":
                return handle_command("/nodes")
            if action == "tf":
                return handle_command("/tf")
            if action == "start_exploration":
                return handle_command("/start_exploration")
            if action == "stop_exploration":
                return handle_command("/stop_exploration")
            if action == "camera":
                return handle_command("/camera")

            if action == "manual_stop":
                return run_cmd(
                    "ros2 topic pub --once /cmd_drive_speed std_msgs/msg/Float32 '{data: 0.0}' && "
                    "ros2 topic pub --once /cmd_drive_steering std_msgs/msg/Float32 '{data: 0.0}'"
                )

            if action == "manual_steer":
                steering = float(decision.get("steering_deg", 0.0))
                steering = max(-25.0, min(25.0, steering))
                return run_cmd(
                    f"ros2 topic pub --once /cmd_drive_steering std_msgs/msg/Float32 '{{data: {steering}}}'"
                )

            if action == "manual_drive":
                direction = decision.get("direction", "forward")
                distance = float(decision.get("distance_m", 0.5))
                speed = float(decision.get("speed_mps", 0.10))
                steering = float(decision.get("steering_deg", 0.0))

                distance = max(0.0, min(2.0, abs(distance)))
                speed = max(0.05, min(0.20, abs(speed)))
                steering = max(-25.0, min(25.0, steering))

                if direction == "backward":
                    speed = -speed

                duration = distance / abs(speed)

                return run_cmd(
                    f"ros2 topic pub --once /cmd_drive_steering std_msgs/msg/Float32 '{{data: {steering}}}'; "
                    f"timeout {duration:.2f}s ros2 topic pub -r 10 /cmd_drive_speed std_msgs/msg/Float32 '{{data: {speed}}}'; "
                    f"ros2 topic pub --once /cmd_drive_speed std_msgs/msg/Float32 '{{data: 0.0}}'; "
                    f"ros2 topic pub --once /cmd_drive_steering std_msgs/msg/Float32 '{{data: 0.0}}'"
                )

#            return f"LLM nesuprato komandos: {decision.get('reason', 'unknown')}"
             return f"{decision}"
        except Exception as e:
            log(f"[LLM ERROR] {e}")
            return f"LLM klaida: {e}"

    return "Unknown command. Send /start"


def main():
    log("=== Telegram agent boot ===")
    log(f"BOT_TOKEN set: {bool(BOT_TOKEN)}")
    log(f"ALLOWED_CHAT_ID: {ALLOWED_CHAT_ID}")

    if not BOT_TOKEN or not ALLOWED_CHAT_ID:
        log("Missing TELEGRAM_BOT_TOKEN or TELEGRAM_ALLOWED_CHAT_ID")
        return

    send_message("PiCar-X Telegram agent started.")

    offset = None

    while True:
        try:
            params = {"timeout": 30}
            if offset is not None:
                params["offset"] = offset

            log("[POLL] waiting...")
            response = requests.get(f"{API_URL}/getUpdates", params=params, timeout=40)
            log(f"[POLL STATUS] {response.status_code}")

            data = response.json()

            for update in data.get("result", []):
                offset = update["update_id"] + 1

                message = update.get("message", {})
                chat = message.get("chat", {})
                chat_id = str(chat.get("id", ""))
                text = message.get("text", "")

                log(f"[UPDATE] chat_id={chat_id} text={text}")

                if chat_id != str(ALLOWED_CHAT_ID):
                    log("[SKIP] unauthorized chat")
                    continue

                if not text:
                    continue

                reply = handle_command(text)
                send_message(reply[:3500])

        except Exception as e:
            log(f"[MAIN ERROR] {e}")
            time.sleep(5)


if __name__ == "__main__":
    main()
