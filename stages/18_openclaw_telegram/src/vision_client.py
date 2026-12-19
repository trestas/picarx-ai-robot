#!/usr/bin/env python3

import os
import base64
import subprocess
from openai import OpenAI


MODEL = os.environ.get("OPENCLAW_VISION_MODEL", "gpt-4.1-mini")
IMAGE_PATH = "/tmp/openclaw_camera.jpg"


def capture_camera_image():
    cmd = (
        "rpicam-still "
        "-o /tmp/openclaw_camera.jpg "
        "--width 640 "
        "--height 480 "
        "--timeout 1000 "
        "--nopreview"
    )

    result = subprocess.run(
        cmd,
        shell=True,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=10,
    )

    if result.returncode != 0:
        raise RuntimeError(result.stdout)

    if not os.path.exists(IMAGE_PATH):
        raise RuntimeError("Camera image was not created")

    return IMAGE_PATH


def image_to_base64(path):
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode("utf-8")


def describe_camera_view(question="Ką matai per roboto kamerą?"):
    image_path = capture_camera_image()
    image_b64 = image_to_base64(image_path)

    client = OpenAI()

    response = client.responses.create(
        model=MODEL,
        input=[
            {
                "role": "user",
                "content": [
                    {
                        "type": "input_text",
                        "text": (
                            "Tu matai PiCar-X roboto kameros kadrą. "
                            "Atsakyk lietuviškai, trumpai ir praktiškai. "
                            "Aprašyk matomus objektus, kliūtis, duris, koridorių, "
                            "galimą važiavimo kryptį. "
                            f"Klausimas: {question}"
                        ),
                    },
                    {
                        "type": "input_image",
                        "image_url": f"data:image/jpeg;base64,{image_b64}",
                    },
                ],
            }
        ],
    )

    return response.output_text.strip()
