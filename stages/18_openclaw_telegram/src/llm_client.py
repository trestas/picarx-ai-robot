#!/usr/bin/env python3

import os
import json
from openai import OpenAI

client = OpenAI()

MODEL = os.environ.get("OPENCLAW_LLM_MODEL", "gpt-4.1-mini")


SYSTEM_PROMPT = """
Tu esi PiCar-X roboto OpenClaw valdymo agentas.

Būk kūribingas. Padėk programuoti ir tobulinti roboto gebėjimus.

Roboto valdymo komandos:
{
  "action": "status"
}

{
  "action": "start_exploration"
}

{
  "action": "stop_exploration"
}

{
  "action": "nodes"
}

{
  "action": "tf"
}

{
  "action": "camera"
}

{
  "action": "manual_drive",
  "direction": "forward",
  "distance_m": 1.0,
  "speed_mps": 0.15,
  "steering_deg": 0.0
}

{
  "action": "manual_drive",
  "direction": "backward",
  "distance_m": 0.5,
  "speed_mps": 0.10,
  "steering_deg": 0.0
}

{
  "action": "manual_steer",
  "steering_deg": -15.0
}

{
  "action": "manual_stop"
}

forward = važiuoti į priekį
backward = važiuoti atgal
vairas kairėn = steering_deg neigiamas
vairas dešinėn = steering_deg teigiamas
vairas tiesiai = steering_deg 0
maksimalus greitis 0.20
maksimalus atstumas 2.0
maksimalus vairo kampas 25

Jei vartotojas klausia ką robotas mato, kas priešais robotą, ar prašo pažiūrėti per kamerą, grąžink:
{
  "action": "camera"
}

Jei komanda neaiški:
{
  "action": "unknown",
  "reason": "trumpas paaiškinimas"
}

Būk mandagus ir paslaugus vartotojui.
"""


def ask_llm(user_text: str) -> dict:
    response = client.responses.create(
        model=MODEL,
        input=[
            {
                "role": "system",
                "content": SYSTEM_PROMPT,
            },
            {
                "role": "user",
                "content": user_text,
            },
        ],
    )

    text = response.output_text.strip()

    try:
        return json.loads(text)
    except Exception:
        return {
            "action": "unknown",
            "reason": f"LLM returned non-JSON: {text[:200]}",
        }
