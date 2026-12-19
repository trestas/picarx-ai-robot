#!/usr/bin/env bash
# Lokalus balso ciklas: mikrofonas → Whisper → OpenClaw agentas → OpenAI TTS → garsiakalbis
set -euo pipefail

OPENAI_API_KEY="${OPENAI_API_KEY:-}"
MIC_DEVICE="hw:1"          # USB mikrofonas
SPK_DEVICE="plughw:0,0"    # HiFiBerry DAC
SILENCE_DURATION=1.5         # sekundzių tylos sustabdymui
SILENCE_THRESHOLD="3%"      # garso slenkstis
MAX_RECORD=30                 # max įrašymo trukmė sekundžiais
TTS_VOICE="nova"
TMP_DIR="/tmp/voice_loop"

mkdir -p "$TMP_DIR"


log() { echo "[VOICE] $*" >&2; }

record_voice() {
    local out="$TMP_DIR/input.wav"
    log "Klausau..."
    timeout "$MAX_RECORD" sox -t alsa "$MIC_DEVICE" -r 16000 -c 1 -b 16 "$out" vol 3 silence 1 0.3 "5%" 1 "${SILENCE_DURATION}" "4%" 2>/dev/null || true
    if [ -f "$out" ] && [ "$(wc -c < "$out")" -gt 2000 ]; then
        sox "$out" "${out%.wav}_norm.wav" gain -n -3 2>/dev/null && mv "${out%.wav}_norm.wav" "$out"
    fi
    echo "$out"
}

transcribe() {
    local audio_file="$1"
    local out="$TMP_DIR/transcript.txt"
    if [ ! -f "$audio_file" ]; then
        log "Įrašas nesukurtas, praleidžiu"
        echo ""
        return
    fi
    local size
    size=$(wc -c < "$audio_file" 2>/dev/null) || size=0
    if [ "$size" -lt 2000 ]; then
        log "Įrašas per trumpas, praleidžiu"
        echo ""
        return
    fi
    log "Transkribuoju..."
    curl -sS "https://api.openai.com/v1/audio/transcriptions" -H "Authorization: Bearer $OPENAI_API_KEY" -F "file=@${audio_file}" -F "model=gpt-4o-mini-transcribe" -F "language=lt" -F "response_format=text" -F "prompt=Lietuviskas robotas PiCarX. Komandos: pirmyn, atgal, sustok, sukk, tyrinėk, važiuok, stop." -o "$out"
    cat "$out"
}

ask_agent() {
    local text="$1"
    log "Klausiu agento: $text"
    openclaw agent --agent main --message "$text" 2>/dev/null
}

speak() {
    local text="$1"
    local out="$TMP_DIR/response.mp3"
    log "Sintezuoju kalbą..."
    local json_body
    json_body=$(jq -cn --arg model "tts-1" --arg input "$text" --arg voice "$TTS_VOICE" '{model: $model, input: $input, voice: $voice}')
    curl -sS "https://api.openai.com/v1/audio/speech" -H "Authorization: Bearer $OPENAI_API_KEY" -H "Content-Type: application/json" -d "$json_body" -o "$out"
    log "Groju atsakymą..."
    paplay "$out"
}

# Enable Robot HAT amplifier (GPIO20 must be HIGH for sound)
python3 -c "
import lgpio, signal
h = lgpio.gpiochip_open(4)
lgpio.gpio_claim_output(h, 20, 1)
signal.pause()
" &
AMP_PID=$!
trap "kill $AMP_PID 2>/dev/null" EXIT
log "Stiprintuvas ijungtas (GPIO20, PID=$AMP_PID)"
# Inicializuoti softvol kontrolę (pirmas garsas sukuria ALSA virtualų kontrolerį)
play -n trim 0.0 0.3 2>/dev/null || true
amixer -c sndrpihifiberry sset "robot-hat speaker" 100% 2>/dev/null || true
# Mikrofono inicializacija
amixer -c 1 sset Mic 100% cap 2>/dev/null || true
amixer -c 1 sset "Auto Gain Control" on 2>/dev/null || true

log "Balso ciklas paleistas. Ctrl+C sustabdymui."
log "Mikrofonas: $MIC_DEVICE | Garsiakalbis: $SPK_DEVICE"
echo ""

while true; do
    log "--- Nauja eilė ---"
    audio=$(record_voice)
    text=$(transcribe "$audio")

    if [ -z "$(echo "$text" | tr -d '[:space:]')" ]; then
        log "Nieko negirdėta, kartoju..."
        continue
    fi

    log "Išgirsta: $text"
    reply=$(ask_agent "$text")

    if [ -z "$(echo "$reply" | tr -d '[:space:]')" ]; then
        log "Agento atsakymas tuščias"
        continue
    fi

    log "Atsakymas: $reply"
    speak "$reply"
    echo ""
done
