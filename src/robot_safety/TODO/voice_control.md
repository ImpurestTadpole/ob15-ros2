# Voice Interface

Voice command pipeline: wake word → STT → intent parsing (LLM) → skill executor → TTS response. The LLM is the only part that needs significant compute; everything else is plumbing.

> **Build this last (Phase 6).** Voice is a frontend over the skill executor. Until skills work via direct invocation, voice gives you nothing but more failure modes.

---

## The Stack

```
Microphone → Wake Word → Speech-to-Text → Intent Parser (LLM) → Skill Executor
                                                                       │
Speaker  ←   Text-to-Speech   ←   Response Generator   ←   Task Status
```

| Layer | What | Where | Compute |
|---|---|---|---|
| Wake word | openWakeWord | Jetson CPU | <1% |
| STT | whisper.cpp `base.en-q5_0` | Jetson CPU | spikes during transcription |
| VAD | Silero VAD | Jetson CPU | minimal |
| Intent parser | Qwen2.5-3B-Instruct 4-bit (or reuse Molmo2-ER) | 3090 Ti | ~2GB VRAM |
| TTS | Piper `en_US-amy-medium` | Jetson CPU | minimal |

---

## Model Selections (Final)

### Wake Word: openWakeWord

- Open source, free, runs on Jetson CPU at near-zero cost
- ONNX models, native ARM
- Stock model `hey_jarvis_v0.1.onnx` (5MB) — use this first
- Custom wake word training takes ~30 min recording + few hours training
- Threshold default 0.55; tune up if false-triggers, down if missed
- **Skip Picovoice Porcupine** (commercial license), **skip Snowboy** (abandoned)

### STT: whisper.cpp

| Model | Size | Speed on Jetson | Use case |
|---|---|---|---|
| `tiny.en` | 75MB | <1s for 5s audio | Avoid — too inaccurate |
| `base.en` | 150MB | ~1.5s for 5s audio | **Recommended default** |
| `small.en` | 500MB | ~3s for 5s audio | If `base.en` insufficient |
| `medium.en` | 1.5GB | ~8s for 5s audio | Too slow |

Use `q5_0` quantization. Don't use `q4` — accuracy drops noticeably. Beam size 5 is the sweet spot.

```bash
# Download
cd /home/robot/audio_models/whisper
wget https://huggingface.co/ggerganov/whisper.cpp/resolve/main/ggml-base.en-q5_0.bin

# Invoke
whisper-cli -m ggml-base.en-q5_0.bin -f input.wav \
    --no-timestamps --threads 4 --beam-size 5 --language en --output-txt
```

### VAD: Silero VAD

After wake word triggers, VAD determines when speech ends so you don't record fixed 5-second windows.

```python
import torch
model, utils = torch.hub.load(
    repo_or_dir='snakers4/silero-vad',
    model='silero_vad', onnx=True,
)
def is_speech(audio_chunk_int16, sample_rate=16000):
    audio_float = audio_chunk_int16.astype(np.float32) / 32768.0
    audio_tensor = torch.from_numpy(audio_float)
    return model(audio_tensor, sample_rate).item() > 0.5
```

Flow: wake → record → check VAD per 100ms chunk → stop after 800ms silence or 8s max.

### Intent Parser: Reuse Molmo2-ER OR Qwen2.5-3B-Instruct

**If Molmo2-ER is already running** for visual planning: reuse it for text-only intent parsing. Loading two LLMs on 3090 Ti is wasteful.

**Otherwise**: Qwen2.5-3B-Instruct, 4-bit via bitsandbytes (NF4). ~2GB VRAM. Fast inference (~200-400ms). Strong JSON output.

Don't use Llama-3.2-3B-Instruct (comparable to Qwen, either works); don't use Phi-3-mini (slightly bigger); don't use 7B+ (overkill); don't use API models (introduces network dependency, ongoing cost — unsuitable for offline robot).

The system prompt matters more than model choice:

```python
INTENT_PARSER_SYSTEM_PROMPT = """You parse robot commands into JSON. Output ONLY a valid JSON object.

Skills (must be one of):
- "navigate": move to a location
- "pick": grasp an object
- "place": put down a held object
- "fetch": pick up object and bring it somewhere
- "pickup_clothes": coordinated whole-body clothes pickup (specialty skill)
- "reach_high_shelf": coordinated whole-body shelf reach (specialty skill)
- "clear": clear objects from a surface
- "return_to_charger": navigate to charging station
- "unknown": cannot determine

Locations (must be one of, or null):
- "kitchen_counter", "dining_table", "couch", "coffee_table", "office_desk",
  "bedroom_floor", "high_shelf", "charging_station"

Output schema:
{
  "skill": "<skill>",
  "target_object": "<short description or null>",
  "source_location": "<location or null>",
  "destination": "<location or null>",
  "confidence": "high" | "medium" | "low"
}

If unclear, use "skill": "unknown" with "clarification": "<what to ask>" field.
Output ONLY the JSON. No explanation, no code fences."""
```

### TTS: Piper

| Quality | Size | Sound |
|---|---|---|
| `low` | ~30MB | Functional, clearly synthesized |
| `medium` | ~60MB | Pleasant, slight artifacts — **recommended** |
| `high` | ~100MB+ | Hard to distinguish from human |

Voice picks: `en_US-amy-medium` (friendly default), `en_US-lessac-medium` (formal), `en_GB-jenny_dioco-medium` (British alternative).

```bash
mkdir -p /home/robot/audio_models/piper
cd /home/robot/audio_models/piper
wget https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/amy/medium/en_US-amy-medium.onnx
wget https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/amy/medium/en_US-amy-medium.onnx.json

# Invoke
echo "I've got the mug for you." | \
    piper --model en_US-amy-medium.onnx \
          --output_file response.wav --length-scale 1.0
aplay response.wav
```

Don't use espeak-ng (ancient), Festival (old), Coqui/Mozilla TTS (abandoned), ElevenLabs/OpenAI (online).

---

## Hardware

### Microphone — Critical Investment

**Use ReSpeaker XVF3800 with XIAO ESP32S3** (~$45-60). 4-mic USB array with the XVF3800 DSP chip — beamforming, noise suppression, AEC (acoustic echo cancellation). USB Audio Class device, no driver install needed. The XIAO ESP32S3 onboard adds wireless capability you don't need; ignore it.

Without these features, even a good Whisper model will struggle in real household environments. This is the single most important hardware decision in the voice stack.

Don't use:
- USB lavalier (only works if user is close)
- Built-in Jetson mic input (terrible SNR, false-triggers constantly)
- Studio mic (paying for fidelity you don't need)

Mount the XVF3800 high on the robot, facing up. Keep it physically separated from the speaker.

### Speaker

Powered USB speaker, $20-50. Anker Soundcore Mini, Logitech Z120. Mount on the front of the robot. Avoid Bluetooth (latency, pairing complexity).

---

## ROS2 Workspace

```
robot_ws/src/voice_interface/
├── voice_interface/
│   ├── audio_capture_node.py       # Mic → audio buffer
│   ├── wake_word_node.py            # Continuous wake detection
│   ├── stt_node.py                  # Transcribe on demand
│   ├── intent_parser_client.py      # Calls 3090 Ti LLM service
│   ├── tts_node.py                  # Text → audio playback
│   └── voice_orchestrator_node.py   # State machine
├── config/
│   ├── wake_words.yaml
│   ├── tts_voice.yaml
│   └── intent_grammar.yaml
├── launch/voice.launch.py
└── package.xml

robot_ws/src/voice_interface_msgs/
├── msg/
│   ├── ParsedIntent.msg
│   └── VoiceState.msg
└── srv/
    └── ParseIntent.srv
```

---

## Implementation Sketches

### Audio Capture Node

```python
# voice_interface/audio_capture_node.py
import rclpy
from rclpy.node import Node
from std_msgs.msg import ByteMultiArray
import sounddevice as sd
import numpy as np

class AudioCaptureNode(Node):
    """Continuously captures audio at 16kHz, publishes 100ms chunks."""
    
    def __init__(self):
        super().__init__('audio_capture')
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('chunk_duration_s', 0.1)
        
        self.publisher = self.create_publisher(ByteMultiArray, 'audio/raw', 30)
        
        sr = self.get_parameter('sample_rate').value
        chunk_s = self.get_parameter('chunk_duration_s').value
        self.chunk_samples = int(sr * chunk_s)
        
        self.stream = sd.InputStream(
            samplerate=sr, channels=1, dtype='int16',
            blocksize=self.chunk_samples,
            callback=self._audio_callback,
        )
        self.stream.start()
    
    def _audio_callback(self, indata, frames, time_info, status):
        msg = ByteMultiArray()
        msg.data = indata.tobytes()
        self.publisher.publish(msg)
```

### Wake Word Node

```python
# voice_interface/wake_word_node.py
import openwakeword
from openwakeword.model import Model

class WakeWordNode(Node):
    """Listens to /audio/raw; publishes /wake_event when wake word detected."""
    
    def __init__(self):
        super().__init__('wake_word')
        self.declare_parameter('wake_word_model', 'hey_jarvis')
        self.declare_parameter('threshold', 0.55)
        
        model_name = self.get_parameter('wake_word_model').value
        self.model = Model(wakeword_models=[model_name])
        self.threshold = self.get_parameter('threshold').value
        
        self.audio_sub = self.create_subscription(
            ByteMultiArray, 'audio/raw', self._on_audio, 30
        )
        self.wake_pub = self.create_publisher(Empty, 'wake_event', 10)
        self._sample_buffer = []
    
    def _on_audio(self, msg):
        audio = np.frombuffer(bytes(msg.data), dtype=np.int16)
        self._sample_buffer.extend(audio.tolist())
        
        while len(self._sample_buffer) >= 1280:  # openWakeWord frame
            frame = np.array(self._sample_buffer[:1280], dtype=np.int16)
            self._sample_buffer = self._sample_buffer[1280:]
            
            scores = self.model.predict(frame)
            for ww, score in scores.items():
                if score >= self.threshold:
                    self.get_logger().info(f'Wake: {ww} ({score:.2f})')
                    self.wake_pub.publish(Empty())
                    self.model.reset()
                    break
```

### STT Node (skeleton)

```python
class STTNode(Node):
    """On /wake_event, record next ~5s of audio (or until VAD silence),
    transcribe with whisper.cpp, publish /transcription."""
    
    def __init__(self):
        super().__init__('stt')
        self.declare_parameter('whisper_binary', '/usr/local/bin/whisper-cli')
        self.declare_parameter('whisper_model', '/opt/whisper/ggml-base.en-q5_0.bin')
        self.declare_parameter('record_duration_s', 5.0)
        # ... see full impl in your repo
    
    def _transcribe(self, audio_int16):
        # Save to temp wav
        # Call whisper.cpp subprocess
        # Publish transcription
        pass
```

### Intent Parser Service (3090 Ti)

```python
# inference_server/server/intent_service.py
# Runs on 3090 Ti, exposes gRPC on :8081

class IntentParserServicer(intent_pb2_grpc.IntentParserServicer):
    def __init__(self, model_id="Qwen/Qwen2.5-3B-Instruct"):
        bnb_config = BitsAndBytesConfig(
            load_in_4bit=True,
            bnb_4bit_compute_dtype=torch.bfloat16,
        )
        self.tokenizer = AutoTokenizer.from_pretrained(model_id)
        self.model = AutoModelForCausalLM.from_pretrained(
            model_id, quantization_config=bnb_config, device_map="auto",
        )
        self.model.eval()
    
    def ParseIntent(self, request, context):
        messages = [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": request.text},
        ]
        prompt = self.tokenizer.apply_chat_template(
            messages, tokenize=False, add_generation_prompt=True
        )
        inputs = self.tokenizer(prompt, return_tensors="pt").to(self.model.device)
        
        with torch.no_grad():
            output = self.model.generate(
                **inputs, max_new_tokens=200, do_sample=False, temperature=1.0,
            )
        response_text = self.tokenizer.decode(
            output[0][inputs.input_ids.shape[1]:],
            skip_special_tokens=True
        ).strip()
        
        # Strip code fences if present, parse JSON
        try:
            if response_text.startswith("```"):
                response_text = response_text.split("```")[1]
                if response_text.startswith("json"):
                    response_text = response_text[4:]
            parsed = json.loads(response_text.strip())
            return intent_pb2.ParseIntentResponse(
                ok=True, json_payload=json.dumps(parsed),
            )
        except json.JSONDecodeError as e:
            return intent_pb2.ParseIntentResponse(
                ok=False, error_message=f"Bad JSON: {response_text[:100]}",
            )
```

### Orchestrator

```python
class VoiceOrchestrator(Node):
    """Connects parsed intents to skill executor; speaks status back."""
    
    def __init__(self):
        super().__init__('voice_orchestrator')
        self.create_subscription(ParsedIntent, 'parsed_intent', self._on_intent, 10)
        self.speech_pub = self.create_publisher(String, 'robot_speech', 10)
        self.skill_client = ActionClient(self, ExecuteSkill, 'execute_skill')
    
    def _on_intent(self, msg):
        if msg.skill == 'unknown':
            self._speak("I didn't understand. Could you rephrase?")
            return
        
        # Validate skill exists in your registry (don't trust LLM)
        if msg.skill not in self._known_skills:
            self._speak(f"I don't know how to {msg.skill}.")
            return
        
        # Acknowledge
        self._speak(self._acknowledge_text(msg))
        
        # Send to skill executor
        if not self.skill_client.wait_for_server(timeout_sec=2.0):
            self._speak("Sorry, the skill system isn't responding.")
            return
        
        goal = ExecuteSkill.Goal()
        goal.skill_name = msg.skill
        goal.target_object = msg.target_object
        goal.target_location = msg.target_location
        goal.destination = msg.destination
        
        future = self.skill_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
    
    def _on_result(self, future):
        result = future.result().result
        if result.success:
            self._speak("Done.")
        else:
            self._speak(f"I couldn't finish that. {result.failure_reason}")
```

### Echo Cancellation: Application-Level Muting

When robot speaks, its voice can re-trigger wake word. Cheapest fix: application-level muting.

```python
class AudioOrchestrator:
    def __init__(self):
        self.is_robot_speaking = False
    
    def on_wake_event(self):
        if self.is_robot_speaking:
            return  # Ignore wake during TTS
        # ... process wake event
    
    def on_tts_start(self):
        self.is_robot_speaking = True
    
    def on_tts_end(self):
        # Wait briefly for echo to dissipate
        threading.Timer(0.5, self._reset_speaking).start()
    
    def _reset_speaking(self):
        self.is_robot_speaking = False
```

The XVF3800 has hardware AEC, but this software muting is a useful backup.

---

## Launch File

```python
# voice_interface/launch/voice.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='voice_interface', executable='audio_capture_node'),
        Node(package='voice_interface', executable='wake_word_node'),
        Node(package='voice_interface', executable='stt_node'),
        Node(package='voice_interface', executable='intent_parser_client',
             parameters=[{'intent_service': '192.168.1.10:8081'}]),
        Node(package='voice_interface', executable='tts_node'),
        Node(package='voice_interface', executable='voice_orchestrator_node'),
    ])
```

---

## End-to-End Flow

```
You: "Hey robot, pick up the clothes from the bedroom floor."

[Wake]   hey_jarvis detected → /wake_event
[STT]    record 5s, whisper → "pick up the clothes from the bedroom floor"
         publishes /transcription
[Parse]  → 3090 Ti LLM → returns:
         {"skill": "pickup_clothes", "target_object": "clothes",
          "source_location": "bedroom_floor", "destination": null}
         publishes /parsed_intent
[Orch]   hears intent → publishes /robot_speech "Getting the clothes from bedroom floor"
         sends ExecuteSkill goal to skill_executor
[TTS]    hears /robot_speech → Piper → speaker plays it
[Skill]  executes pickup_clothes BT (nav + whole-body manipulation)
[Orch]   hears result → /robot_speech "Done"
[TTS]    speaks "Done"
```

---

## Latency Budget

End-to-end target: **2-3 seconds from end of speech to action start**.

```
User stops speaking      [t=0]
VAD confirms silence     [t=500ms]
STT runs Whisper         [t=2.0s]   ← dominates
Network to 3090 Ti       [t=2.0s]
LLM intent parsing       [t=2.3s]
Network back             [t=2.3s]
TTS synthesis begins     [t=2.4s]
TTS playback begins      [t=2.6s]
```

If too slow, start TTS with a generic acknowledgment ("Got it, going to the kitchen") while the actual task is being scheduled. Perceived responsiveness >> total task time.

---

## Code Footprint

| Component | Lines |
|---|---|
| 6 ROS2 nodes | ~900 |
| LLM service on 3090 Ti | ~150 |
| Proto file | ~30 |
| Launch + configs | ~50 |
| ROS2 message/service defs | ~30 |

**Total: ~1200 lines.** 2-week focused effort. Plus ~200MB model downloads.

---

## What Will Bite You

**False wake word triggers from TV.** Inevitable. Raise threshold to 0.65+ or accept occasional triggers.

**STT proper nouns.** Whisper is good at common English but bad at object names. Post-process against known vocabulary or let LLM recover from context.

**Whisper hallucinates on silence.** If VAD lets through quiet noise, Whisper invents text. Only run on chunks where VAD confirmed actual speech.

**Multiple speakers confuse everything.** Ignore additional speech during command processing, or require explicit wake word for each.

**Long commands time out.** "Hey robot, can you go to the kitchen and grab the white mug from the counter and bring it to me on the couch" is 8+ seconds. Default 5s recording cuts this off. Use VAD with 15s max cap.

**Network outage between Jetson and 3090 Ti.** Voice depends on the LLM service. Either run a smaller fallback locally, or accept that voice requires the network.

**Piper mispronounces technical terms.** "MolmoAct2" sounds bizarre. Use simpler language in robot responses, or define pronunciation overrides in Piper lexicon.

---

## Build Order

1. **Audio I/O in isolation** — no LLM, no ROS2. Verify mic captures clean audio, speaker plays clear sound
2. **Add Whisper transcription** standalone. Verify accuracy in your acoustic environment
3. **Add wake word detection** with stock model. Verify trigger reliability
4. **Add Piper TTS playback** standalone
5. **Wrap each in ROS2 nodes** — each layer should already work before composition
6. **Add LLM intent parser last** — once all audio plumbing is reliable

Bottom-up. When something fails after composition, you can isolate which layer broke without debugging six things at once.

---

## Verification Gates

Phase 6 Definition of Done (excerpt):

- [ ] Wake word: <2 false triggers/hour, >95% true positives (Gate 6.1)
- [ ] STT: ≥18/20 commands transcribed correctly (Gate 6.2)
- [ ] Intent parser: ≥28/30 produce valid JSON (Gate 6.3)
- [ ] End-to-end: ≥7/10 voice commands successfully executed (Gate 6.4)

See `verification_gates.md` for full procedures.