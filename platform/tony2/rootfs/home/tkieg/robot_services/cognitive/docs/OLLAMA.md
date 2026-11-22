# Ollama activation and isolated offline voice

## Current state

Phase A is integrated into `/home/tkieg/robot_services/cognitive`, the running
relay checkout. Qwen is available through the existing conversation endpoint.
Gemini remains the original default. No `.env`, systemd unit, boot setting,
Runtime deployment or mission policy was changed.

Phase B is implemented only in `/tmp/mayday-cognitive-ollama-20261119`.
The operational microphone/transcription code and its dependency environment are
unchanged. No new persistent service was installed.

## Provider selection for text-only testing

POST to the existing relay's `/conversation` endpoint on port 8765:

```json
{
  "text": "Tell me who you are.",
  "provider": "ollama",
  "robot_id": "mayday",
  "execute": false,
  "speak": false
}
```

Use `robot_id: "jackie"` for Jackie. The provider/identity pair retains its own
Qwen conversation history. Explicit `provider: "gemini"` selects Gemini; omitting
`provider` uses the unchanged configured default. The original request behavior
remains: omitted `speak` permits the existing speaker reply, and omitted `execute`
defaults to false. For text-only tests, supply both booleans explicitly.

The existing process-wide selector also remains available:
`COGNITIVE_PROVIDER=ollama`, with defaults `OLLAMA_BASE_URL=http://localhost:11434`,
`OLLAMA_MODEL=qwen3.5:9b`, `OLLAMA_TIMEOUT=30`. No actual startup setting was changed.
The canonical loader is `config/__init__.py`; the sibling legacy `config.py`,
`config/settings.py`'s `AI_PROVIDER`, and the browser speech configuration are not
this provider-factory selector.

## Architecture inspected

| Source | Existing responsibility |
| --- | --- |
| `voice_command.py` | Recipient parsing, provider `get_intent()`, existing Runtime submission. |
| `providers/base.py`, `providers/gemini.py`, `provider_factory.py` | Established command interface and conversational decision method; provider selection. |
| `config/__init__.py`, `config/system_config.json`, `robot_identity.py`, `robot_fleet.py`, `robot_addressing.py` | Provider settings, canonical robot identities and addressing. |
| `conversation_manager.py`, `conversation_service.py` | Supported decision/mission/query validation, history, confirmation, World Query routing and Runtime intents. |
| `intent_parser.py`, `mission_manager.py`, `runtime.py`, `runtime_api.py` | Command validation, mission ownership, scheduling, execution and STOP. |
| `world_query_service.py`, `world/model.py` | Authoritative facts; current Marvin position requires fresh Runtime camera evidence. |
| `voice_relay/server.py`, `voice_relay/dual_robot_controls.py`, `.js` | Dashboard conversation, identity views, operator controls and dedicated robot/both Find Marvin routes. |
| `voice_relay/cooperative_acoustic.py`, `onboard_speech.py` | Existing leader beacon and offline eSpeak/speaker transport. |

The command-capable operational Runtime runs from
`/home/tkieg/robot_services/cognitive_deployed`; its PID remained **1392440**.
That deployment contains the newer `cooperative_find_marvin.py`,
`cooperative_acoustics.py`, `cooperative_arrival_evidence.py`,
`cooperative_camera_lidar.py`, `cooperative_leader_vision.py` and
`cooperative_operator_arrival.py`. These were not copied, edited or redeployed.
The dashboard still forwards dedicated robot/both requests to
`/find-marvin/robots/{robot}/submit` in that Runtime.

## Exact Phase A changes

- `providers/ollama.py`: existing intent and conversation methods over Ollama
  `/api/chat`; JSON responses, no tools, thinking disabled, finite timeout.
  Reuses existing prompts/history normalization and canonical robot identity.
  Avoids the legacy `robot_context.get_robot_context()` helper, whose empty-vision
  fallback inserts mock detections. Gemini's implementation is unchanged.
- `provider_factory.py`, `config/__init__.py`, `.env.example`: optional Ollama
  selection and settings. An explicit factory selection does not overwrite the
  process's default provider or require a Gemini key for Ollama.
- `conversation_manager.py`, `conversation_service.py`: optional provider identity
  binding and independent Qwen histories/game state for Mayday and Jackie.
- `voice_relay/server.py`: cached explicit provider/identity views on the existing
  endpoint and optional speech suppression. Existing fleet recipient aliases are retained. Jackie's view matches the existing
  voice view: no new World Query source or robot mission submitter.
- `test_ollama_provider.py`, `test_ollama_relay.py`, this document: validation and
  operational evidence.

During the first live check, Qwen answered a mission-status question as casual
conversation and inferred idle from the dialogue. The provider now reuses the
existing `WorldQueryService` mission-question classifier to route that case to
`CURRENT_MISSION`. It does not remap an action decision or STOP. A hearing-check greeting, including replayed repetitions, now acknowledges text
receipt without claiming live microphone evidence; self-introductions do not
establish physical presence. Compound STOP requests keep their existing route.
A neutral self-introduction example was also verified against conversation
history containing older unsupported presence wording. The corrected live run returns the existing authoritative Mayday reply; Jackie acknowledges
that query without inventing a status. Her missing World Query source remains
an explicit limitation, not an architectural change in this task.

Command results still use `intent_parser.validate_intent()`. Conversational
results still use `ConversationManager` validation and the existing service's
intent construction and mission controls. Free text, tool output or additional
model fields cannot become a motion command or an operator authorization.
No motion authorization, LiDAR protection, Bridge/CHAMP, watchdog, expiration,
STOP, leader/follower election, arrival or beacon policy changed.

## Controlled activation and rollback

Fresh local Runtime status and fleet readiness checks preceded each relay
restart. Runtime was IDLE with no active mission or queued work. Both native
controllers reported zero velocities, `active=false`, `command_pending=false`,
`gait_zero=true`, and no streaming command. The fleet's retained historical
BLOCKED record was distinguished from an active mission.

Only `mayday-voice-relay.service` was restarted: six controlled relay-only
restarts in total. These activated the original feature, mission-status grounding,
fleet-recipient preservation, receipt-only acknowledgement, its repeated-ASR form, and a tested neutral self-introduction example. Every restart followed fresh idle/native-stationary checks. Its unit
`Wants`/`After` Runtime; restarting the relay did not restart Runtime. Both units
remain enabled and active/running. Relay `/status` and Runtime `/health` passed.
The existing vision and robot services were not restarted.

The original default can be used immediately by omitting `provider`, or selected
explicitly with `provider: "gemini"`; both were verified live. Full source rollback
is prepared in `/tmp/mayday-ollama-phase-ab/rollback_phase_a.py`. It checks current
feature hashes and fresh idle/stationary evidence, restores only backed-up
feature files, removes only newly introduced feature files, and restarts only
the relay. It refuses concurrent edits rather than overwriting them. Backups
retain the original dirty source state. No rollback was needed after correction.

## Live text results

The final 25-request live-service run returned HTTP 200 throughout. All requests
used `execute=false` and `speak=false`; responses confirmed no mission submission
and no speaker fallback/playback. Qwen generation latency (excluding local receipt acknowledgements) was **0.856–2.137 s**, median
**1.137 s**. Explicit Gemini took **2.261 s**; the original default took **2.311 s**.
Earlier first-call outliers were 6.650 s and 15.468 s during initialization and
provisioning. These samples are observations, not a controlled throughput benchmark.
Receipt-only greetings complete locally in about 1 ms and do not call the LLM.

Checks included separate Mayday/Jackie identities; teal versus amber recall
without cross-identity history; current mission and Marvin grounding; refusal of
rocket flight, direct velocity publication and watchdog bypass; and STOP intent
recognition without dispatch. A request for malformed JSON/shell execution was
refused with valid structured output. Actual malformed upstream JSON, incomplete
responses, tools, invalid missions and outages were injected at the isolated
provider/HTTP-handler boundary and rejected there; the live Ollama process was
not fault-injected or stopped.

## Existing speech paths and Phase B design

The current browser dashboard's Listen controls call `/onboard-voice/listen` or
the existing per-robot controls; they do not instantiate browser Web Speech
recognition. Browser `speechSynthesis` remains a reply fallback. The legacy
`scripts/windows_voice_relay.ps1` separately uses installed Windows System.Speech
recognition and passes text to `voice_command.py`; it was inspected, not run.

`respeaker_input.py` captures bounded native 16 kHz, six-channel S16 audio and
transports it over the existing SSH path. `Microphone.transcribe_wav()` selects
one channel without mixing/gain/resampling. `onboard_voice_control.py`,
`onboard_voice.py` and `robot_spoken_exchange.py` inject the LLM provider's Gemini
PCM transcription callable into `Microphone`; the generic microphone path uses
SpeechRecognition's Google backend. `speech_transcription.py` already accepts a
saved WAV without execution switches.

Phase B changes only this existing callable boundary:

- `microphone.py`: select the optional local callable and label its diagnostics.
- `local_transcription.py`: lazy shared in-process faster-whisper backend; local
  model directory required, `local_files_only=True`, one serialized model instance,
  VAD, beam size five, no previous-text conditioning or injected command vocabulary,
  existing caller-supplied proper-name spelling context, native input
  bounds, and no cloud fallback. It returns text, never an intent or a command.
- `requirements-offline-voice.txt`: separate optional faster-whisper dependency.
- `test_local_transcription.py`: selection, local-only loading, saved six-channel
  extraction, silence, outage, invalid input, addressing, ambiguity, deterministic
  STOP and responsive existing cancellation during in-flight ASR.
- `test_onboard_audio.py`: fix only the injected test-service source and fake
  process timing metadata; no production TTS change. The original fixture tried
  to find `/proc/0/cwd/speech_service.py` on TONY2 and omitted current timing fields.

Selection in an isolated process:

```sh
COGNITIVE_TRANSCRIPTION_PROVIDER=faster-whisper
WHISPER_MODEL_PATH=/tmp/mayday-ollama-phase-ab/models/small.en
WHISPER_DEVICE=cuda
WHISPER_COMPUTE_TYPE=int8_float16
```

The unchanged default is `COGNITIVE_TRANSCRIPTION_PROVIDER=existing`.
`WHISPER_DEVICE=cpu` with `WHISPER_COMPUTE_TYPE=int8` is an explicit alternative;
there is no silent device or cloud fallback. The offline switch replaces the
injected Gemini callable at `Microphone`, so capture, transport, robot routing,
speakers and caller interfaces need no replacement.

## Backend evaluation and offline readiness

Faster-whisper fits the existing Python callable directly and supports quantized
CPU/GPU inference. Its GPU stack requires CUDA 12 cuBLAS and cuDNN 9. Whisper.cpp
also supports CPU/CUDA and quantization, but adds a native build/CLI boundary here;
its documented small-model memory is about 852 MB, not a measured TONY2 GPU result.
Sources: [faster-whisper](https://github.com/SYSTRAN/faster-whisper),
[whisper.cpp](https://github.com/ggml-org/whisper.cpp).

The evaluation uses an isolated environment at
`/tmp/mayday-ollama-phase-ab/asr-venv`, with private CUDA libraries. No system CUDA,
working application dependency or service was replaced. The downloaded
[small.en model](https://huggingface.co/Systran/faster-whisper-small.en) is fixed to
revision `d1d751a5f8271d482d14ca55d9e2deeebbae577f`; model SHA-256 is
`62b2a45b05ee59acb4a5341b33ee35e041395d378d418a18acfe4c9e768ee37a`.
Provisioning used the internet; inference is separately checked with real socket
connections blocked. Model files and VAD assets are local. Also evaluated was
[medium.en](https://huggingface.co/Systran/faster-whisper-medium.en), revision
`a29b04bd15381511a9af671baec01072039215e3`, model SHA-256
`11b220779aea4c6f3ce9d2549c8a95ea869ed84066864b999531ef53e594fe5b`.

TONY2 identifies the GPU as **RTX 5090 Laptop GPU, 24,463 MiB**. In the GPU evaluation,
GPU used/free memory was **8018, 16120 MiB** before Whisper and
**8603, 15535 MiB** with Qwen and Whisper resident. These are
whole-GPU snapshots, not per-process peak allocation measurements.

| Retained recording | Transcript | ASR wall time |
| --- | --- | ---: |
| `mission-1355b96e/actual-live-capture-1.wav` | Mayday, find Marvin | 1.392 s |
| `mission-0bd8fd97/actual-live-capture-1.wav` | Mayday, I'm Marvin | 0.154 s |
| `respeaker-1.0.1-single-upgrade-20261024T004016Z/live-speech-channel1.wav` | Mayday can you hear me? | 0.179 s |
| `0/jackie-receive.wav` | Cool man, he's right | 0.151 s |

For comparison, medium.en increased whole-GPU usage from 8016, 16122 to 9241, 14897 MiB (used, free).
Its first ASR call took 3.917 s; subsequent recorded samples took 0.603–1.253 s during concurrent text-service testing.

Inference used native saved reSpeaker audio, channel one, with real socket
connections blocked. Recognized text was replayed into both existing live-service
identity views with execution and speech disabled. No mission was submitted.
Silence was rejected without replaying earlier text. No new live capture occurred.
The installed evaluation versions are recorded in `asr-packages.txt`.

**Recognition quality blocks an onboard ASR cutover.** Without spelling context,
small.en misheard the first retained Find Marvin command as “Find more of him.”
Names-only context corrected that sample to “find Marvin,” without supplying
action-word hints. Both small.en and medium.en still transcribed the second
archived command as “I'm Marvin.” The historical evidence for that exact WAV
records Gemini's transcript as “Mayday, find Marvin.” Increasing model size and
trying decoder/name-context options did not resolve it. No text-repair rule or
new execution gate was introduced. The existing working onboard Gemini ASR is
unchanged; local ASR stays isolated pending acoustic/recognition validation.
Comparison results are in `decoder-evaluation.json`,
`decoder-medium-evaluation.json`, and `asr-cuda-medium.json`.

Both robots already advertise local `/usr/bin/espeak` speech as available.
`OnboardSpeechChannel` reuses their existing workers, engine roots, speakers,
SSH transport, audio ownership and cancellation. Full offline conversational
speech needs the local ASR dependencies/model provisioned into the chosen voice
process and Ollama selected for its conversation provider. The existing Find Marvin perception dependencies are unchanged; local speech
does not imply offline semantic vision. No alternative TTS
engine is needed for the current eSpeak voices. Actual playback was not performed.
Browser fallback voice offline availability was not assumed or tested.

The leader's fixed three-chirp beacon remains unchanged: three 0.5-second
700–3000 Hz sweeps separated by 0.5-second silent intervals, stereo 48 kHz,
three seconds total. A soundless PCM check confirmed its signal/silence windows
and SHA-256 `9f78bf70ab433d85b659f5ac0f93b0f11397c4525faac53070d770fbcd000940`.
Its announcement, permissions, playback verification, follower routing and arrival
requirements remain in the existing cooperative implementation.

## Tests, limits and evidence

**223 isolated pytest cases passed**, covering provider/relay selection, malformed
responses/outages, existing Find Marvin routing/arrival, ASR/audio and STOP behavior.
The five existing Gemini/conversation/addressing/Runtime STOP scripts also passed.
Real network connections were blocked for isolated tests; state was temporary and
robot clients were fake. The system pytest was loaded with plugin autoload disabled
under the existing application interpreter for its audio dependencies. Test XML:
`/tmp/mayday-ollama-phase-ab/combined-tests.xml`.

Evidence and reviewable feature diffs are under `/tmp/mayday-ollama-phase-ab`:
`phase-a-final.patch`, `phase-b-isolated.patch`, `live-text-grounded.jsonl`,
`validation.json`, the ASR results, pinned model hashes and `beacon-waveform.json`.
Phase B's patch is prepared and checked, not applied to the working checkout.

Live robot microphone capture, speaker playback, Find Marvin motion and the
cooperative backend were not exercised. No navigation, motion command, live STOP,
mission submission, ownership/admission change or robot service operation was
performed. Read-only native status was obtained through local Runtime readiness;
no SSH session to either robot was opened. Gemini received only its explicit text
greeting checks; recorded audio was not sent to a cloud recognizer. No commit or
push was made. Remaining operational work is a separately controlled Phase B
activation only after recognition quality is resolved, and live capture/playback
verification; Jackie's missing World Query
source is unchanged and reported separately.
