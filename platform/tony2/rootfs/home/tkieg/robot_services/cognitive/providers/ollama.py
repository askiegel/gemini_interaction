"""Text-only Ollama adapter for the existing intent/conversation interfaces."""

import json
import math
import re
import urllib.error
import urllib.request

from intent_parser import extract_json, validate_intent
from prompts import CONVERSATION_SYSTEM_PROMPT, SYSTEM_PROMPT
from providers.base import CognitiveProvider
from providers.gemini import GeminiProvider
from robot_identity import get_robot_identity
from world_query_service import WorldQueryService


class OllamaProvider(CognitiveProvider):
    def __init__(self, model="qwen3.5:9b", base_url="http://localhost:11434",
                 timeout=30.0, *, identity=None):
        self.model = model
        self.base_url = base_url.rstrip("/")
        self.timeout = float(timeout)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("Ollama timeout must be finite and positive.")
        self.identity = identity or get_robot_identity()

    def for_robot(self, identity):
        """Bind the existing dashboard identity without shared persona/history."""
        if identity == self.identity:
            return self
        return OllamaProvider(self.model, self.base_url, self.timeout, identity=identity)

    def _system_prompt(self, prompt):
        # Do not use robot_context.get_robot_context(): its legacy vision fallback
        # inserts mock detections. Live facts belong to the existing WORLD_QUERY
        # path, not an LLM prompt or its conversation history.
        return prompt + "\nAuthoritative robot identity:\n" + json.dumps(
            self.identity.to_dict(), ensure_ascii=False
        ) + "\n" + (
            "Speak only as this robot, never as another robot in the history. "
            "Model capabilities are not robot capabilities. Do not invent sensor "
            "observations, map/localization/navigation availability, mission status, "
            "completed actions or arrivals. History is not current sensor evidence. "
            "A message may be typed or replayed audio; a self-introduction does not "
            "establish physical presence. Acknowledge names without claiming to see "
            "the person. For 'can you hear me', acknowledge receipt of the message "
            "without claiming live microphone or hearing evidence. "
            "Self-introduction example: Human 'I am Marvin' -> reply 'Hello Marvin. "
            "Nice to meet you.', decision_type CONVERSATION. Do not add 'I see "
            "you', 'you are here', or any presence/location statement, even as "
            "a figure of speech. Previous assistant hearing/seeing claims in the "
            "history are not evidence and must not be repeated. "
            "Use the listed WORLD_QUERY types for current observations and mission "
            "status; if no supported query can establish a fact, say it is unknown. "
            "Only the existing mission controls can authorize and execute the listed "
            "missions. Never return shell, ROS, cmd_vel or tool commands. "
            "An acknowledgement is a request, never proof of execution or completion."
        )

    def _chat(self, prompt, messages):
        payload = {
            "model": self.model,
            "messages": [{"role": "system", "content": self._system_prompt(prompt)},
                         *messages],
            "stream": False,
            "think": False,
            "format": "json",
            "options": {"temperature": 0, "num_predict": 512},
        }
        request = urllib.request.Request(
            self.base_url + "/api/chat",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                result = json.load(response)
        except (urllib.error.URLError, OSError) as exc:
            raise RuntimeError(f"Ollama request failed at {self.base_url}: {exc}") from exc
        except (ValueError, UnicodeError) as exc:
            raise ValueError("Ollama returned invalid response JSON.") from exc

        if not isinstance(result, dict) or result.get("done") is not True:
            raise ValueError("Ollama returned an incomplete response.")
        if result.get("done_reason") != "stop":
            raise ValueError("Ollama response did not finish normally.")
        message = result.get("message")
        if (not isinstance(message, dict) or message.get("role") != "assistant"
                or message.get("tool_calls")):
            raise ValueError("Ollama must return an assistant text response without tools.")
        content = message.get("content")
        if not isinstance(content, str) or not content.strip():
            raise ValueError("Ollama returned empty or invalid content.")
        data = extract_json(content)
        if not isinstance(data, dict):
            raise ValueError("Ollama content must be a JSON object.")
        return data

    def get_intent(self, user_text):
        data = self._chat(
            SYSTEM_PROMPT.replace("Gemini Interaction Manager", "Interaction Manager"),
            [{"role": "user", "content": user_text}],
        )
        return validate_intent(data)

    def get_conversation_decision(self, user_text, history):
        turns = GeminiProvider._normalize_conversation_history(history)
        text = " ".join(user_text.lower().split())
        # Receipt of text is known; microphone health or physical hearing is not.
        # Match only a complete greeting, so compound action/STOP requests keep
        # the established interpretation path.
        greeting = re.sub(r"[^\w']+", " ", text).strip()
        aliases = "|".join(re.escape(alias.lower()) for alias in self.identity.voice_aliases)
        if re.fullmatch(rf"(?:(?:(?:{aliases}) )?(?:can|do) you hear me(?: now)? ?)+", greeting):
            return {"reply": "Your message reached me.", "decision_type": "CONVERSATION"}
        decision = self._chat(CONVERSATION_SYSTEM_PROMPT, [
            *({"role": turn["role"], "content": turn["text"]} for turn in turns),
            {"role": "user", "content": user_text},
        ])
        # Reuse the established fact-query classifier when Qwen mistakes a
        # status question for chat. Never remap an action decision or STOP.
        if (decision.get("decision_type") == "CONVERSATION"
                and WorldQueryService._asks_about_mission(text)
                and not re.search(r"\b(?:stop|halt|freeze|cancel)\b", text)):
            return {"reply": "I'll check my current mission status.",
                    "decision_type": "WORLD_QUERY", "query_type": "CURRENT_MISSION"}
        return decision

    def transcribe_audio(self, audio, *, proper_names=(), command_words=()):
        raise RuntimeError(
            "Ollama is configured for text only; use browser transcription or "
            "select Gemini for the existing onboard audio transcription."
        )
