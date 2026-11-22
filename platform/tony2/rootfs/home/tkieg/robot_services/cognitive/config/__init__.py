"""
Cognitive Platform configuration package.

This module provides the canonical load_config() interface used by the
cognitive application while preserving access to the structured settings
package.
"""

import os

from dotenv import load_dotenv


def load_config(provider=None):
    """
    Load cognitive provider and application settings from the environment.

    Values may be supplied directly as environment variables or through the
    project's .env file.
    """
    load_dotenv()

    provider = (provider or os.getenv("COGNITIVE_PROVIDER", "gemini")).lower()
    api_key = os.getenv("GEMINI_API_KEY")

    if provider == "gemini" and not api_key:
        raise RuntimeError("Missing GEMINI_API_KEY in .env file")

    return {
        "provider": provider,
        "api_key": api_key,
        "model": (
            os.getenv("OLLAMA_MODEL", "qwen3.5:9b")
            if provider == "ollama"
            else os.getenv("GEMINI_MODEL", "gemini-2.5-flash")
        ),
        **({
            "base_url": os.getenv("OLLAMA_BASE_URL", "http://localhost:11434"),
            "timeout": float(os.getenv("OLLAMA_TIMEOUT", "30")),
        } if provider == "ollama" else {}),
        "log_file": os.getenv(
            "COGNITIVE_LOG_FILE",
            "logs/conversation.log",
        ),
    }
