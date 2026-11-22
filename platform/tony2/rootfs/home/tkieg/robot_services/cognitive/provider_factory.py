from providers.gemini import GeminiProvider
from providers.ollama import OllamaProvider


def create_provider(config):
    provider_name = config.get("provider", "gemini").lower()

    if provider_name == "gemini":
        return GeminiProvider(
            api_key=config["api_key"],
            model=config["model"],
        )

    if provider_name == "ollama":
        return OllamaProvider(
            model=config.get("model", "qwen3.5:9b"),
            base_url=config.get("base_url", "http://localhost:11434"),
            timeout=config.get("timeout", 30.0),
        )

    raise ValueError(f"Unsupported cognitive provider: {provider_name}")
