"""Use Runtime venv first; append distro pytest without replacing runtime dependencies."""
import sys
sys.path.append('/usr/lib/python3/dist-packages')
import pytest
raise SystemExit(pytest.main(sys.argv[1:]))
