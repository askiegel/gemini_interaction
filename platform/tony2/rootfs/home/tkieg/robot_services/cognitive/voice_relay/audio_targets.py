"""Use the commissioned HTTP-source identity for existing SSH audio helpers."""
from urllib.parse import urlparse
from pathlib import Path
import subprocess
from voice_relay.robot_sensors import SOURCES, COMPATIBILITY_HOSTS


def ssh_audio_target(robot):
    if robot not in ("mayday", "jackie"):
        raise ValueError("unknown_audio_robot")
    source = SOURCES[robot]
    url = urlparse(source["bridge_url"])
    hostname, domain = ("minipupperv2", 42) if robot == "mayday" else ("jackie", 43)
    if source["hostname"] != hostname or source["domain_id"] != domain or url.scheme != "http" or not url.hostname or url.username or url.password:
        raise ValueError("audio_source_identity_invalid")
    directory=Path.home()/'.cache/mayday-audio-ssh'
    directory.mkdir(parents=True,exist_ok=True,mode=0o700)
    if directory.is_symlink()or directory.stat().st_uid!=__import__('os').getuid():raise ValueError('audio_transport_cache_owner')
    directory.chmod(0o700)
    multiplex=['-o','ControlMaster=auto','-o','ControlPersist=60','-o','ControlPath='+str(directory/'socket-%C')]
    binding = ["-o", "BindAddress=127.0.0.1"] if url.hostname in COMPATIBILITY_HOSTS else []
    if robot == "mayday":
        # Keep the protected key/alias and verify the already commissioned host
        # key even when its IP moves between the LAN and the PC hotspot.
        return [*binding, *multiplex, "-o", "Hostname=" + url.hostname, "-o", "HostKeyAlias=minipupperv2.local", "mayday"]
    return [*binding, *multiplex, "-i", "/home/tkieg/.ssh/id_ed25519_mayday_codex", "-o", "IdentitiesOnly=yes",
            "-o", "StrictHostKeyChecking=yes", "-o", "HostKeyAlias=jackie.local", "ubuntu@" + url.hostname]


def warm_audio_transport(robot):
    """Warm only the existing SSH connection; never capture or play sound."""
    result=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=5',
        *ssh_audio_target(robot),'true'],capture_output=True,timeout=8)
    if result.returncode:raise RuntimeError('audio_transport_warm_failed')
    return dict(ok=True,robot_id=robot,sound_produced=False)
