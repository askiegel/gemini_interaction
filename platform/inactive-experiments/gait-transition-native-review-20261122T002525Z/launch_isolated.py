import os
from pathlib import Path
D=Path(__file__).resolve().parent
env=dict(os.environ,GAIT_ORIGINAL_NET_NS=os.readlink('/proc/self/ns/net'),GAIT_ORIGINAL_IPC_NS=os.readlink('/proc/self/ns/ipc'))
os.execvpe('unshare',['unshare','--user','--map-root-user','--net','--ipc','bash',str(D/'run_isolated.sh')],env)
