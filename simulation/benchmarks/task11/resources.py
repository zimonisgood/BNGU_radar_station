"""Sample only the isolated launch session for process-level CPU and RSS."""
import json
from pathlib import Path
import subprocess
import sys
import time


def gpu(*args):
    result = subprocess.run(['nvidia-smi', *args, '--format=csv,noheader,nounits'],
                            capture_output=True, text=True, timeout=2)
    return result.stdout.strip() if result.returncode == 0 else result.stderr.strip()


def collect(session):
    nodes = {}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            fields = (entry/'stat').read_text().rsplit(')', 1)[1].split()
            if int(fields[3]) != session:
                continue
            argv = (entry/'cmdline').read_bytes().decode(errors='replace').split('\0')[:4]
            command = Path(argv[0]).name
            if command.startswith('python'):
                command = Path(argv[1]).name
            if command in ('ruby', 'gz') or argv[0].startswith('gz sim'):
                command = argv[0]
            rss = int(fields[21]) * page_size
            nodes[entry.name] = [command, int(fields[11])+int(fields[12]), rss]
        except (OSError, ValueError, IndexError):
            continue
    return nodes


if __name__ == '__main__':
    import os
    page_size = os.sysconf('SC_PAGE_SIZE')
    session = int(sys.argv[1])
    stop = Path(sys.argv[2])
    with Path(sys.argv[3]).open('w') as output:
        while not stop.exists():
            before = time.monotonic_ns()
            row = dict(wall=before, nodes=collect(session),
                       gpu=gpu('--query-gpu=utilization.gpu,memory.used,memory.total,temperature.gpu'),
                       apps=gpu('--query-compute-apps=pid,process_name,used_gpu_memory'))
            output.write(json.dumps(row)+'\n')
            output.flush()
            time.sleep(max(0, 0.5-(time.monotonic_ns()-before)*1e-9))
