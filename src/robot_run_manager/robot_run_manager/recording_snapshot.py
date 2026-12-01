"""Capture live run configuration outside the GUI event loop."""
import json
from pathlib import Path
import subprocess
import sys
import time


def capture(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    manifest = {'nodes': {}, 'errors': [], 'started_unix': time.time()}
    deadline = time.monotonic() + 60

    def command(arguments):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('Configuration capture exceeded 60 seconds')
        result = subprocess.run(
            ['ros2', *arguments], capture_output=True, text=True,
            timeout=min(5, remaining), check=True)
        return result.stdout

    try:
        topics = command(['topic', 'list', '-t', '--no-daemon'])
        (directory / 'topics.txt').write_text(topics, encoding='utf-8')
    except (OSError, subprocess.SubprocessError, TimeoutError) as exc:
        manifest['errors'].append(f'Topic discovery: {exc}')
    try:
        nodes = command(['node', 'list', '--no-daemon', '--spin-time', '1'])
    except (OSError, subprocess.SubprocessError, TimeoutError) as exc:
        manifest['errors'].append(f'Node discovery: {exc}')
        nodes = ''
    for index, node in enumerate(sorted(set(nodes.splitlines()), key=lambda name: (
            0 if name in ('/camera/d455', '/d455_navigation_cloud', '/robot_state_publisher') else 1, name))):
        if not node.startswith('/'):
            continue
        try:
            parameters = command(['param', 'dump', node])
            filename = f'node_{index:03d}.yaml'
            (directory / filename).write_text(parameters, encoding='utf-8')
            manifest['nodes'][node] = {'file': filename}
        except (OSError, subprocess.SubprocessError, TimeoutError) as exc:
            manifest['nodes'][node] = {'error': str(exc)}
            if time.monotonic() >= deadline:
                manifest['errors'].append('Time limit reached; remaining nodes not captured')
                break
    manifest['ended_unix'] = time.time()
    (directory / 'manifest.json').write_text(
        json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    print(f'Runtime configuration captured in {directory}; see manifest.json for omissions.')
    return manifest


def main():
    capture(sys.argv[1])


if __name__ == '__main__':
    main()
