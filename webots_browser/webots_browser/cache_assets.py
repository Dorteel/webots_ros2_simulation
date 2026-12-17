"""Prefetch pinned official assets over HTTP/1.1 into Webots' native URL cache."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import re
import time
from urllib.parse import urljoin, urlsplit
from urllib.request import urlopen

PREFIX = 'https://raw.githubusercontent.com/cyberbotics/webots/'
EXTENSIONS = {'.proto', '.png', '.jpg', '.jpeg', '.obj', '.stl', '.dae', '.hdr', '.wav'}


def references(source, base):
    # PROTO templates can construct additional URLs at runtime; these cannot
    # be discovered statically. This deliberately does not execute templates.
    for value in re.findall(r'"([^"\n]+)"', source):
        if re.search(r"\s|'|%<|\$\{", value):
            continue
        if Path(urlsplit(value).path).suffix.lower() not in EXTENSIONS:
            continue
        if value.startswith('webots://'):
            value = PREFIX + 'R2025a/' + value[len('webots://'):]
        elif not urlsplit(value).scheme:
            value = urljoin(base, value)
        if re.match(re.escape(PREFIX) + r'R\d{4}[ab]/projects/', value):
            yield value


def prefetch(project, world, cache):
    cache.mkdir(parents=True, exist_ok=True)
    pending = set()
    if Path(world).is_absolute():  # any world file, e.g. an installed webots_ros2 example
        # Example worlds name the development branch; the browser service pins them.
        text = re.sub(r'(cyberbotics/webots/)develop/', r'\g<1>R2025a/', Path(world).read_text())
        pending.update(references(text, Path(world).as_uri()))
        sources = []
    else:
        sources = [project / 'worlds' / world, *sorted((project / 'protos').rglob('*.proto'))]
    for source in sources:
        pending.update(references(source.read_text(), source.as_uri()))
    seen = set()
    failures = []

    def fetch(url):
        target = cache / hashlib.sha1(url.encode()).hexdigest()
        for attempt in range(3):
            try:
                if target.is_file():
                    data = target.read_bytes()
                else:
                    with urlopen(url, timeout=30) as response:
                        data = response.read()
                    if not data:
                        raise ValueError('Empty response')
                    temporary = target.with_suffix('.download')
                    temporary.write_bytes(data)
                    temporary.replace(target)
                children = set(references(data.decode(), url)) if url.endswith('.proto') else set()
                return url, children, None
            except Exception as error:
                if attempt == 2:
                    return url, set(), str(error)
                time.sleep(1)

    with ThreadPoolExecutor(max_workers=4) as pool:
        while pending:
            batch = sorted(pending - seen)
            pending.clear()
            seen.update(batch)
            for url, children, error in pool.map(fetch, batch):
                if error:
                    failures.append(url)
                    print(f'FAILED {url}: {error}', flush=True)
                pending.update(children - seen)
            print(f'Checked {len(seen)} assets; {len(pending)} dependencies remaining.', flush=True)
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, default=Path.cwd())
    parser.add_argument('--world', default='generic_multi_robot_apartment.wbt',
                        help='File name in project/worlds, or an absolute path to any .wbt file')
    parser.add_argument('--cache', type=Path, default=Path.home() / '.cache/Cyberbotics/Webots/assets')
    args = parser.parse_args()
    project = args.project.resolve()
    if Path(args.world).is_absolute():
        if not (args.world.endswith('.wbt') and Path(args.world).is_file()):
            parser.error('--world must be an existing .wbt file')
    elif Path(args.world).name != args.world or not (project / 'worlds' / args.world).is_file():
        parser.error('--world must name an existing file in project/worlds, or be an absolute path')
    raise SystemExit(1 if prefetch(project, args.world, args.cache) else 0)


if __name__ == '__main__':
    main()
