"""Verify published files without third-party dependencies."""
from pathlib import Path
import hashlib

root = Path(__file__).resolve().parents[1]
listed = set()
count = 0
for line in (root / 'SHA256SUMS').read_text().splitlines():
    expected, relative = line.split('  ', 1)
    listed.add(relative)
    original = root / relative
    if original.is_symlink():
        raise SystemExit("FAIL: symbolic link " + relative)
    target = original.resolve()
    if not target.is_relative_to(root):
        raise ValueError(relative)
    actual = hashlib.sha256(target.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit('FAIL: ' + relative)
    count += 1
ignored = {'.git', '.venv', '__pycache__', 'logs'}
for item in root.rglob('*'):
    relative = item.relative_to(root)
    if any(part in ignored for part in relative.parts):
        continue
    if item.is_file() and item.name != 'SHA256SUMS' and relative.as_posix() not in listed:
        raise SystemExit('FAIL: unlisted file ' + relative.as_posix())
print(f'PASS: {count} file checksums; no unlisted payload files')
