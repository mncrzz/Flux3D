"""Restore the Foundry sample's large assets from the corresponding Windows release."""
import argparse
import hashlib
from pathlib import Path
import shutil
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def manifest():
    for line in (ROOT / "assets.sha256").read_text(encoding="utf-8").splitlines():
        sha, file = line.split("  ", 1)
        if not (ROOT / file).resolve().is_relative_to((ROOT / "Assets").resolve()):
            raise ValueError(f"Unexpected asset path: {file}")
        yield file, sha


def restore(archive):
    added = 0
    with zipfile.ZipFile(archive) as bundle, tempfile.TemporaryDirectory(dir=ROOT) as temp:
        for file, sha in manifest():
            target = ROOT / file
            if target.exists():
                if digest(target) != sha:
                    raise ValueError(f"Local file differs. Move it aside before restoring: {file}")
                continue
            scratch = Path(temp) / "asset"
            with bundle.open("Flux3D/Projects/Foundry/" + file) as src, scratch.open("wb") as dst:
                shutil.copyfileobj(src, dst, 1024 * 1024)
            if digest(scratch) != sha:
                raise ValueError(f"Wrong release or damaged asset: {file}")
            target.parent.mkdir(parents=True, exist_ok=True)
            scratch.rename(target)
            added += 1
    print(f"Foundry 07 verified. Added {added} files.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    try:
        restore(parser.parse_args().archive)
    except (OSError, KeyError, ValueError, zipfile.BadZipFile) as error:
        parser.error(str(error))
