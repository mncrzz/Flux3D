"""Create and test the Windows x64 editor bundle from an existing Release build.

Run with Python 3.12. All test files and logs stay under Flux3D/.flux/QA.
Use --check-only to exercise the exact release process without updating Releases.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import zipfile


ENGINE = Path(__file__).resolve().parents[1]
ROOT = ENGINE.parent
BIN = ROOT / ".flux/Build/Engine/Release"
NAME = "Flux3D-1.0.0-Windows-x64.zip"
DLLS = ("assimp-vc143-mt.dll", "msvcp140.dll", "vcruntime140.dll", "vcruntime140_1.dll")
FONTS = ("Inter-Regular.ttf", "Inter-SemiBold.ttf", "Inter-OFL.txt",
         "JetBrainsMono-Regular.ttf", "JetBrainsMono-OFL.txt")
SOUNDS = ("click", "explosion", "hit", "jump", "pickup", "step")


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(exe, log, *args):
    process = subprocess.run(
        [exe, *args], cwd=exe.parent, creationflags=subprocess.CREATE_NO_WINDOW,
        timeout=120, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, check=False,
    )
    log.write_bytes(process.stdout)
    out = process.stdout.decode("utf-8", errors="replace")
    errors = ("[FAIL]", "imgui-error", "GL error 0x", "Capture failed", "Engine test failed")
    require(process.returncode == 0 and not any(err in out for err in errors),
            f"{log.stem} failed ({process.returncode:#x})\n{out[-2000:]}")
    print(f"OK  {log.stem}", flush=True)
    return out


def copy(source, dest):
    require(source.resolve().is_relative_to(ROOT), f"Source outside Flux3D: {source}")
    require(source.is_file() and source.stat().st_size, f"Missing or empty: {source}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, dest)


def stage(work):
    folder = work / "staging" / "Flux3D"
    copy(BIN / "Flux3D.exe", folder / "Flux3D.exe")
    for filename in ("FluxStudio.exe", "FluxPlayer.exe", *DLLS):
        copy(BIN / filename, folder / "Engine/Bin" / filename)
    for shader in (ENGINE / "shaders").rglob("*"):
        if shader.is_file() and shader.suffix in {".vert", ".frag", ".glsl"}:
            copy(shader, folder / "Engine" / shader.relative_to(ENGINE))
    for filename in FONTS:
        copy(ENGINE / "fonts" / filename, folder / "Engine/fonts" / filename)
    for name in SOUNDS:
        copy(ENGINE / "sounds" / f"{name}.wav", folder / "Engine/sounds" / f"{name}.wav")
    copy(ENGINE / "textures/icon.ico", folder / "Engine/textures/icon.ico")
    copy(ROOT / "LICENSE.txt", folder / "LICENSE.txt")
    copy(ENGINE / "THIRD_PARTY.txt", folder / "Engine/THIRD_PARTY.txt")
    copy(ENGINE / "docs/START.txt", folder / "START.txt")
    # Generate the example from engine defaults, never copy a developer's Projects.
    run(folder / "Flux3D.exe", work / "create.log", "--new-project", "Studio", "studio")
    studio = folder / "Projects/Studio"
    require((studio / "project.fluxproj").is_file(), "Missing project manifest")
    require((studio / "Assets/Scenes/Main.fluxscene").is_file(), "Missing demo scene")
    require(len(list((studio / "Assets/Materials").glob("*.fluxmat"))) == 5,
            "Incomplete material presets")
    return folder


def package(folder, archive):
    hashes = {}
    # Stable timestamps avoid leaking local dates or changing identical rebuilds.
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for path in sorted(folder.rglob("*")):
            rel = path.relative_to(folder)
            require(not path.is_symlink() and not path.is_junction(), f"Unexpected link: {rel}")
            if path.is_dir():
                if rel.parts[0] == "Projects" and not any(path.iterdir()):
                    entry = zipfile.ZipInfo("Flux3D/" + rel.as_posix() + "/")
                    entry.CRC = 0
                    entry.external_attr = (0o40755 << 16) | 0x10
                    z.mkdir(entry)
                continue
            if rel.parts[0] == "Projects":
                require(rel.parts[1] == "Studio" and path.suffix in {".fluxscene", ".fluxmat", ".fluxproj"},
                        f"Unexpected project file: {rel}")
            require(not ("Settings" in rel.parts or path.suffix in {".log", ".pdb", ".ini", ".bak"}),
                    f"Unexpected private file: {rel}")
            data = path.read_bytes()
            if path.suffix.lower() not in {".dll", ".ttf", ".wav", ".ico"}:
                for needle in (str(ROOT), "C:\\Users\\"):
                    for encoding in ("utf-8", "utf-16le"):
                        for variant in (needle, needle.replace("\\", "/")):
                            require(variant.lower().encode(encoding) not in data.lower(),
                                    f"Local path in {rel}")
            name = "Flux3D/" + rel.as_posix()
            hashes[rel] = hashlib.sha256(data).hexdigest()
            z.writestr(zipfile.ZipInfo(name), data, zipfile.ZIP_DEFLATED, compresslevel=9)
    return hashes


def extract_and_test(archive, expected, work):
    target = work / "Тест сборки"
    with zipfile.ZipFile(archive) as z:
        require(z.testzip() is None, "ZIP CRC check failed")
        z.extractall(target)
    root = target / "Flux3D"
    actual = {p.relative_to(root): digest(p) for p in root.rglob("*") if p.is_file()}
    require(actual == expected, "Extracted files differ from staging")
    print(f"OK  {len(actual)} files verified by SHA-256", flush=True)
    launcher = root / "Flux3D.exe"

    def capture(exe, tag, *args, frames=24, w=1440, h=864):
        png = work / (tag + ".png")
        out = run(exe, work / (tag + ".log"), *args, "--capture", png, "--frames", str(frames),
                  "--width", str(w), "--height", str(h))
        with png.open("rb") as image:
            header = image.read(24)
        require(header[:8] == b"\x89PNG\r\n\x1a\n" and header[16:] == struct.pack(">II", w, h)
                and png.stat().st_size > 8192, f"Invalid frame: {tag}")
        return out

    capture(launcher, "hub", "--hub", frames=14, w=1000, h=624)
    capture(launcher, "studio", "--hub", "--panel", "TestHub", "--verify")
    # Also run the host directly to collect its logs when the GUI launcher has no console.
    studio = root / "Engine/Bin/FluxStudio.exe"
    controls = capture(studio, "controls", "--project", root / "Projects/Studio",
                       "--panel", "TestControls", "--verify", frames=88)
    require("[OK] HUD layout round trip" in controls, "Control checks did not finish")
    play = capture(studio, "play", "--project", root / "Projects/Studio",
                   "--panel", "TestPlay", "--verify", frames=85)
    for check in ("Play button advances simulation", "Pause button", "W moves preview controller",
                  "step advances one physics tick", "resume simulation", "Stop restores scene contents"):
        require(play.count("[OK] " + check) == 2, f"Playback regression: {check}")
    capture(launcher, "graph", "--project", "Projects/Studio", "--panel", "Shader Graph", "--select", "3")
    for rel, sha in expected.items():
        if rel.parts[0] == "Projects":
            require(digest(root / rel) == sha, f"Demo modified by smoke test: {rel}")

    run(launcher, work / "project.log", "--new-project", "Тест сцены", "studio")
    capture(launcher, "unicode", "--project", "Projects/Тест сцены", "--verify")
    run(launcher, work / "publish.log", "--build-project", "Projects/Studio", "Просмотр сцены")
    build = root / "Projects/Studio/Builds/Просмотр сцены"
    # Launch a separate copy. The player must not need the editor or its working directory.
    player = work / "Отдельная игра"
    shutil.copytree(build, player)
    require(not (player / "FluxStudio.exe").exists(), "Editor shipped inside player")
    for dll in DLLS:
        require((player / dll).is_file(), f"Missing player DLL: {dll}")
    capture(player / "Просмотр сцены.exe", "player", "--verify", frames=18, w=1280, h=720)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    require(os.name == "nt", "Windows x64 is required to exercise the packaged applications")
    qa = ROOT / ".flux/QA"
    qa.mkdir(exist_ok=True, parents=True)
    work = Path(tempfile.mkdtemp(prefix="portable-", dir=qa))
    print("QA:", work, flush=True)
    candidate = work / NAME
    expected = package(stage(work), candidate)
    extract_and_test(candidate, expected, work)
    output = candidate
    if not args.check_only:
        release = ROOT / "Releases"
        release.mkdir(exist_ok=True)
        require(release.resolve().is_relative_to(ROOT), "Releases points outside Flux3D")
        output = release / NAME
        os.replace(candidate, output)
    print("ZIP:", output)
    print("Bytes:", output.stat().st_size)
    print("SHA256:", digest(output))


if __name__ == "__main__":
    main()
