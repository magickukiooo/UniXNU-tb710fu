#!/usr/bin/env python3
"""Build the original supplicant plus the native XNU backend, without libnl."""
import argparse
import os
import tarfile
import tempfile
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--target", choices=("host", "ios", "macos"), default="ios")
parser.add_argument("--jobs", type=int, default=8)
args = parser.parse_args()
subprocess.run(["python3", str(root / "tools/prepare-supplicant.py")], check=True)
output = root / f"out/wpa-{args.target}"
output.mkdir(exist_ok=True)
(output / "report.json").unlink(missing_ok=True)
compiler = shutil.which("clang")
if not compiler: raise SystemExit("clang is required")
flags = ["-O2", "-g", "-Wall", "-MMD", "-Werror=implicit-function-declaration",
         "-I" + str(root / "include"), "-I" + str(root / "userspace"),
         "-I" + str(root / "out/wpa-src/wpa_supplicant")]
link = []
if args.target in ("ios", "macos"):
    sdk = subprocess.check_output(["xcrun", "--sdk", "iphoneos" if args.target == "ios" else "macosx", "--show-sdk-path"],
                                  text=True).strip()
    link = ["-target", "arm64e-apple-ios27.0" if args.target == "ios" else "arm64e-apple-macos27.0", "-isysroot", sdk]
    flags += link
# The internal backend lacks the EC primitives required by SAE and OWE.
# Build a target-specific static library. A host Homebrew dylib cannot
# satisfy an arm64e launch daemon on a clean tablet.
crypto_sha = None
if args.target in ("ios", "macos"):
    version = "3.5.10"
    digest = "809c73022dfbda5dc7c6c6908cb838d59cbbace61c02f4e6b5cbf0b3c456ca03"
    archive = output / f"openssl-{version}.tar.gz"
    if not archive.exists():
        url = f"https://github.com/openssl/openssl/releases/download/openssl-{version}/{archive.name}"
        with tempfile.NamedTemporaryFile(dir=output) as f:
            subprocess.run(["curl", "-fsSL", "--retry", "3", "-o", f.name, url], check=True)
            if hashlib.sha256(Path(f.name).read_bytes()).hexdigest() != digest:
                raise SystemExit("OpenSSL archive hash mismatch")
            shutil.copyfile(f.name, archive)
    if hashlib.sha256(archive.read_bytes()).hexdigest() != digest:
        raise SystemExit("OpenSSL archive hash mismatch")
    crypto = output / f"crypto-{version}"
    lib = crypto / "libcrypto.a"
    if not lib.exists():
        with tempfile.TemporaryDirectory(dir=output) as temp:
            base = Path(temp)
            with tarfile.open(archive) as tar:
                tar.extractall(base, filter="data")
            source = base / f"openssl-{version}"
            platform = "darwin64-arm64-cc" if args.target == "macos" else "ios64-xcrun"
            env = dict(os.environ, CC=compiler, SDKROOT=sdk)
            subprocess.run(["./Configure", platform, "no-shared", "no-tests", "no-module",
                            "no-asm", "--target=" + link[1]], cwd=source, env=env, check=True)
            for goal in ("build_generated", "libcrypto.a"):
                subprocess.run(["make", "-s", f"-j{args.jobs}", "CNF_CFLAGS=-arch arm64e",
                                goal], cwd=source, env=env, check=True)
            subprocess.run(["lipo", str(source / lib.name), "-verify_arch", "arm64e"], check=True)
            stage = base / "static"
            stage.mkdir()
            shutil.copytree(source / "include/openssl", stage / "include/openssl")
            shutil.copyfile(source / lib.name, stage / lib.name)
            stage.rename(crypto)
    subprocess.run(["lipo", str(lib), "-verify_arch", "arm64e"], check=True)
    flags.append("-I" + str(crypto / "include"))
    link.append("-L" + str(crypto))
    crypto_sha = hashlib.sha256(lib.read_bytes()).hexdigest()
elif os.uname().sysname == "Darwin":
    prefix = Path(subprocess.check_output(["brew", "--prefix", "openssl@3"], text=True).strip())
    flags.append("-I" + str(prefix / "include"))
    link.append("-L" + str(prefix / "lib"))
command = ["make", f"-j{args.jobs}", "wpa_supplicant", "V=1", f"CC={compiler}",
           f"BUILDDIR={output}", f"EXTRA_CFLAGS={shlex.join(flags)}", f"LDFLAGS={shlex.join(link)}"]
# Upstream shares this output between target-specific object directories.
# Relink once even if the previously built product belongs to another target.
(root / "out/wpa-src/wpa_supplicant/wpa_supplicant").unlink(missing_ok=True)
with (output / "build.log").open("w") as log:
    result = subprocess.run(command, cwd=root / "out/wpa-src/wpa_supplicant", stdout=log, stderr=subprocess.STDOUT)
if result.returncode:
    lines = (output / "build.log").read_text().splitlines()
    print("\n".join(line for line in lines if not line.startswith(compiler))[-12000:])
    raise SystemExit(result.returncode)
binary = output / "bin/wpa_supplicant"
binary.parent.mkdir(exist_ok=True)
shutil.copy2(root / "out/wpa-src/wpa_supplicant/wpa_supplicant", binary)
(output / "report.json").write_text(json.dumps({
    "target": args.target, "libcrypto_sha256": crypto_sha, "built": True, "hardware_verified": False,
    "authentication_algorithms_modified": False,
    "native_adapter": json.loads((root / "out/wpa-src/native-adapter.json").read_text()),
    "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
    "adapter_sha256": {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
                       for path in [*sorted((root / "userspace").rglob("*.[ch]")),
                                    root / "userspace/supplicant.config", root / "include/nw_control.h",
                                    root / "src/nw_control_wire.c"]},
    "command": command,
    "prepare_script_sha256": hashlib.sha256((root / "tools/prepare-supplicant.py").read_bytes()).hexdigest(),
}, indent=2) + "\n")
print(f"built {args.target} native supplicant: {binary}")
