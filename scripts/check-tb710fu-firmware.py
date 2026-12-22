"""Official firmware preflight: verify the deployed source overlay and board policy."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys

device = Path(os.environ['UNIXNU_DEVICE'])
uefi = Path(os.environ['UNIXNU_UEFI'])
ram_gib = int(os.environ.get('TB710FU_RAM_GIB', '8'))
sys.path.insert(0, str(device / 'firmware/overlay/Platforms/Lenovo/tb710fuPkg/Tools'))
from ram_profile import deployed_dsc

ufs_variant = os.environ.get('UNIXNU_ENABLE_UFS') == '1'
lzma_variant = os.environ.get('UNIXNU_ENABLE_LZMA') == '1'
allowed_edit = Path('Platforms/Lenovo/tb710fuPkg/tb710fu.dsc')
overlay = device / 'firmware/overlay'
for source in overlay.rglob('*'):
    if not source.is_file() or '__pycache__' in source.parts:
        continue
    relative = source.relative_to(overlay)
    target = uefi / relative
    if relative == allowed_edit:
        expected = deployed_dsc(source.read_text(encoding='utf-8'), ram_gib, ufs_variant, lzma_variant)
        if not target.is_file() or target.read_text(encoding='utf-8') != expected:
            raise SystemExit('Deployed DSC differs from selected variants')
        continue
    if not target.is_file() or hashlib.sha256(source.read_bytes()).digest() != hashlib.sha256(target.read_bytes()).digest():
        raise SystemExit('Deployed UEFI overlay differs: ' + str(relative))
checker = overlay / 'Platforms/Lenovo/tb710fuPkg/Tools/check-board.py'
subprocess.run([sys.executable, str(checker), '--uefi-root', str(uefi), '--ram-gib', str(ram_gib)], check=True)
