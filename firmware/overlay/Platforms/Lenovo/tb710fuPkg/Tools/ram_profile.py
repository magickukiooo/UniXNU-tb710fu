"""Read the TB710FU board table for a specific build and inspect the linked FD."""
import lzma
import re
import struct
import uuid

MID_LENGTHS = {8: (0x2FB00000, 0x09F00000), 12: (0x2F900000, 0x07F00000)}
ROW = re.compile(r'\{"([^"]+)",\s*(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+),\s*(\w+),\s*(\w+),\s*(\w+),\s*(\w+),\s*(\w+)\}')
GUID = uuid.UUID('ee4e5898-3914-4259-9d6e-dc7bd79403cf').bytes_le


def deployed_dsc(text, ram_gib, ufs, use_lzma):
    """Only permit the selected changes in the deployed board copy."""
    if ram_gib not in MID_LENGTHS or '-DTB710FU_RAM_GIB=$(TB710FU_RAM_GIB)' not in text:
        raise ValueError('Invalid board RAM selection')
    for macro, baseline, selected in [('DEFINE TB710FU_RAM_GIB', 8, ram_gib),
                                      ('TB710FU_ENABLE_UFS', 0, int(ufs))]:
        pattern = r'^([ \t]*' + macro + r'[ \t]*=[ \t]*)' + str(baseline) + r'$'
        text, count = re.subn(pattern, lambda m: m[1] + str(selected), text, flags=re.M)
        if count != 1:
            raise ValueError('Expected exactly one default ' + macro)
    if use_lzma:
        flat = '  DarwinBootPkg/Driver/DarwinBoot.inf\n'
        block = ('  DarwinBootPkg/Driver/DarwinBoot.inf {\n'
                 '    <LibraryClasses>\n'
                 '      NULL|MdeModulePkg/Library/LzmaCustomDecompressLib/LzmaCustomDecompressLib.inf\n'
                 '      ExtractGuidedSectionLib|MdePkg/Library/DxeExtractGuidedSectionLib/DxeExtractGuidedSectionLib.inf\n'
                 '  }\n')
        if text.count(flat) != 1:
            raise ValueError('Expected one DarwinBoot component')
        text = text.replace(flat, block)
    return text


def map_source(path, ram_gib):
    if ram_gib not in MID_LENGTHS:
        raise ValueError('Unsupported RAM profile')
    text = path.read_text(encoding='utf-8')
    before, marker, variant = text.partition('#if TB710FU_RAM_GIB == 12\n')
    alt, branch, rest = variant.partition('#elif TB710FU_RAM_GIB == 8\n')
    default, error, tail = rest.partition('#else\n')
    _, end, after = tail.partition('#endif\n')
    if not (marker and branch and error and end and alt.strip() == '#include "Mid12.inc"'):
        raise ValueError('Unexpected memory table selector')
    mid = path.with_name('Mid12.inc').read_text(encoding='utf-8') if ram_gib == 12 else default
    text = before + mid + '\n' + after
    rows = ROW.findall(text)
    if len(rows) != text.count('{"') or len({row[0] for row in rows}) != len(rows):
        raise ValueError('Malformed or duplicate memory row')
    regions = {k: (int(a, 16), int(n, 16), *attrs) for k, a, n, *attrs in rows}
    mid0, mid1 = MID_LENGTHS[ram_gib]
    for key, start, length in (('RAM_Mid0', 0x880000000, mid0), ('RAM_Mid1', 0x8B0000000, mid1),
                               ('RAM_High', 0x8C0000000, 0x140000000)):
        if regions.get(key) != (start, length, 'AddMem', 'SYS_MEM', 'SYS_MEM_CAP', 'Conv', 'WRITE_BACK_XN'):
            raise ValueError(f'{key} differs from the {ram_gib} GiB profile')
    return text


def verify_maps(data, path, ram_gib):
    """Check the raw SEC table and copies inside standard LZMA-guided sections."""
    if len(data) != 0x300000 or data[40:44] != b'_FVH':
        raise ValueError('Expected a 3 MiB TB710FU FD')
    rows = [(k.encode(), int(a, 16), int(n, 16)) for k, a, n, *_ in ROW.findall(map_source(path, ram_gib))]
    if len(rows) != 46:
        raise ValueError('Wrong board table length')
    anchor = struct.pack('<32s', b'RAM_Mid0')
    back = next(i for i, row in enumerate(rows) if row[0] == b'RAM_Mid0') * 72

    def scan(blob):
        count = 0
        for match in re.finditer(anchor, blob):
            start = match.start() - back
            if start < 0 or start + len(rows) * 72 > len(blob):
                raise ValueError('Truncated FD memory table')
            for i, (name, base, length) in enumerate(rows):
                if struct.unpack_from('<32sQQ', blob, start + i * 72) != (name.ljust(32, b'\0'), base, length):
                    raise ValueError(f'FD does not match {ram_gib} GiB profile at {name.decode()}')
            count += 1
        return count

    raw, nested = scan(data), 0
    for match in re.finditer(re.escape(GUID), data):
        p = match.start()
        if p < 4 or data[p - 1] != 2:
            continue
        size = int.from_bytes(data[p - 4:p - 1], 'little')
        offset = int.from_bytes(data[p + 16:p + 18], 'little')
        if not 24 <= offset < size or p - 4 + size > len(data):
            raise ValueError('Invalid LZMA section extent')
        decoder = lzma.LZMADecompressor(format=lzma.FORMAT_ALONE, memlimit=256 << 20)
        buf = decoder.decompress(data[p - 4 + offset:p - 4 + size], max_length=128 << 20)
        if not decoder.eof:
            raise ValueError('Incomplete LZMA section')
        nested += scan(buf)
    if not raw:
        raise ValueError('No linked SEC memory table')
    return dict(ram_gib=ram_gib, rows=len(rows), raw_tables=raw, nested_tables=nested)
