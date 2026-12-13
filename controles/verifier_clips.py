#!/usr/bin/env python3
"""Mesures des clips de chute de H&D2 GOG. Entrée = répertoire du jeu.
Sortie CSV sur stdout, contrôles sur stderr. Aucun fichier du jeu n'est écrit.
Bibliothèque standard Python >= 3.9. Format LZSS/RLE recoupé avec
https://github.com/MafiaHub/OpenMF-Archived/blob/master/components/dta/parser_dta.cpp
Les adaptations ISD1, les nœuds, les pistes et les tables viennent des fichiers locaux.
"""
import csv
import hashlib
from pathlib import Path
import struct
import sys

ARCHIVES = {
    'models.dta': 'e07b8f3ad774d17ed7c4c090d0564bd437e5c1411fda4e3cac7c2f739fa53c1c',
    'others.DTA': '402d178a4b77529634b1c1987650a5ad9150bdd3f19a70bb51d6fa0f52589d6b',
    'Patch.dta': 'eec9d468f343348651051499e6456af2159b2bd6352b1340fb0b9cfc0f21742c',
    'SabreSquadron.dta': '94c5cf140dd7fa8d87e0bd31d1333e7b0a65e49fccee54977037dbcbf9aacaa7',
}


def log(*args):
    print(*args, file=sys.stderr)


def xor(buf, mask):
    return bytes(b ^ mask[i % len(mask)] for i, b in enumerate(buf))


def uint(buf):
    return int.from_bytes(buf, 'little')


def entries(folder, name):
    with (folder / name).open('rb') as f:
        digest = hashlib.sha256()
        for block in iter(lambda: f.read(1048576), b''):
            digest.update(block)
        if digest.hexdigest() != ARCHIVES[name]:
            raise ValueError(f'Autre version de {name}, arrêt.')
        end = f.tell()
        f.seek(0)
        head = f.read(40)
        modern = head[:4] == b'ISD1'
        base = 28 if modern else 24
        tail = xor(head[base:base+4], struct.pack('<I', 32))
        start = uint(xor(head[8:12], tail))
        mask = xor(head[12:16], struct.pack('<I', end-start)) + tail
        count = uint(xor(head[4:8], mask))
        assert start + 28*count == end
        log(name, count, 'entrées')
        f.seek(start)
        directory = xor(f.read(), mask)
        for size, addr in struct.iter_unpack('<2xHI20x', directory):
            f.seek(addr)
            header = xor(f.read(32), mask)
            path = xor(f.read(size), mask).decode('cp1252', 'replace').lower()
            yield path, addr, f, mask, modern, struct.unpack_from('<II', header, 16)


def lzss(block):
    out = bytearray()
    data = iter(block)
    while (first := next(data, None)) is not None:
        flags = first*256 + next(data)
        for n in reversed(range(16)):
            x = next(data, None)
            if x is None:
                break
            if (flags >> n) & 1:
                back, run = divmod(x*256 + next(data), 16)
                if back:
                    for _ in range(run+3):
                        out.append(out[-back])
                else:
                    length = run*256 + next(data) + 16
                    out.extend(bytes([next(data)]) * length)
            else:
                out.append(x)
    return out


def read_entry(f, mask, modern, info):
    size, count = info
    out = bytearray()
    if modern:
        lengths = [uint(f.read(4)) & 65535 for _ in range(count)]
        methods = xor(f.read(count), mask)
        for length, method in zip(lengths, methods):
            assert method == 1
            out.extend(lzss(xor(f.read(length), mask)))
    else:
        for _ in range(count):
            block = xor(f.read(uint(f.read(4)) & 65535), mask)
            assert block[0] in (0, 1)
            out.extend(lzss(block[1:]) if block[0] else block[1:])
    assert len(out) == size
    return bytes(out)


def table(folder, name):
    for path, addr, *entry in entries(folder, name):
        if path == r'tables\anim.sav':
            data = read_entry(*entry)
            log(path, addr, len(data), hashlib.sha256(data).hexdigest())
            return data
    raise ValueError(name)


def skeleton(data):
    assert data[:6] == b'4DS\x00\x29\x00'
    names = ['-']
    cursor = 18
    for _ in range(uint(data[16:18])):
        kind, parent = struct.unpack_from('<BH', data, cursor)
        length = data[cursor+48]
        name = data[cursor+49:cursor+49+length].decode()
        log('4DS', cursor, 'type', kind, names[parent], '→', name)
        names.append(name)
        cursor += 50 + length + {6: 32, 10: 4}[kind]
    assert cursor+1 == len(data)
    return names[1:]


def tracks(data):
    assert data[:6] == b'5DS\x00z\x00'
    n, last = struct.unpack_from('<HH', data, 18)
    offsets = {}
    for i in range(n):
        name, pos = struct.unpack_from('<II', data, 22+8*i)
        offsets[data[18+name:].split(b'\0')[0].decode()] = 18+pos
    assert len(offsets) == n
    return last, offsets


def check_example(data, nodes, expected):
    assert list(nodes) == expected
    for label in ('a', 'cameraFPV', 'lie1', 'lie2', 'lie3', 'lie4'):
        pos = nodes[label]
        flags = uint(data[pos:pos+4])
        assert flags == (0x26 if label == 'a' else 2)
        pos += 4
        if label == 'a':
            assert struct.unpack_from('<85H', data, pos) == (84, *range(84))
            pos += 172 + 16*84
        count = uint(data[pos:pos+2])
        times = struct.unpack_from(f'<{count}H', data, pos+2)
        assert times == ((0, 83) if label.startswith('lie') else tuple(range(84)))
        values = pos + 4 + 4*((count+1)//2)
        for index in ([0, 1] if count == 2 else [0, 20, 40, 60, 83]):
            xyz = struct.unpack_from('<3f', data, values+12*index)
            log('5DS', label, times[index], *(round(v, 5) for v in xyz))


def main(folder):
    base, patch, sabre = [table(folder, n) for n in list(ARCHIVES)[1:]]
    assert patch == sabre
    chosen = {}
    # Deux blocs de 786 fiches de 28 octets. La colonne triplet est un index linéaire.
    for index in range(1572):
        tag, value, raw = struct.unpack_from('<If20s', sabre, index*28)
        name = raw.split(b'\0')[0].decode('cp1252', 'replace')
        if any(s in name.lower() for s in ('death', 'smrt', 'dthk', 'dthbaz', 'utopenec')):
            chosen.setdefault(name.lower(), []).append((index, tag, value, name))
            if name == '#death3':
                assert base[index*28:index*28+28] == sabre[index*28:index*28+28]
    rows = []
    total = matching = fixed = grouped = 0
    for path, addr, *entry in entries(folder, 'models.dta'):
        if path == r'models\#death3.4ds':
            expected = skeleton(read_entry(*entry))
        if not path.endswith('.5ds'):
            continue
        total += 1
        matching += 'death' in path or 'smrt' in path
        key = path.split('\\')[-1][:-4]
        if key not in chosen:
            continue
        data = read_entry(*entry)
        last, nodes = tracks(data)
        markers = [label for label in nodes if label.startswith('lie')]
        if markers:
            assert sorted(markers) == ['lie1', 'lie2', 'lie3', 'lie4']
            grouped += 1
        for label in markers:
            offset = nodes[label]
            assert struct.unpack_from('<IHHH', data, offset) == (2, 2, 0, last)
            assert data[offset+12:offset+24] == data[offset+24:offset+36]
            fixed += 1
        if key == '#death3':
            example = data, nodes
        for index, tag, value, name in chosen.pop(key):
            rows.append([index, index//3, index%3, tag, value, name, addr, len(data), last,
                         len(nodes), sum(s.startswith('lie') for s in nodes), int('cameraFPV' in nodes)])
    check_example(*example, expected)
    log(total, '5DS dont', matching, 'avec death ou smrt.')
    log(fixed, 'pistes lie à deux positions identiques dans', grouped, 'clips.')
    log(len(rows), 'références sélectionnées,', len({r[5] for r in rows}), 'noms distincts.')
    if chosen:
        log('Sans correspondance dans models.dta', sorted(chosen))
    writer = csv.writer(sys.stdout, delimiter=';', lineterminator='\n')
    writer.writerow(['fiche', 'triplet', 'colonne', 'entier', 'flottant', 'nom', 'offset_models_dta',
                     'octets_5ds', 'indice_final', 'pistes', 'pistes_lie', 'cameraFPV'])
    writer.writerows(sorted(rows))


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('Usage : python3 verifier_clips.py "répertoire du jeu"')
    main(Path(sys.argv[1]))
