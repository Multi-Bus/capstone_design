"""FAT32 카드에서 파일 하나를 파일 시스템을 거치지 않고 읽어 PC 에 복사한다 (카드에는 쓰지 않음).
Windows 가 '복구 필요'로 막은 카드에서 UWBLOG.BIN 을 꺼낼 때.
python -I fat32_raw_copy.py E: <out.bin> [NAME8.EXT]   (기본 UWBLOG.BIN)"""
import os
import struct
import sys

drive, out = sys.argv[1].rstrip(":\\"), sys.argv[2]
want = (sys.argv[3] if len(sys.argv) > 3 else "UWBLOG.BIN").upper()
base, ext = (want.split(".") + [""])[:2]
name83 = (base.ljust(8) + ext.ljust(3)).encode("ascii")
fd = os.open(rf"\\.\{drive}:", os.O_RDONLY | getattr(os, "O_BINARY", 0))


def read_sectors(lba, count, bps):
    os.lseek(fd, lba * bps, 0)
    data = b""
    while len(data) < count * bps:
        chunk = os.read(fd, min(count * bps - len(data), 4 << 20))
        if not chunk:
            break
        data += chunk
    return data


boot = read_sectors(0, 1, 512)
bps, spc = struct.unpack_from("<H", boot, 11)[0], boot[13]
reserved, nfats = struct.unpack_from("<H", boot, 14)[0], boot[16]
fatsz, root_clu = struct.unpack_from("<I", boot, 36)[0], struct.unpack_from("<I", boot, 44)[0]
data_start = reserved + nfats * fatsz
fat = read_sectors(reserved, fatsz, bps)            # 첫 번째 FAT 전부 (32 GB 카드면 약 4 MB)


def next_cluster(c):
    """FAT 이 망가져 범위 밖 값이 나오면 끝으로 본다 (5번 카드 11-26: FAT 첫 섹터가 0x58eb58eb 로 덮임)"""
    if 4 * c + 4 > len(fat):
        return 0x0FFFFFFF
    return struct.unpack_from("<I", fat, 4 * c)[0] & 0x0FFFFFFF


def cluster_lba(c):
    return data_start + (c - 2) * spc


print(f"bytes/sector {bps}, sectors/cluster {spc}, reserved {reserved}, FATs {nfats} x {fatsz}, root cluster {root_clu}, "
      f"data start LBA {data_start}")
# 루트 디렉터리에서 찾기
entry, c, seen = None, root_clu, 0
while 2 <= c < 0x0FFFFFF8 and entry is None and seen < 4096:
    d = read_sectors(cluster_lba(c), spc, bps)
    for off in range(0, len(d), 32):
        e = d[off:off + 32]
        if e[0] == 0:
            break
        if e[0] != 0xE5 and e[11] != 0x0F and e[:11] == name83:
            entry = e
            break
    c, seen = next_cluster(c), seen + 1
if entry is None:
    sys.exit(f"루트 디렉터리에 {want} 가 없음")
first = (struct.unpack_from("<H", entry, 20)[0] << 16) | struct.unpack_from("<H", entry, 26)[0]
size = struct.unpack_from("<I", entry, 28)[0]
clusters = (size + spc * bps - 1) // (spc * bps)
chain, c = [], first
while 2 <= c < 0x0FFFFFF8 and len(chain) < clusters + 1:
    chain.append(c)
    c = next_cluster(c)
contiguous = chain == list(range(first, first + len(chain)))
print(f"{want}: 첫 클러스터 {first} (LBA {cluster_lba(first)}), 크기 {size} B = {clusters} 클러스터, "
      f"FAT 체인 {len(chain)}개, 이어짐 {contiguous}")
if len(chain) < clusters or not contiguous:
    # sd_prepare.py 가 만든 UWBLOG.BIN 은 이어진 자리에 있다 (태그도 이어진 자리에만 씀). FAT 이 망가졌으면 그렇게 본다
    print("FAT 체인이 망가졌거나 짧음: 이어진 자리라고 보고 첫 클러스터부터 크기만큼 읽음")
    chain = list(range(first, first + clusters))
    contiguous = True
with open(out, "wb") as f:
    if contiguous or len(chain) == clusters:
        run_start, prev = chain[0], chain[0]
        for cc in chain[1:] + [None]:
            if cc is not None and cc == prev + 1:
                prev = cc
                continue
            n = prev - run_start + 1
            f.write(read_sectors(cluster_lba(run_start), n * spc, bps))
            if cc is not None:
                run_start = prev = cc
    f.truncate(size)
os.close(fd)
print(f"복사함: {out} ({os.path.getsize(out)} B)")
