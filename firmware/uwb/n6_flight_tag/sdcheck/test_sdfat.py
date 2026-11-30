"""tag/sdfat.c (기록 파일 위치 찾기) 시험. Linux, gcc 와 mkfs.vfat 필요.

    python3 sdcheck/test_sdfat.py

mkfs.vfat 으로 진짜 FAT32 이미지를 만들고, 이 파일의 작은 함수로 파일 항목과 FAT 사슬을 직접 써 넣는다
(이어진 파일, 조각난 파일, 긴 이름 항목과 지운 항목이 섞인 폴더). 그 이미지에서 sdfat.c 가 찾은 위치를 견준다.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FAILS = []
NAME = "UWBLOG  BIN"
EOC = 0x0FFFFFFF


def check(name, got, want):
    ok = got == want
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {got!r}" + ("" if ok else f" (기대 {want!r})"))
    if not ok:
        FAILS.append(name)


class Fat32:
    """이미지 안의 FAT32 를 직접 고치는 시험용 도구 (파일 시스템 드라이버가 아니다)."""

    def __init__(self, path, offset=0):
        self.f = open(path, "r+b")
        self.off = offset
        b = self.read(0)
        assert b[82:90] == b"FAT32   ", b[82:90]
        self.spc = b[13]
        self.reserved = struct.unpack_from("<H", b, 14)[0]
        self.fats = b[16]
        self.fat_size = struct.unpack_from("<I", b, 36)[0]
        self.root = struct.unpack_from("<I", b, 44)[0]
        self.fat_start = self.reserved
        self.data_start = self.reserved + self.fats * self.fat_size
        self.next_free = 3            # 2 는 맨 위 폴더

    def read(self, sector, count=1):
        self.f.seek((self.off + sector) * 512)
        return bytearray(self.f.read(512 * count))

    def write(self, sector, data):
        self.f.seek((self.off + sector) * 512)
        self.f.write(data)

    def set_fat(self, cluster, value):
        for copy in range(self.fats):
            sector = self.fat_start + copy * self.fat_size + cluster // 128
            b = self.read(sector)
            struct.pack_into("<I", b, 4 * (cluster % 128), value)
            self.write(sector, b)

    def cluster_sector(self, cluster):
        return self.data_start + (cluster - 2) * self.spc

    def chain(self, clusters):
        for a, b in zip(clusters, clusters[1:]):
            self.set_fat(a, b)
        self.set_fat(clusters[-1], EOC)

    def add_entry(self, raw):
        """맨 위 폴더의 사슬을 따라가 빈 자리에 32바이트 항목을 넣는다. 꽉 차면 폴더를 한 클러스터 늘린다."""
        cluster = self.root
        while True:
            for s in range(self.spc):
                sector = self.cluster_sector(cluster) + s
                b = self.read(sector)
                for i in range(0, 512, 32):
                    if b[i] == 0x00:
                        b[i:i + 32] = raw
                        self.write(sector, b)
                        return
            fat = self.read(self.fat_start + cluster // 128)
            nxt = struct.unpack_from("<I", fat, 4 * (cluster % 128))[0] & 0x0FFFFFFF
            if nxt >= 0x0FFFFFF8:
                nxt = self.next_free
                self.next_free += 1
                self.set_fat(cluster, nxt)
                self.set_fat(nxt, EOC)
                self.write(self.cluster_sector(nxt), bytes(512 * self.spc))
            cluster = nxt

    def add_file(self, name83, size, clusters=None, attr=0x20):
        count = max(1, -(-size // (512 * self.spc)))
        if clusters is None:
            clusters = list(range(self.next_free, self.next_free + count))
            self.next_free += count
        self.chain(clusters)
        entry = bytearray(32)
        entry[0:11] = name83.encode("ascii")
        entry[11] = attr
        struct.pack_into("<H", entry, 20, clusters[0] >> 16)
        struct.pack_into("<H", entry, 26, clusters[0] & 0xFFFF)
        struct.pack_into("<I", entry, 28, size)
        self.add_entry(bytes(entry))
        return self.off + self.cluster_sector(clusters[0])

    def add_noise(self, count):
        """긴 이름 조각과 지운 항목을 넣어 폴더를 여러 클러스터로 늘린다."""
        for i in range(count):
            entry = bytearray(32)
            if i % 2:
                entry[0:11] = b"\xE5ELETED TXT"
                entry[11] = 0x20
            else:
                entry[0] = 0x41
                entry[11] = 0x0F
            self.add_entry(bytes(entry))

    def close(self):
        self.f.close()


def make_image(path, megabytes=64, offset=0, fat="32", spc=1):
    with open(path, "wb") as f:
        f.truncate(megabytes * 1024 * 1024 + offset * 512)
    cmd = ["mkfs.vfat", "-F", fat, "-s", str(spc)] + (["--offset", str(offset)] if offset else []) + [str(path)]
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        sys.exit(f"mkfs.vfat 실패: {result.stderr}")
    if offset:                          # 0번 섹터에 파티션 표를 직접 쓴다
        with open(path, "r+b") as f:
            mbr = bytearray(512)
            mbr[446 + 4] = 0x0C
            struct.pack_into("<I", mbr, 446 + 8, offset)
            struct.pack_into("<I", mbr, 446 + 12, megabytes * 2048)
            mbr[510:512] = b"\x55\xAA"
            f.write(mbr)


def locate(binary, image, name=NAME):
    out = subprocess.run([str(binary), str(image), name], capture_output=True, text=True).stdout.split()
    return out[0], {k: int(v.split("/")[0]) for k, v in (x.split("=") for x in out[1:])}


def main():
    for tool in ("gcc", "mkfs.vfat"):
        if shutil.which(tool) is None and not Path("/usr/sbin", tool).exists():
            sys.exit(f"{tool} 이 필요합니다 (Linux).")
    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d)
        binary = tmp / "sdfat_host"
        build = subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-std=c11", f"-I{ROOT / 'tag'}",
                                str(ROOT / "sdcheck" / "sdfat_host.c"), str(ROOT / "tag" / "sdfat.c"), "-o", str(binary)],
                               capture_output=True, text=True)
        if build.returncode != 0 or build.stderr.strip():
            sys.exit(f"빌드 실패 또는 경고:\n{build.stderr}")

        print("--- 1) 파티션 표 없는 FAT32, 이어진 파일 8 MiB")
        img = tmp / "a.img"
        make_image(img)
        fs = Fat32(img)
        fs.add_file("README  TXT", 100)
        first = fs.add_file(NAME, 8 * 1024 * 1024)
        fs.close()
        result, v = locate(binary, img)
        check("결과", result, "ok")
        check("첫 섹터", v["first_block"], first)
        check("섹터 수", v["blocks"], 16384)
        check("아직 쓴 것이 없음", v["end"], 0)

        print("--- 2) 파티션 표 + 8192 섹터부터 FAT32 (카드와 같은 모양), 클러스터 64섹터")
        img = tmp / "b.img"
        make_image(img, megabytes=2200, offset=8192, spc=64)
        fs = Fat32(img, 8192)
        first = fs.add_file(NAME, 64 * 1024 * 1024)
        fs.close()
        result, v = locate(binary, img)
        check("결과", result, "ok")
        check("파티션 시작", v["partition"], 8192)
        check("클러스터 크기(섹터)", v["cluster_blocks"], 64)
        check("첫 섹터", v["first_block"], first)
        check("섹터 수", v["blocks"], 131072)
        with open(img, "r+b") as f:                       # 앞의 1000 섹터에 글자를 써 둔다
            f.seek(first * 512)
            f.write(b"F,1,0,0,00,-,0,0,0\n" * (1000 * 512 // 19 + 1))
            f.truncate(max(f.tell(), (2200 * 2048 + 8192) * 512))
        with open(img, "r+b") as f:
            f.seek((first + 1000) * 512)
            f.write(bytes(512 * 200))
        result, v = locate(binary, img)
        check("쓴 부분의 끝", v["end"], 1000)
        print(f"      찾는 데 읽은 섹터 {v['reads']}개")

        print("--- 3) 파일이 없을 때, 조각났을 때, 폴더가 긴 이름·지운 항목으로 여러 클러스터일 때")
        img = tmp / "c.img"
        make_image(img)
        fs = Fat32(img)
        fs.add_file("OTHER   BIN", 4096)
        fs.close()
        result, v = locate(binary, img)
        check("파일 없음", result, "no_file")
        check("본 항목 수", v["root_entries"], 1)
        fs = Fat32(img)
        fs.next_free = 20
        fs.add_file(NAME, 5 * 512, clusters=[20, 21, 22, 40, 41])   # 22 다음이 40 으로 건너뜀
        fs.close()
        check("조각난 파일", locate(binary, img)[0], "fragmented")
        img = tmp / "d.img"
        make_image(img)
        fs = Fat32(img)
        fs.add_noise(40)                                           # 클러스터 하나(16항목)를 넘김
        fs.add_file("UWBLOG  TXT", 2048)
        fs.add_file("LOGS       ", 0, attr=0x10)
        first = fs.add_file(NAME, 1024 * 1024)
        fs.close()
        result, v = locate(binary, img)
        check("여러 클러스터에 걸친 폴더에서 찾음", result, "ok")
        check("첫 섹터", v["first_block"], first)
        check("파일로 센 항목 수 (지운 것, 긴 이름, 폴더 빼고)", v["root_entries"], 2)

        print("--- 4) FAT32 가 아닐 때, 너무 작은 파일, 꽉 찬 파일")
        img = tmp / "e.img"
        make_image(img, megabytes=16, fat="16", spc=4)
        check("FAT16", locate(binary, img)[0], "not_fat32")
        img = tmp / "f.img"
        with open(img, "wb") as f:
            f.write(bytes(1024 * 1024))
        check("빈 이미지", locate(binary, img)[0], "not_fat32")
        img = tmp / "g.img"
        make_image(img)
        fs = Fat32(img)
        fs.add_file(NAME, 100)
        fs.close()
        check("한 섹터보다 작은 파일", locate(binary, img)[0], "too_small")
        img = tmp / "h.img"
        make_image(img)
        fs = Fat32(img)
        first = fs.add_file(NAME, 64 * 512)
        fs.close()
        with open(img, "r+b") as f:
            f.seek(first * 512)
            f.write(b"x" * (64 * 512))
        result, v = locate(binary, img)
        check("꽉 찬 파일의 끝 = 섹터 수", (result, v["end"]), ("ok", 64))
    print(f"\n{'모두 통과' if not FAILS else '실패: ' + ', '.join(FAILS)}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
